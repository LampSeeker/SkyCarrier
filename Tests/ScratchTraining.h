#pragma once
#include "ScratchFlight.h"
#include "Lab.h"
#include <fstream>
#include <iomanip>
#include <limits>
#include <numeric>

namespace scratch
{
// Flat checkpoint order matches Battle. No warmStart, learned command or team weights.
constexpr size_t Commands = std::tuple_size_v<Commander::Policy>;
constexpr size_t TeamSize = (Team::Seen + 1) * Net::Hidden + (Net::Hidden + 1) * (Net::Hidden + Moves);
constexpr size_t Motor = Commands + TeamSize;
constexpr size_t Count = Motor + std::tuple_size_v<NeuralPilot::Weights>;

struct Stack
{
	Commander::Policy command{};
	Net team{Team::Seen, Moves};
	NeuralPilot motor;
	double pathGain = PilotPolicy{}.pathGain;
	explicit Stack(const Vector& w)
	{
		std::copy_n(w.begin(), Commands, command.begin());
		std::copy_n(w.begin() + Commands, TeamSize, team.weights.begin());
		std::copy_n(w.begin() + Motor, motor.weights.size(), motor.weights.begin());
	}
	// Compare a deployed stack using its own path geometry.
	Stack(const Commander::Policy& c, const Net& t, const NeuralPilot& m, double gain)
		: command(c), team(t), motor(m), pathGain(gain) {}
	PilotPolicy pilot() const
	{
		PilotPolicy p;
		p.pathGain = pathGain;
		p.network = &motor;
		return p;
	}
};

inline Vector assemble(const Vector& flight)
{
	Vector all = randomWeights(Commands, .35f, 301);
	auto team = randomWeights(TeamSize, .14f, 302);
	// Keep all moves competitive at initialization, with no preferred action.
	for (size_t j = TeamSize - (Net::Hidden + 1) * Moves; j < TeamSize; ++j) { team[j] *= .1f; }
	all.insert(all.end(), team.begin(), team.end());
	all.insert(all.end(), flight.begin(), flight.end());
	return all;
}

// Observe all powered friendly substeps without sampling or changing their commands.
struct Tracking final : ControlTrace
{
	double sum = 0;
	int n = 0;
	NeuralPilot::Output sample(const NeuralPilot::View&, const NeuralPilot::Output& mean) override { return mean; }
	void reward(double error, double change) override
	{
		sum += error / 300 + .65 * change;
		++n;
	}
};

struct Result
{
	double loss, won, hull, left;
};

inline Result play(const Stack& model, unsigned seed, int own, int foes, Plan plan, bool training)
{
	Tracking tracking;
	lab::Raid r(own, foes, plan, seed, training);
	auto& b = r.battle;
	b.commander.policy = model.command;
	b.commander.adviceReach = 1;
	b.team.net = &model.team;
	b.pilot = model.pilot();
	b.controlTrace = &tracking;
	r.play();
	if (!tracking.n) { return { std::numeric_limits<double>::infinity(), 0, 0, 0 }; }
	// Only this scalar enters the joint optimizer, including model selection.
	const double hull = std::max(0., r.hull);
	const double loss = .4 * !r.won() + .2 * (1 - hull / 100)
		+ .15 * (1 - double(r.left()) / own) + .1 * b.count(true) / foes
		+ .15 * tracking.sum / tracking.n;
	return { loss, double(r.won()), hull, double(r.left()) };
}

inline double assess(const Stack& model, unsigned seed, int games, const char* name = nullptr)
{
	constexpr int sizes[] = { 40, 44, 48, 56 };
	std::vector<Result> out(games * 16);
	parallel(int(out.size()), [&](int i)
	{
		out[i] = play(model, seed + unsigned(i / 16), sizes[i / 4 % 4], 30, Plan(i % 4), false);
	});
	Result sum{};
	for (const Result& r : out)
	{
		sum.loss += r.loss;
		sum.won += r.won;
		sum.hull += r.hull;
		sum.left += r.left;
	}
	if (name)
	{
		std::printf("%s %zu raids: loss %.6f won %.0f hull %.2f left %.2f\n", name, out.size(),
			sum.loss / out.size(), sum.won, sum.hull / out.size(), sum.left / out.size());
		std::fflush(stdout);
	}
	return sum.loss / out.size();
}

inline double validation(const Vector& w) { return assess(Stack(w), 830000, 4); }

inline void reportFlight(const char* label, const Vector& weights)
{
	const Stack model(weights);
	const auto s = evaluate(model.pilot(), 2200000, 1024);
	std::printf("%s 1024 flights: error %.4f slew %.4f\n", label, s.error, s.slew);
	for (double sign : { -1., 1. })
	{
		Vec v{220, 0, 0}, target{0, 240 * sign, 0};
		Attitude a;
		for (int i = 0; i < 1200; ++i) { flyDrone(v, a, target, 1./60, true, 1, model.pilot()); }
		std::printf("%s %+.0f degree turn, velocity error after 20 s %.4f\n", label, sign * 90, length(v-target));
	}
}

inline int compare(int games)
{
	Battle b(0);
	const auto run = [&](const char* name)
	{
		const Stack model(b.commander.policy, *b.team.net, *b.pilot.network, b.pilot.pathGain);
		const auto scores = evaluate(model.pilot(), 2500000, 1024);
		std::printf("%s 1024 flights: error %.4f slew %.4f\n", name, scores.error, scores.slew);
		return assess(model, 2600000, games, name);
	};
	b.useJointStack();
	const auto old = run("JointStack");
	b.useScratchStack();
	const auto fresh = run("ScratchStack");
	return std::isfinite(old) && std::isfinite(fresh) ? 0 : 1;
}

inline int train(int rounds, int games)
{
	const auto random = assemble(initialPilot());
	const auto start = assemble(trainFlight(1000));
	if (course(Stack(start).motor, 710000, 96, 1) >= course(Stack(random).motor, 710000, 96, 1)) { return 1; }
	Vector w = start, best;
	// Per-block scales put the different parameter ranges in common coordinates.
	Vector scale(Count, .008f);
	// Perturb each move bias at logit scale rather than at hidden-weight scale.
	for (int i = 0; i < Moves; ++i) { scale[Motor - 1 - i * (Net::Hidden + 1)] = .45f; }
	std::fill_n(scale.begin(), Commands, .18f);
	std::fill(scale.begin() + Motor, scale.end(), .0007f);
	Search search(927);
	double lowest = std::numeric_limits<double>::infinity();
	int selected = 0;
	std::printf("pre-joint validation loss %.6f\n", validation(start));
	for (int t = 1; t <= rounds; ++t)
	{
		const float progress = float(t) / rounds;
		const double average = search.step(w, scale, 12, 1 - .5f * progress, .15f * (1 - .8f * progress),
			[&](const Vector& candidate, unsigned seed)
			{
				const bool small = progress <= .25f;
				const bool shortStart = small || (seed / 16) % 4 == 0;
				const int size = small ? 16 : 40 + int(seed / 4 % 3) * 8;
				return play(Stack(candidate), seed, size, small ? 12 : 30, Plan(seed % Plans), shortStart).loss;
			});
		std::printf("joint %3d mean loss %.6f", t, average);
		if (t % 10 == 0 || t == rounds)
		{
			const double val = validation(w);
			std::printf(" validation %.6f", val);
			if (val < lowest) { lowest = val; selected = t; best = w; }
		}
		std::puts("");
		std::fflush(stdout);
	}
	if (!selected) { return 1; }
	std::printf("selected round %d, loss %.6f, weight changes", selected, lowest);
	size_t from = 0;
	for (size_t to : { Commands, Motor, Count })
	{
		double d = 0;
		for (; from < to; ++from) { const double x = best[from] - start[from]; d += x * x; }
		if (!(d > 0 && std::isfinite(d))) { return 1; }
		std::printf(" %.6f", std::sqrt(d));
	}
	std::puts("");
	std::ofstream file("scratch.txt");
	for (float x : best) { file << std::setprecision(std::numeric_limits<float>::max_digits10) << x << ",\n"; }
	if (!file.flush()) { return 1; }
	reportFlight("random", random);
	reportFlight("flight", start);
	reportFlight("unified", best);
	const Stack pre(start), model(best);
	assess(pre, 2700000, games, "flight");
	assess(model, 2700000, games, "unified");
	return 0;
}
}
