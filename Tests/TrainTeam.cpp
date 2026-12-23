// Teaches the drones to work together. Tests/train_team.cmd [rounds] [exam games per case]
// MAPPO in small: all drones share one actor, a critic that also sees the state of the whole battle judges them, and
// PPO moves the actor in small steps. The raids grow from a few drones to the size of the real game.
#include "Lab.h"
#include "Duel.h"
#include "Backprop.h"
#include "ControlPPO.h"
#include "PilotEvaluation.h"

#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <functional>
#include <numeric>
#include <thread>
#include <string_view>

using namespace flight;

constexpr int Whole = 5; // facts about the battle that only the critic sees
constexpr int Beside = Team::Friends * 2, CriticIn = Team::Full + Whole + Beside; // and what the friends next to it are up to
const int Workers = std::max(1, int(std::thread::hardware_concurrency()) - 2);

static void spread(size_t count, const std::function<void(size_t, int)>& work)
{
	std::atomic<size_t> next{ 0 };
	std::vector<std::thread> pool;
	for (int w = 0; w < Workers; ++w) { pool.emplace_back([&, w] { for (size_t i; (i = next++) < count;) { work(i, w); } }); }
	for (auto& t : pool) { t.join(); }
}

struct Sample
{
	std::array<float, CriticIn> view;
	int allowed, move, pace;
	float chance, value = 0, advantage = 0, goal = 0;
};

struct Raid
{
	int own, foes;
	Plan plan;
	unsigned seed;
	std::vector<Sample> samples;
	std::vector<control::Step> controls;
	Commander::Policy command = Commander::Learned;
	bool won = false;
	double score = 0;
	std::array<int, Moves> moves{};
	std::array<int, Paces> paces{};
	bool duel = false;
};

/** A duel with the face of a raid. Every other wing of ours strikes. */
struct DuelRaid
{
	lab::Duel d;
	Battle& battle = d.b;
	double hull = 100, now = 0;

	explicit DuelRaid(unsigned seed) : d(seed, 1, false) { d.counting = false; }
	bool over() const { return d.over(); }
	bool won() const { return d.hull[1] <= 0 && d.hull[0] > 0; }
	int left() const { return d.stock[0] + battle.count(false); }
	double damage() const { return (100 - std::max(d.hull[1], 0.)) / 100; }
	void step(double seconds) { d.step(seconds); hull = d.hull[0]; now = d.now; }
};
static double damage(const lab::Raid&) { return 0; }
static double damage(const DuelRaid& r) { return r.damage(); }

/** Plays one battle and works out what every decision was worth. */
template<class Game>
static void collect(Game& r, Raid& job, const Net& actor, const Net& critic, bool stack, const NeuralPilot* pilot, const control::Critic* value)
{
	Battle& b = r.battle;
	if (stack) { b.useLearnedStack(); }
	else { b.commander.policy = Commander::Learned; }
	control::Trace trace(job.seed ^ 0x9871u);
	if (pilot)
	{
		b.commander.policy = job.command;
		b.pilot.network = pilot;
		trace.slot = int(trace.random() % job.own);
		b.controlTrace = &trace;
	}
	b.team.net = &actor;
	b.team.explore = true;
	struct Mark { Sample sample; double tally; };
	std::map<int, std::vector<Mark>> paths;
	std::map<int, double> ended;
	std::map<int, int> credit;
	const auto whole = [&] // what the side as a whole has gained
	{
		return 1. * b.kills / job.foes - .5 * (job.own - r.left()) / job.own - .7 * (100 - std::max(r.hull, 0.)) / 100 + .7 * damage(r);
	};
	const auto tally = [&](int id) { return whole() + .05 * credit[id] + .03 * b.team.merit[id]; };
	size_t read = 0;
	while (!r.over())
	{
		const size_t before = trace.path.size();
		const double start = pilot ? whole() : 0;
		r.step(1. / 30);
		if (trace.path.size() > before) { trace.path.back().reward += float(whole() - start); }
		for (auto& [id, path] : paths)
		{
			if (ended.count(id)) { continue; }
			if (const Drone* d = b.drone(id)) { credit[id] = d->credit; }
			else { ended[id] = tally(id) - (std::any_of(b.events.begin(), b.events.end(), [id = id](const Event& e) { return e.kind == Event::Landed && e.id == id; }) ? 0 : .15); }
		}
		for (; read < b.team.log.size(); ++read)
		{
			const Team::Step& s = b.team.log[read];
			Mark m{ { {}, s.allowed, s.move, s.pace, s.chance }, tally(s.id) };
			std::copy(s.view.begin(), s.view.end(), m.sample.view.begin());
			const double facts[Whole] = { b.count(false) / 50., b.count(true) / 30., b.count(false) / (b.count(true) + 1.) / 3, r.hull / 100, r.now / 200 };
			for (int i = 0; i < Whole; ++i) { m.sample.view[Team::Full + i] = float(facts[i]); }
			std::copy(s.beside.begin(), s.beside.end(), m.sample.view.end() - Beside);
			Net::Pass p;
			critic.run(m.sample.view.data(), p);
			m.sample.value = p.y[0];
			paths[s.id].push_back(m);
			++job.moves[s.move];
			++job.paces[s.pace];
		}
	}
	job.won = r.won();
	job.score = whole() + job.won;
	if (pilot)
	{
		trace.finish(*value, job.won);
		job.controls = std::move(trace.path);
	}
	for (auto& [id, path] : paths)
	{
		// Generalised advantage estimation over the drone's own decisions.
		double next = 0, run = 0, after = ended.count(id) ? ended[id] : tally(id) + (job.won ? .5 : -.5);
		for (size_t i = path.size(); i-- > 0;)
		{
			Sample& s = path[i].sample;
			const double delta = after - path[i].tally + .98 * next - s.value;
			run = delta + .98 * .95 * run;
			s.advantage = float(run);
			s.goal = float(run + s.value);
			next = s.value;
			after = path[i].tally;
		}
		for (Mark& m : path) { job.samples.push_back(m.sample); }
	}
}

static void collect(Raid& job, const Net& actor, const Net& critic, bool stack, const NeuralPilot* pilot = nullptr, const control::Critic* value = nullptr)
{
	if (job.duel) { DuelRaid r(job.seed); collect(r, job, actor, critic, stack, pilot, value); }
	else { lab::Raid r(job.own, job.foes, job.plan, job.seed, true); collect(r, job, actor, critic, stack, pilot, value); }
}

static void learn(std::vector<Sample>& all, Net& actor, Net& critic, Adam& adamA, Adam& adamC, float rate, std::mt19937& random)
{
	double mean = 0, var = 0;
	for (const Sample& s : all) { mean += s.advantage / all.size(); }
	for (const Sample& s : all) { var += (s.advantage - mean) * (s.advantage - mean) / all.size(); }
	const float scale = float(1 / std::sqrt(var + 1e-8));
	std::vector<int> order(all.size());
	std::iota(order.begin(), order.end(), 0);
	constexpr size_t Batch = 4096, Chunk = 128;
	for (int epoch = 0; epoch < 4; ++epoch)
	{
		std::shuffle(order.begin(), order.end(), random);
		for (size_t from = 0; from + 512 < all.size(); from += Batch)
		{
			const size_t n = std::min(Batch, all.size() - from);
			std::vector<std::vector<float>> ga(Workers, std::vector<float>(actor.size())), gc(Workers, std::vector<float>(critic.size()));
			spread((n + Chunk - 1) / Chunk, [&](size_t c, int w)
			{
				for (size_t k = c * Chunk; k < std::min(n, (c + 1) * Chunk); ++k)
				{
					const Sample& s = all[order[from + k]];
					Net::Pass p;
					actor.run(s.view.data(), p);
					// Two choices at once, the move and, for a network that has it, the pace.
					float chance[Moves + Paces] = {}, entropy[2] = {};
					const int choices = actor.out > Moves ? 2 : 1, chosen[2] = { s.move, Moves + s.pace };
					float now = 0;
					for (int head = 0; head < choices; ++head)
					{
						const int first = head * Moves, last = head ? Moves + Paces : Moves;
						float most = -1e9f, sum = 0;
						for (int i = first; i < last; ++i) { if (s.allowed >> i & 1) { most = std::max(most, p.y[i]); } }
						for (int i = first; i < last; ++i) { if (s.allowed >> i & 1) { sum += chance[i] = std::exp(p.y[i] - most); } }
						for (int i = first; i < last; ++i) { chance[i] /= sum; if (chance[i] > 0) { entropy[head] -= chance[i] * std::log(chance[i]); } }
						now += std::log(chance[chosen[head]] + 1e-9f);
					}
					const float ratio = std::exp(now - s.chance), gain = float(s.advantage - mean) * scale;
					const bool clipped = (gain > 0 && ratio > 1.2f) || (gain < 0 && ratio < .8f);
					float error[Moves + Paces] = {};
					for (int i = 0; i < actor.out; ++i)
					{
						if (!(s.allowed >> i & 1)) { continue; }
						if (!clipped) { error[i] -= gain * ratio * ((i == chosen[i >= Moves]) - chance[i]) / n; }
						error[i] += .005f * chance[i] * (std::log(chance[i] + 1e-9f) + entropy[i >= Moves]) / n; // keeps trying things
					}
					back(actor, s.view.data(), p, error, ga[w]);
					critic.run(s.view.data(), p);
					const float off[8] = { (p.y[0] - s.goal) / n };
					back(critic, s.view.data(), p, off, gc[w]);
				}
			});
			for (int w = 1; w < Workers; ++w)
			{
				for (size_t i = 0; i < ga[0].size(); ++i) { ga[0][i] += ga[w][i]; }
				for (size_t i = 0; i < gc[0].size(); ++i) { gc[0][i] += gc[w][i]; }
			}
			adamA.step(actor.weights, ga[0], rate);
			adamC.step(critic.weights, gc[0], 1e-3f);
		}
	}
}

/** The worst relative error of back() against nudging the weights. */
static double checkGradient(std::mt19937& random)
{
	std::normal_distribution<float> noise;
	Net net(7, 3);
	for (float& w : net.weights) { w = noise(random) * .3f; }
	float x[7], pull[8] = { 1, -2, .5f };
	for (float& v : x) { v = noise(random); }
	Net::Pass p;
	net.run(x, p);
	std::vector<float> grad(net.size());
	back(net, x, p, pull, grad);
	const auto value = [&] { net.run(x, p); return double(p.y[0]) * pull[0] + double(p.y[1]) * pull[1] + double(p.y[2]) * pull[2]; };
	double worst = 0;
	for (int i = 0; i < net.size(); i += 11)
	{
		const float was = net.weights[i];
		net.weights[i] = was + .01f;
		const double up = value();
		net.weights[i] = was - .01f;
		const double down = value();
		net.weights[i] = was;
		worst = std::max(worst, std::abs((up - down) / .02 - grad[i]) / (std::abs(grad[i]) + .05));
	}
	return worst;
}

/** Raids of full size with the long approach, never used in training, the same ones for all. */
static double exam(const char* name, const Net* net, int games, unsigned seeds, const PilotPolicy& pilot, bool stack, const Commander::Policy& command = Commander::Learned)
{
	struct Out { double won, hull, left; int plan; };
	const int sizes[] = { 40, 44, 48, 56 };
	std::vector<Out> out(games * 16);
	spread(out.size(), [&](size_t i, int)
	{
		lab::Raid r(sizes[i % 16 / 4], 30, Plan(i % 4), seeds + unsigned(i / 16));
		if (stack) { r.battle.commander.adviceReach = 1; }
		r.battle.commander.policy = command;
		r.battle.pilot = pilot;
		r.battle.team.net = net;
		r.play();
		out[i] = { double(r.won()), std::max(r.hull, 0.), double(r.left()), int(i % 4) };
	});
	double won = 0, hull = 0, left = 0, by[4] = {};
	for (const Out& o : out) { won += o.won; hull += o.hull / out.size(); left += o.left / out.size(); by[o.plan] += o.won * 4 / out.size(); }
	won /= out.size();
	std::printf("%-10s %zu raids: won %.3f +-%.3f, hull %.0f, left %.1f | mass %.2f feint %.2f pincer %.2f flank %.2f\n", name, out.size(), won, std::sqrt(won * (1 - won) / out.size()), hull, left, by[0], by[1], by[2], by[3]);
	std::fflush(stdout);
	return pilot.network ? won + .001 * hull + .001 * left : won;
}

#include "JointTraining.h"
#include "ScratchTraining.h"
#include "RobustAudit.h"
#include "Motion.h"

int main(int argc, char** argv)
{
	try
	{
		if (argc >= 3 && std::string_view(argv[1]) == "-audit")
		{
			return robust::audit(argv[2], argc > 3 ? std::stoi(argv[3]) : 3);
		}
		if (argc >= 4 && std::string_view(argv[1]) == "-robust")
		{
			return robust::train(argv[2], std::stoi(argv[3]), false, argc > 4 ? std::stoi(argv[4]) : 0);
		}
		if (argc >= 3 && std::string_view(argv[1]) == "-resume")
		{
			return robust::train(argv[2], 0, true, argc > 3 ? std::stoi(argv[3]) : 0);
		}
	}
	catch (const std::exception& e) { std::fprintf(stderr, "training: %s\n", e.what()); return 1; }
	const int rounds = argc > 1 ? std::atoi(argv[1]) : 100, games = argc > 2 ? std::atoi(argv[2]) : 50;
	if (games < 1 || games > 10000) { return 2; }
	if (argc > 1 && std::string_view(argv[1]) == "-motion") { return motion::compare(games, argc > 3 ? argv[3] : nullptr); }
	if (argc > 1 && std::string_view(argv[1]) == "-compare-scratch") { return scratch::compare(games); }
	if (argc > 1 && std::string_view(argv[1]) == "-compare")
	{
		exam("original", &Battle::learnedTeam(), games, 950000, {}, true);
		exam("pilot", &Battle::learnedTeam(), games, 950000, Battle::learnedPilot(), true);
		return 0;
	}
	if (argc > 1 && std::string_view(argv[1]) == "-compare-joint")
	{
		Battle b(0);
		b.useJointStack();
		compareJoint({ b.commander.policy, *b.team.net, *b.pilot.network }, games, 1020000);
		return 0;
	}
	if (rounds > 0 && argc == 4 && std::string_view(argv[3]) == "-scratch") { return scratch::train(rounds, games); }
	if (rounds > 0 && argc == 4 && std::string_view(argv[3]) == "-joint") { return trainJoint(rounds, games); }
	if (rounds > 0 && argc == 4 && std::string_view(argv[3]) == "-rejoint") { return retrainJoint(rounds, games, false); }
	if (rounds > 0 && argc == 4 && std::string_view(argv[3]) == "-pace") { return retrainJoint(rounds, games, true); }
	if (rounds < 1 || (argc > 3 && std::string_view(argv[3]) != "-pilot")) { return 2; }
	const bool stack = argc > 3;
	const PilotPolicy pilot = stack ? Battle::learnedPilot() : PilotPolicy{};
	struct Stage { const char* name; int least, most, foes, raids; double share; };
	constexpr Stage Stages[] = { { "a few", 4, 8, 4, 224, .25 }, { "wings", 16, 24, 14, 84, .3 }, { "full raid", 40, 56, 30, 42, .45 } };
	std::mt19937 random(11);
	std::normal_distribution<float> noise;
	const double wrong = checkGradient(random);
	std::printf("gradient error %.4f\n", wrong);
	if (wrong > .02) { return 1; }
	Net actor(Team::Seen, Moves), critic(CriticIn, 1);
	for (Net* n : { &actor, &critic })
	{
		const int last = n->size() - (Net::Hidden + 1) * n->out;
		for (int i = 0; i < n->size(); ++i) { n->weights[i] = noise(random) * (i < last ? .14f : .01f); }
	}
	actor.weights[actor.size() - (Net::Hidden + 1) * (Moves - 1) - 1] = 2; // starts out mostly doing what the rules say
	Adam adamA, adamC;
	const auto start = std::chrono::steady_clock::now();
	exam("rules", nullptr, games, 900000, pilot, stack);
	Net best = actor;
	double bestWon = -1;
	for (int round = 1; round <= rounds; ++round)
	{
		int stage = 0;
		for (double until = Stages[0].share; stage < 2 && round > until * rounds; until += Stages[++stage].share) {}
		const Stage& s = Stages[stage];
		std::vector<Raid> raids;
		for (int i = 0; i < s.raids; ++i) { raids.push_back({ s.least + int(random() % ((s.most - s.least) / 4 + 1)) * 4, s.foes, Plan(random() % Plans), unsigned(random() % 800000) }); }
		spread(raids.size(), [&](size_t i, int) { collect(raids[i], actor, critic, stack); });
		std::vector<Sample> all;
		double won = 0, score = 0, total = 0;
		std::array<double, Moves> moves{};
		for (Raid& r : raids)
		{
			all.insert(all.end(), r.samples.begin(), r.samples.end());
			won += double(r.won) / raids.size();
			score += r.score / raids.size();
			for (int i = 0; i < Moves; ++i) { moves[i] += r.moves[i]; total += r.moves[i]; }
		}
		learn(all, actor, critic, adamA, adamC, 5e-4f * float(1 - .8 * round / rounds), random);
		if (round % 5 == 0 || round == 1)
		{
			std::printf("%-9s round %3d, %4.0f s: %zu decisions, won %.2f score %.3f | rules %.2f press %.2f flank %.2f free %.2f support %.2f evade %.2f\n", s.name, round, std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(),
				all.size(), won, score, moves[0] / total, moves[1] / total, moves[2] / total, moves[3] / total, moves[4] / total, moves[5] / total);
			std::fflush(stdout);
		}
		if (stage == 2 && round % 10 == 0 || round == rounds)
		{
			// Picked on other raids than the final exam, or luck would pick.
			if (const double w = exam("  check", &actor, std::max(games / 4, 1), 850000, pilot, stack); w > bestWon)
			{
				bestWon = w;
				best = actor;
			}
		}
	}
	exam("learned", &best, games, 900000, pilot, stack);
	std::ofstream file(argc > 3 ? "team-pilot.txt" : "team.txt");
	for (const float w : best.weights) { file << w << ",\n"; }
}
