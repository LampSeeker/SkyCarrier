#pragma once
#include "RobustLab.h"
#include <sstream>
#include <stdexcept>

namespace robust
{
constexpr int FlightSteps = 300;

inline Vector baseline()
{
	Battle b(0);
	b.useScratchStack();
	Vector v;
	for (double x : b.commander.policy) { v.push_back(float(x)); }
	v.insert(v.end(), b.team.net->weights.begin(), b.team.net->weights.end());
	const auto& motor = b.pilot.network->weights;
	v.insert(v.end(), motor.begin(), motor.end());
	return v;
}

inline void publish(const fs::path& path, const std::string& text)
{
	auto tmp = path;
	tmp += ".tmp";
	std::ofstream file(tmp, std::ios::binary);
	file << text;
	file.close();
	if (!file) { throw std::runtime_error("cannot write " + tmp.string()); }
	fs::rename(tmp, path);
}

struct Run
{
	int rounds = 0, step = 0, selected = 0;
	Vector current, best;
	double lowest = 1e20;
	Search search{419};
	std::string history = "step,stage,train_loss,validation_loss,best_loss,error_mps,slew,altitude_m,recovery_s,stall_fraction,win_rate,hull,left\n";

	void save(const fs::path& dir) const
	{
		std::ostringstream out;
		out << std::setprecision(17) << "SkyCarrierRobust1 " << rounds << ' ' << step << ' ' << selected << ' ' << lowest
			<< ' ' << search.adam.t << '\n' << search.rng << '\n';
		for (const auto* v : { &current, &best, &search.adam.m, &search.adam.v })
		{
			out << v->size();
			for (float x : *v) { out << ' ' << x; }
			out << '\n';
		}
		out << std::quoted(history) << "\nEND\n";
		publish(dir/"checkpoint.txt", out.str());
		publish(dir/"metrics.csv", history);
	}

	void load(const fs::path& dir)
	{
		std::ifstream in(dir/"checkpoint.txt", std::ios::binary);
		std::string tag;
		in >> tag >> rounds >> step >> selected >> lowest >> search.adam.t >> search.rng;
		const int t = step <= FlightSteps ? step : step - FlightSteps;
		const auto invalid = [] { throw std::runtime_error("invalid or incomplete robust checkpoint"); };
		if (!in || tag != "SkyCarrierRobust1" || rounds < 1 || rounds > 10000 || step < 1 ||
			step > FlightSteps + rounds || selected < 0 || selected > step || t != search.adam.t || !std::isfinite(lowest)) { invalid(); }
		for (auto* v : { &current, &best, &search.adam.m, &search.adam.v })
		{
			size_t n = 0;
			const size_t dim = (v == &current || v == &best || step > FlightSteps) ? Count : Count - Motor;
			if (!(in >> n) || n != dim) { invalid(); }
			v->resize(n);
			for (auto& x : *v) { if (!(in >> x) || !std::isfinite(x) || (v == &search.adam.v && x < 0)) { invalid(); } }
		}
		if (!(in >> std::quoted(history) >> tag) || tag != "END") { invalid(); }
	}

	void record(double train, bool joint, bool validate)
	{
		std::ostringstream row;
		row << std::setprecision(10) << step << ',' << (joint ? "joint" : "flight") << ',' << train << ',';
		if (validate)
		{
			const Stack model(current);
			const auto flight = fly(model.pilot(), 3110000, 64, .8);
			double loss = flight.cost();
			Trial totals{};
			constexpr int n = 32;
			if (joint)
			{
				std::array<Trial, n> cases;
				parallel(n, [&](int i)
				{
					cases[i] = simulate(model, 3120000 + i % 16, 40 + (i/4 % 4)*4, 30, Plan(i%4), i < 16 ? 0 : 1);
				});
				for (auto& r : cases)
				{
					totals.loss += r.loss/n; totals.won += r.won/n; totals.hull += r.hull/n; totals.left += r.left/n;
				}
				loss = totals.loss + .15 * flight.cost();
			}
			if (!std::isfinite(loss)) { throw std::runtime_error("invalid validation loss"); }
			if (loss < lowest) { best = current; lowest = loss; selected = step; }
			row << loss << ',' << lowest << ',' << flight.error << ',' << flight.slew << ',' << flight.altitude << ','
				<< flight.recovery << ',' << flight.stalled << ',';
			if (joint) { row << totals.won << ',' << totals.hull << ',' << totals.left; }
			else { row << ",,"; }
		}
		else { row << ",,,,,,,,,"; }
		history += row.str() + "\n";
		std::printf("%s\n", row.str().c_str());
		std::fflush(stdout);
	}

	void advance()
	{
		if (step < FlightSteps)
		{
			Vector motor(current.begin()+Motor, current.end());
			const float decay = 1 - .9f * (step+1) / FlightSteps;
			const auto avg = search.step(motor, Vector(motor.size(), 1), 24, .006f*decay, .003f*decay,
				[](const Vector& v, unsigned seed)
				{
					const auto net = decodePilot(v);
					PilotPolicy p;
					p.network = &net;
					return fly(p, seed, 4, seed % 3 == 0 ? 0 : 1).cost();
				});
			std::copy(motor.begin(), motor.end(), current.begin()+Motor);
			++step;
			if (step % 10 == 0) { record(avg, false, true); }
			return;
		}
		if (step == FlightSteps)
		{
			current = best;
			search = Search(719);
			lowest = 1e20;
			record(0, true, true);
		}
		Vector scale(Count, .003f);
		std::fill_n(scale.begin(), Commands, .05f);
		std::fill(scale.begin()+Motor, scale.end(), .0004f);
		const auto avg = search.step(current, scale, 10, .8f, .07f, [](const Vector& v, unsigned seed)
		{
			const Stack m(v);
			const double level = seed / 4 % 3 == 0 ? 0 : 1;
			const auto trial = simulate(m, seed, 40 + (seed/12 % 3)*8, 30, Plan(seed%4), level, Variant::Full, seed/36%4 == 0);
			return trial.loss + .15 * fly(m.pilot(), seed, 4, level).cost();
		});
		++step;
		record(avg, true, (step-FlightSteps)%4 == 0 || step == FlightSteps+rounds);
	}
};

inline int train(const fs::path& dir, int rounds, bool resume, int limit)
{
	Run run;
	if (resume) { run.load(dir); }
	else
	{
		if (rounds < 1 || rounds > 10000 || !fs::create_directories(dir)) { throw std::runtime_error("choose a new run directory and 1..10000 rounds"); }
		run.rounds = rounds;
		run.best = run.current = baseline();
		run.record(0, false, true);
	}
	const int total = FlightSteps + run.rounds;
	const int stop = limit > 0 ? run.step + std::min(limit, total-run.step) : total;
	while (run.step < stop)
	{
		run.advance();
		if (run.step % 10 == 0 || run.step > FlightSteps || run.step == stop) { run.save(dir); }
	}
	if (run.step < total) { std::printf("paused at %d\n", run.step); return 0; }
	std::ostringstream out;
	for (float x : run.best) { out << std::setprecision(9) << x << ",\n"; }
	publish(dir/"best.txt", out.str());
	std::printf("selected step %d, loss %.6f\n", run.selected, run.lowest);
	return 0;
}
}
