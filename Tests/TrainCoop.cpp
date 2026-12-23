// Teaches the four drones of CoopLab.h to share out the threats, with and without knowing about each other.
// Tests/train_coop.cmd <folder> [seeds] [rounds]
// MAPPO: one actor for all drones scores every threat, a critic that sees the whole game judges the team. The two kinds
// of policy differ in nothing but whether the facts about friends reach the actor.
#include "CoopLab.h"
#include "Backprop.h"
#include "Adam.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <numeric>
#include <string>
#include <thread>

using namespace coop;

constexpr int Own = 13, PerFriend = 5, Facts = Own + PerFriend * (Drones - 1) + 2;
constexpr int Nearby = 8, Whole = Drones * 6 + Nearby * 3 + 4;
const int Workers = std::max(1, int(std::thread::hardware_concurrency()) - 2);

/** The same split every time, so that a seed gives the same run on this machine. */
template<class F> static void spread(int count, F work)
{
	std::vector<std::thread> pool;
	for (int w = 0; w < Workers; ++w) { pool.emplace_back([&, w] { for (int i = w; i < count; i += Workers) { work(i, w); } }); }
	for (auto& t : pool) { t.join(); }
}

struct Options
{
	int count = 0;
	int threat[Threats + 1];
	float facts[Threats + 1][Facts]{};
};

/** Everything it can do, each as seen by the drone. The first is to hold. */
static Options look(const View& v, bool friends)
{
	Options o;
	const Drone& me = v.drones[v.self];
	const auto others = believed(v);
	const Point post = station(v.self);
	int open = 0;
	for (const Threat& t : v.threats) { open += !t.gone; }
	const auto add = [&](int i)
	{
		float* f = o.facts[o.count];
		o.threat[o.count++] = i;
		int n = 0;
		const auto put = [&](double x) { f[n++] = float(x); };
		put(i == Hold);
		put(me.charges / double(Charges));
		put(me.rest);
		put(open / 8.);
		if (i == Hold) { n = Own; }
		else
		{
			const Threat& t = v.threats[i];
			const double s = reach(me, t), left = length(t.at);
			int sooner = 0, closer = 0;
			for (const Threat& u : v.threats) { sooner += !u.gone && length(u.at) < left; }
			// Known without a word from anybody: who waits on that side.
			const auto side = [&](int d) { const Point p = station(d); return (p.x * t.at.x + p.y * t.at.y) / std::max(left, 1e-9); };
			for (int d = 0; d < Drones; ++d) { closer += side(d) > side(v.self); }
			put(s < 0);
			put(std::max(s, 0.) / 10);
			put(left / 15);
			put(s < 0 ? 0 : (left - s) / 10);
			put(length(t.at - me.at) / 15);
			put(me.target == i);
			put(sooner / 4.);
			put((post.x * t.at.x + post.y * t.at.y) / std::max(left, 1e-9));
			put(closer / 3.);
		}
		if (!friends) { return; }
		struct Mate { double s; const Drone* d; };
		std::array<Mate, Drones - 1> mates;
		int k = 0;
		for (int d = 0; d < Drones; ++d)
		{
			if (d == v.self) { continue; }
			const double s = i == Hold ? 0 : others[d].charges ? reach(others[d], v.threats[i]) : -1;
			mates[k++] = { s < 0 ? 30 : s, &others[d] };
		}
		std::stable_sort(mates.begin(), mates.end(), [](const Mate& a, const Mate& b) { return a.s < b.s; });
		for (const Mate& m : mates)
		{
			put(m.s >= 30);
			put(m.s >= 30 ? 0 : m.s / 10);
			put(m.d->charges / double(Charges));
			put(i != Hold && m.d->target == i);
			put(m.d->target == Hold || v.threats[m.d->target].gone);
		}
		put(v.heard < v.now);
		put(std::min(v.now - v.heard, 20.) / 10);
	};
	add(Hold);
	for (int i = 0; i < Threats; ++i) { if (!v.threats[i].gone) { add(i); } }
	return o;
}

using State = std::array<float, Whole>;

/** What the critic sees, in training only. */
static State everything(double now, const std::array<Drone, Drones>& drones, const std::vector<Threat>& threats)
{
	State x{};
	int n = 0;
	const auto put = [&](double v) { x[n++] = float(v); };
	for (const Drone& d : drones)
	{
		put(d.at.x / 10); put(d.at.y / 10); put(d.charges / double(Charges)); put(d.rest);
		const bool out = d.target != Hold && !threats[d.target].gone;
		put(out ? threats[d.target].at.x / 10 : 0); put(out ? threats[d.target].at.y / 10 : 0);
	}
	std::vector<Point> open;
	int later = 0, charges = 0;
	for (const Threat& t : threats)
	{
		if (!t.gone && t.appears <= now) { open.push_back(t.at); }
		later += t.appears > now;
	}
	for (const Drone& d : drones) { charges += d.charges; }
	std::sort(open.begin(), open.end(), [](Point a, Point b) { return length(a) < length(b); });
	put(open.size() / 8.); put(later / 8.); put(charges / 20.); put(now / 30);
	for (int i = 0; i < Nearby; ++i)
	{
		const bool is = i < int(open.size());
		put(is); put(is ? open[i].x / 10 : 0); put(is ? open[i].y / 10 : 0);
	}
	return x;
}

struct Choice { Options options; int picked = 0, step = 0; float chance = 0, advantage = 0; };
struct Moment { State state; float value = 0, goal = 0; double score = 0; };
struct Episode { std::vector<Choice> choices; std::vector<Moment> moments; Result result; };

static void chances(const Net& actor, const Options& o, std::array<float, Threats + 1>& p, Net::Pass* passes = nullptr)
{
	float most = -1e9f, sum = 0;
	for (int c = 0; c < o.count; ++c)
	{
		Net::Pass pass;
		actor.run(o.facts[c], pass);
		most = std::max(most, p[c] = pass.y[0]);
		if (passes) { passes[c] = pass; }
	}
	for (int c = 0; c < o.count; ++c) { sum += p[c] = std::exp(p[c] - most); }
	for (int c = 0; c < o.count; ++c) { p[c] /= sum; }
}

static Episode collect(const Net& actor, const Net& critic, bool friends, unsigned seed, bool cut)
{
	Episode e;
	std::mt19937 random(seed ^ 0x51a7u);
	e.result = play([&](const View& v)
	{
		if (!v.drones[v.self].charges) { return Hold; }
		Choice c{ look(v, friends) };
		std::array<float, Threats + 1> p;
		chances(actor, c.options, p);
		float left = random() / 4294967296.f;
		while (c.picked + 1 < c.options.count && (left -= p[c.picked]) > 0) { ++c.picked; }
		c.chance = std::log(p[c.picked] + 1e-9f);
		c.step = int(e.moments.size()) - 1;
		e.choices.push_back(c);
		return c.options.threat[c.picked];
	}, seed, cut, Drones, [&](double now, const auto& drones, const auto& threats, const Result& r)
	{
		Moment m{ everything(now, drones, threats) };
		Net::Pass pass;
		critic.run(m.state.data(), pass);
		m.value = pass.y[0];
		m.score = .5 * (r.handled - r.leaks); // the team's, nobody is paid for his own
		e.moments.push_back(m);
	});
	// The last moment is the end, worth nothing more.
	std::vector<float> advantage(e.moments.size());
	double run = 0, next = 0;
	for (int i = int(e.moments.size()) - 2; i >= 0; --i)
	{
		Moment& m = e.moments[i];
		const double delta = e.moments[i + 1].score - m.score + .995 * next - m.value;
		run = delta + .995 * .95 * run;
		advantage[i] = float(run);
		m.goal = float(run + m.value);
		next = m.value;
	}
	e.moments.pop_back();
	for (Choice& c : e.choices) { c.advantage = advantage[c.step]; }
	return e;
}

static void learn(const std::vector<Episode>& episodes, Net& actor, Net& critic, Adam& adamA, Adam& adamC, float rate, std::mt19937& random)
{
	std::vector<const Choice*> choices;
	std::vector<const Moment*> moments;
	double mean = 0, var = 0;
	for (const Episode& e : episodes)
	{
		for (const Choice& c : e.choices) { choices.push_back(&c); mean += c.advantage; }
		for (const Moment& m : e.moments) { moments.push_back(&m); }
	}
	mean /= choices.size();
	for (const Choice* c : choices) { var += (c->advantage - mean) * (c->advantage - mean) / choices.size(); }
	const float scale = float(1 / std::sqrt(var + 1e-8));
	const auto descend = [&](auto& all, Net& net, Adam& adam, float speed, auto&& one)
	{
		constexpr int Batch = 4096;
		std::shuffle(all.begin(), all.end(), random);
		for (int from = 0; from == 0 || from + Batch / 2 < int(all.size()); from += Batch)
		{
			const int n = std::min(Batch, int(all.size()) - from);
			std::vector<std::vector<float>> g(Workers, std::vector<float>(net.size()));
			spread(n, [&](int i, int w) { one(*all[from + i], n, g[w]); });
			for (int w = 1; w < Workers; ++w) { for (size_t i = 0; i < g[0].size(); ++i) { g[0][i] += g[w][i]; } }
			adam.step(net.weights, g[0], speed);
		}
	};
	for (int epoch = 0; epoch < 3; ++epoch)
	{
		descend(choices, actor, adamA, rate, [&](const Choice& c, int n, std::vector<float>& g)
		{
			std::array<float, Threats + 1> p;
			std::array<Net::Pass, Threats + 1> passes;
			chances(actor, c.options, p, passes.data());
			float entropy = 0;
			for (int i = 0; i < c.options.count; ++i) { entropy -= p[i] * std::log(p[i] + 1e-9f); }
			const float ratio = std::exp(std::log(p[c.picked] + 1e-9f) - c.chance), gain = float(c.advantage - mean) * scale;
			const bool clipped = (gain > 0 && ratio > 1.2f) || (gain < 0 && ratio < .8f);
			for (int i = 0; i < c.options.count; ++i)
			{
				const float error = ((clipped ? 0 : -gain * ratio * ((i == c.picked) - p[i])) + .005f * p[i] * (std::log(p[i] + 1e-9f) + entropy)) / n;
				back(actor, c.options.facts[i], passes[i], &error, g);
			}
		});
		descend(moments, critic, adamC, 1e-3f, [&](const Moment& m, int n, std::vector<float>& g)
		{
			Net::Pass pass;
			critic.run(m.state.data(), pass);
			const float error = (pass.y[0] - m.goal) / n;
			back(critic, m.state.data(), pass, &error, g);
		});
	}
}

/**
 * As trained it draws from its chances: drones that share one network and see much the same would otherwise all pick the same.
 * `greedy` takes the likeliest instead. The draw comes from the View, so that an episode can be repeated.
 */
static int decide(const Net& actor, const View& v, bool friends, bool greedy = false)
{
	const Options o = look(v, friends);
	std::array<float, Threats + 1> p;
	chances(actor, o, p);
	if (greedy) { return o.threat[std::max_element(p.begin(), p.begin() + o.count) - p.begin()]; }
	const Point mark = v.threats[0].at; // differs from episode to episode
	std::seed_seq seed{ unsigned(v.self), unsigned(v.now / Tick), unsigned(int(mark.x * 1e6)), unsigned(int(mark.y * 1e6)) };
	float left = std::mt19937(seed)() / 4294967296.f;
	int c = 0;
	while (c + 1 < o.count && (left -= p[c]) > 0) { ++c; }
	return o.threat[c];
}

struct Exam { double leaks = 0, overlap = 0, clean = 0; std::vector<double> each; };

template<class P> static Exam exam(P policy, unsigned seeds, int games, bool cut)
{
	std::vector<Result> all(games);
	spread(games, [&](int g, int) { all[g] = play(policy, seeds + g, cut); });
	Exam e;
	for (const Result& r : all)
	{
		e.leaks += r.leaks / games; e.overlap += r.overlap / games; e.clean += (r.leaks == 0) * 100. / games;
		e.each.push_back(r.leaks);
	}
	return e;
}

static Net train(bool friends, unsigned seed, int rounds, std::ofstream& curve)
{
	std::mt19937 random(seed);
	std::normal_distribution<float> noise;
	Net actor(Facts, 1), critic(Whole, 1);
	for (Net* n : { &actor, &critic })
	{
		const int last = n->size() - (Net::Hidden + 1) * n->out;
		for (int i = 0; i < n->size(); ++i) { n->weights[i] = noise(random) * (i < last ? .14f : .01f); }
	}
	Adam adamA, adamC;
	Net best = actor;
	double least = 1e9;
	for (int round = 1; round <= rounds; ++round)
	{
		std::vector<Episode> episodes(256);
		const unsigned from = 1000000 + unsigned(random() % 1000000000);
		spread(int(episodes.size()), [&](int i, int) { episodes[i] = collect(actor, critic, friends, from + i, i % 4 != 0); });
		learn(episodes, actor, critic, adamA, adamC, 1e-3f * float(1 - .9 * round / rounds), random);
		if (round % 10 == 0 || round == rounds)
		{
			double leaks = 0;
			for (const Episode& e : episodes) { leaks += e.result.leaks / episodes.size(); }
			// Picked on other episodes than the final exam.
			const double checked = exam([&](const View& v) { return decide(actor, v, friends); }, 300000, 1000, true).leaks;
			curve << (friends ? "shared" : "solo") << ',' << seed << ',' << round << ',' << leaks << ',' << checked << std::endl;
			if (checked < least)
			{
				least = checked;
				best = actor;
			}
		}
	}
	return best;
}

int main(int argc, char** argv)
{
	if (argc < 2) { std::puts("train_coop.cmd <folder> [seeds] [rounds]"); return 2; }
	const std::filesystem::path folder = argv[1];
	const int seeds = argc > 2 ? std::max(1, std::atoi(argv[2])) : 5, rounds = argc > 3 ? std::max(1, std::atoi(argv[3])) : 300;
	if (std::filesystem::exists(folder / "curve.csv")) { std::puts("that folder already holds a run"); return 1; }
	std::filesystem::create_directories(folder);
	std::ofstream curve(folder / "curve.csv"), out(folder / "summary.csv");
	if (!curve || !out) { std::puts("cannot write there"); return 1; }
	curve << "policy,seed,round,explored_leaks,check_leaks\n";
	out << "policy,seed,link,leaks,ci95,clean_percent,overlap_s,against_rules,against_ci95\n";

	constexpr int Games = 4000;
	Exam rules[2];
	const auto report = [&](const char* name, unsigned seed, auto policy, bool reference = false)
	{
		for (const bool cut : { false, true })
		{
			Exam e = exam(policy, 200000, Games, cut);
			if (reference) { rules[cut] = e; }
			// Paired: every policy meets the same episodes.
			double square = 0, change = 0, spreadOut = 0;
			for (int g = 0; g < Games; ++g)
			{
				const double d = e.each[g] - rules[cut].each[g];
				square += e.each[g] * e.each[g] / Games;
				change += d / Games;
				spreadOut += d * d / Games;
			}
			const double ci = 1.96 * std::sqrt((square - e.leaks * e.leaks) / Games), paired = 1.96 * std::sqrt(std::max(0., spreadOut - change * change) / Games);
			out << name << ',' << seed << ',' << (cut ? "cut" : "on") << ',' << e.leaks << ',' << ci << ',' << e.clean << ',' << e.overlap << ',' << change << ',' << paired << std::endl;
			std::printf("%-13s seed %u link %-3s leaks %5.2f +-%.2f  no leak %4.1f%%  overlap %5.1f s  against rules %+.2f +-%.2f\n", name, seed, cut ? "cut" : "on", e.leaks, ci, e.clean, e.overlap, change, paired);
			std::fflush(stdout);
		}
	};
	report("rules", 0, planned, true);
	report("nearest", 0, nearest);
	const auto start = std::chrono::steady_clock::now();
	for (int s = 1; s <= seeds; ++s)
	{
		for (const bool friends : { false, true })
		{
			const Net actor = train(friends, s, rounds, curve);
			std::ofstream weights(folder / ((friends ? "shared-" : "solo-") + std::to_string(s) + ".txt"));
			weights.precision(9);
			for (const float w : actor.weights) { weights << w << ",\n"; }
			report(friends ? "shared" : "solo", s, [&](const View& v) { return decide(actor, v, friends); });
			report(friends ? "shared-greedy" : "solo-greedy", s, [&](const View& v) { return decide(actor, v, friends, true); });
			if (friends) { report("masked", s, [&](const View& v) { return decide(actor, v, false); }); }
			std::printf("%.0f s\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
			std::fflush(stdout);
		}
	}
}
