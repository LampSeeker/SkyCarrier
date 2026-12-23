// Teaches the commander by playing raids against an attacker that learns too. Tests/train.cmd [rounds]
// Reinforcement learning without gradients ("evolution strategies"): try random changes to the policy, move towards
// those that did better. The attacker shifts towards the plans the present policy does worst against.
#include "Lab.h"

#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <numeric>
#include <thread>

using namespace flight;
using Policy = Commander::Policy;

struct Job { Policy policy; int own, foes; Plan plan; unsigned seed; bool training = true; double won = 0, score = 0; };

static void play(std::vector<Job>& jobs)
{
	std::atomic<size_t> next{ 0 };
	std::vector<std::thread> pool;
	for (int w = std::max(1, int(std::thread::hardware_concurrency()) - 2); w > 0; --w)
	{
		pool.emplace_back([&]
		{
			for (size_t i; (i = next++) < jobs.size();)
			{
				Job& j = jobs[i];
				lab::Raid r(j.own, j.foes, j.plan, j.seed, j.training);
				r.battle.commander.policy = j.policy;
				r.play();
				j.won = r.won();
				j.score = j.won + .3 * std::max(r.hull, 0.) / 100 + .3 * (1 - r.battle.count(true) / double(j.foes)) + .2 * r.left() / j.own;
			}
		});
	}
	for (auto& t : pool) { t.join(); }
}

// From one wing to the size of the real game. Small raids are quick and show plainly what an order did.
struct Stage { const char* name; int least, most, foes; double share; }; // own drones in wings of eight, share of the rounds
constexpr Stage Stages[] = { { "one wing", 8, 16, 6, .25 }, { "a few wings", 16, 32, 14, .3 }, { "full raid", 40, 56, 30, .45 } };

static int wings(const Stage& s, unsigned n) { return s.least + int(n % ((s.most - s.least) / 8 + 1)) * 8; }

// Raids never used in training, the same ones for every policy.
static double exam(const char* name, const Policy& policy, int games)
{
	std::vector<Job> jobs;
	for (int g = 0; g < games; ++g) for (const int own : { 40, 44, 48, 56 }) for (int p = 0; p < Plans; ++p) { jobs.push_back({ policy, own, 30, Plan(p), 900000u + g, false }); }
	play(jobs);
	double won = 0, score = 0, by[Plans] = {};
	for (const Job& j : jobs) { won += j.won / jobs.size(); score += j.score / jobs.size(); by[int(j.plan)] += j.won * Plans / jobs.size(); }
	std::printf("%-10s %zu raids: won %.3f +-%.3f, score %.3f | mass %.2f feint %.2f pincer %.2f flank %.2f\n", name, jobs.size(), won, std::sqrt(won * (1 - won) / jobs.size()), score, by[0], by[1], by[2], by[3]);
	std::fflush(stdout);
	return won;
}

int main(int argc, char** argv)
{
	const int rounds = argc > 1 ? std::atoi(argv[1]) : 50, games = argc > 2 ? std::atoi(argv[2]) : 50;
	constexpr int Tries = 24, Raids = 16; // tries come in opposite pairs
	constexpr double Spread = .6, Step = .5;
	std::mt19937 random(7);
	std::normal_distribution<> noise;
	Policy policy{};
	std::array<double, Plans> plans{ .25, .25, .25, .25 };
	const auto start = std::chrono::steady_clock::now();
	exam("rules", policy, games);
	int stage = 0;
	double until = Stages[0].share;
	for (int round = 1; round <= rounds; ++round)
	{
		if (round > until * rounds + 1e-9 && stage + 1 < int(std::size(Stages)))
		{
			until += Stages[++stage].share;
			plans = { .25, .25, .25, .25 }; // what worked against a wing says little about the next size
		}
		const Stage& s = Stages[stage];
		std::vector<Policy> changes(Tries);
		for (Policy& c : changes) for (double& v : c) { v = noise(random); }
		std::vector<Job> jobs;
		std::discrete_distribution<> pick(plans.begin(), plans.end());
		std::vector<Job> raids; // every try meets the same ones
		for (int r = 0; r < Raids; ++r) { raids.push_back({ {}, wings(s, random()), s.foes, Plan(pick(random)), unsigned(random() % 900000) }); }
		for (int t = 0; t < 2 * Tries; ++t)
		{
			Policy p = policy;
			for (size_t i = 0; i < p.size(); ++i) { p[i] += (t % 2 ? -Spread : Spread) * changes[t / 2][i]; }
			for (Job j : raids) { j.policy = p; jobs.push_back(j); }
		}
		play(jobs);
		std::vector<double> score(2 * Tries);
		for (size_t i = 0; i < jobs.size(); ++i) { score[i / Raids] += jobs[i].score / Raids; }
		std::vector<int> order(score.size());
		std::iota(order.begin(), order.end(), 0);
		std::sort(order.begin(), order.end(), [&](int a, int b) { return score[a] < score[b]; });
		std::vector<double> rank(score.size());
		for (size_t i = 0; i < order.size(); ++i) { rank[order[i]] = double(i) / (order.size() - 1) - .5; }
		for (size_t i = 0; i < policy.size(); ++i)
		{
			double g = 0;
			for (int t = 0; t < Tries; ++t) { g += (rank[2 * t] - rank[2 * t + 1]) * changes[t][i] / Tries; }
			policy[i] += Step * g;
		}
		if (round % 5 == 0)
		{
			// The attacker's turn. No plan drops out, so that none is forgotten.
			std::array<double, Plans> did{};
			std::vector<Job> tests;
			for (int g = 0; g < 80; ++g) for (int p = 0; p < Plans; ++p) { tests.push_back({ policy, wings(s, g), s.foes, Plan(p), unsigned(random() % 900000) }); }
			play(tests);
			double sum = 0;
			for (const Job& j : tests) { did[int(j.plan)] += j.score / 80; }
			for (int p = 0; p < Plans; ++p) { sum += plans[p] = std::max(plans[p] * std::exp(-1.5 * did[p]), 1e-9); }
			for (double& p : plans) { p = .1 + .6 * p / sum; }
			std::printf("%-11s round %3d, %4.0f s: score %.3f %.3f %.3f %.3f, attacker picks %.2f %.2f %.2f %.2f\n", s.name, round, std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(),
				did[0], did[1], did[2], did[3], plans[0], plans[1], plans[2], plans[3]);
			std::fflush(stdout);
		}
	}
	exam("learned", policy, games);
	for (const double v : policy) { std::printf("%.3f, ", v); }
	std::puts("");
}
