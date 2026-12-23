#include "PilotEvaluation.h"
#include "../Source/SkyCarrier/Tactics.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <random>
#include <thread>

using namespace flight;

// Cross-entropy search on a bounded, six-parameter feedback policy.
// Each candidate flies the same commands in a generation, without combat or targeting.
using Genes = std::array<double, 6>;
static PilotPolicy decode(const Genes& g)
{
	return { g[0], g[1], g[2], g[3], g[4], g[5] };
}

int main(int argc, char** argv)
{
	if (argc != 2) { return 2; }
	const Genes low{ .5, 1, 0, 1, 0, .5 }, high{ 5, 12, 2, 12, 2, 12 };
	Genes mean{ 1 / .7, 4, 0, 3, 0, 4 }, sigma{ 1, 2, .5, 2, .5, 2 };
	std::mt19937 random(43);
	std::normal_distribution<double> noise;
	struct Candidate { Genes g; double loss; };
	constexpr int elite = 6;
	std::array<Candidate, 24> batch;
	auto best = mean;
	double validation = evaluate({}, 50000, 128).loss();
	for (int round = 0; round < 30; ++round)
	{
		std::vector<std::thread> workers;
		for (auto& c : batch)
		{
			for (size_t j = 0; j < mean.size(); ++j)
			{
				c.g[j] = std::clamp(mean[j] + sigma[j] * noise(random), low[j], high[j]);
			}
			workers.emplace_back([&c, round] { c.loss = evaluate(decode(c.g), 100 + round, 64).loss(); });
		}
		for (auto& w : workers) { w.join(); }
		std::sort(batch.begin(), batch.end(), [](const auto& a, const auto& b) { return a.loss < b.loss; });
		for (size_t j = 0; j < mean.size(); ++j)
		{
			double sum = 0, squares = 0;
			for (int k = 0; k < elite; ++k)
			{
				const double x = batch[k].g[j];
				sum += x;
				squares += x * x;
			}
			mean[j] = sum / elite;
			sigma[j] = .3 * sigma[j] + .7 * std::sqrt(std::max(.0004, squares / elite - mean[j] * mean[j]));
		}
		const double loss = evaluate(decode(mean), 50000, 128).loss();
		if (loss < validation) { validation = loss; best = mean; }
	}
	const auto base = evaluate({}, 90000, 1024), learned = evaluate(decode(best), 90000, 1024);
	std::printf("1024 held-out episodes: velocity error (m/s) %.4f -> %.4f, slew %.4f -> %.4f, loss %.4f -> %.4f\n",
		base.error, learned.error, base.slew, learned.slew, base.loss(), learned.loss());
	if (!(learned.loss() < base.loss())) { return 1; }
	std::ofstream output(argv[1]);
	for (double x : best) { output << std::setprecision(17) << x << ",\n"; }
	return output.flush() ? 0 : 2;
}
