#pragma once
#include "Adam.h"
#include <random>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <thread>

namespace scratch
{
using Vector = std::vector<float>;

template<class Work>
void parallel(int count, Work work)
{
	std::atomic<int> next{0};
	std::vector<std::thread> threads;
	const int workers = std::clamp(int(std::thread::hardware_concurrency()) - 2, 1, count);
	for (int w = 0; w < workers; ++w)
	{
		threads.emplace_back([&] { for (int i; (i = next++) < count;) { work(i); } });
	}
	for (auto& thread : threads) { thread.join(); }
}

// One antithetic evolution-strategy gradient for a single scalar objective.
// Optimise in scaled coordinates. Both signs share a seed, including initial conditions.
struct Search
{
	std::mt19937 rng;
	Adam adam;
	explicit Search(unsigned seed) : rng(seed) {}

	template<class Loss>
	double step(Vector& weights, const Vector& scale, int pairs, float sigma, float rate, Loss loss)
	{
		std::normal_distribution<float> normal;
		std::vector<Vector> directions(pairs, Vector(weights.size()));
		std::vector<unsigned> seeds(pairs);
		for (int k = 0; k < pairs; ++k)
		{
			seeds[k] = rng() % 700000;
			for (float& z : directions[k]) { z = normal(rng); }
		}
		std::vector<double> cost(2 * pairs);
		parallel(2 * pairs, [&](int i)
		{
			Vector candidate = weights;
			const float shift = i % 2 ? -sigma : sigma;
			for (size_t j = 0; j < weights.size(); ++j) { candidate[j] += shift * directions[i/2][j] * scale[j]; }
			cost[i] = loss(candidate, seeds[i/2]);
		});
		Vector grad(weights.size());
		double avg = 0;
		for (int k = 0; k < pairs; ++k)
		{
			avg += (cost[2*k] + cost[2*k+1]) / (2 * pairs);
			const float delta = float((cost[2*k] - cost[2*k+1]) / (2 * sigma * pairs));
			for (size_t j = 0; j < grad.size(); ++j) { grad[j] += directions[k][j] * delta; }
		}
		if (!std::isfinite(avg)) { std::fputs("non-finite rollout loss\n", stderr); std::exit(1); }
		Vector update(weights.size());
		adam.step(update, grad, rate);
		for (size_t j = 0; j < weights.size(); ++j) { weights[j] += scale[j] * update[j]; }
		return avg;
	}
};
}
