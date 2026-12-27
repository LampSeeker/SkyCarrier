#pragma once
#include "Adam.h"
#include <random>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <thread>

namespace scratch
{
using Vector = std::vector<float>;

template<class Work>
void parallel(int count, Work work, int workerLimit = std::max(1, int(std::thread::hardware_concurrency()) - 2))
{
	if (count <= 0) { return; }
	const int workers = std::clamp(workerLimit, 1, count);
	if (workers == 1)
	{
		for (int i = 0; i < count; ++i) { work(i); }
		return;
	}

	std::atomic<int> next{0};
	std::vector<std::exception_ptr> failures(workers);
	const auto run = [&](int worker)
	{
		try
		{
			for (int i; (i = next++) < count;) { work(i); }
		}
		catch (...)
		{
			failures[worker] = std::current_exception();
			next.store(count);
		}
	};
	{
		std::vector<std::jthread> threads;
		threads.reserve(workers - 1);
		for (int w = 1; w < workers; ++w) { threads.emplace_back(run, w); }
		run(0);
	}
	for (const auto& failure : failures) { if (failure) { std::rethrow_exception(failure); } }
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
