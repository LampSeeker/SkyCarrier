#pragma once
#include "EvolutionSearch.h"
#include "PilotEvaluation.h"

namespace scratch
{
using namespace flight;

inline Vector randomWeights(size_t n, float sd, unsigned seed)
{
	std::mt19937 rng(seed);
	std::normal_distribution<float> normal(0, sd);
	Vector v(n);
	for (float& w : v) { w = normal(rng); }
	return v;
}

inline NeuralPilot decodePilot(const Vector& v)
{
	NeuralPilot net;
	std::copy_n(v.begin(), net.weights.size(), net.weights.begin());
	return net;
}

// Velocity tracking without teacher actions, demonstrations, or a saved policy.
// Include long steady legs so a controller cannot score well by turning briefly and stalling.
inline double course(const NeuralPilot& net, unsigned seed, int runs, double difficulty)
{
	PilotPolicy pilot;
	pilot.network = &net;
	std::mt19937 rng(seed);
	std::uniform_real_distribution<double> uniform(-1, 1);
	double cost = 0;
	for (int i = 0; i < runs; ++i)
	{
		const double speed = 225 + 80 * uniform(rng);
		const double yaw = uniform(rng) * (i % 3 == 0 ? .08 : .25 + difficulty * 1.8);
		const double el = uniform(rng) * (.06 + .24 * difficulty);
		const double asked = i % 4 == 0 ? 300 : std::clamp(speed + uniform(rng) * (25 + 100 * difficulty), 140., 380.);
		const Vec target = Vec{ std::cos(yaw) * std::cos(el), std::sin(yaw) * std::cos(el), std::sin(el) } * asked;
		Vec v{ speed, 0, 0 };
		Attitude a;
		const double effort = .7 + .3 * uniform(rng);
		const int steps = 240 + int(480 * difficulty);
		for (int t = 0; t < steps; ++t)
		{
			const auto before = a;
			flyDrone(v, a, target, 1. / 60, true, effort, pilot);
			const double s = length(v);
			const double direction = length(v * (1 / std::max(1., s)) - target * (1 / asked));
			const double rate = std::abs(a.roll - before.roll) + std::abs(a.pitch - before.pitch);
			cost += (direction + .004 * std::abs(s - asked) + .65 * rate + .012 * (std::abs(a.roll) + std::abs(a.pitch)) + .01 * std::max(120 - s, 0.)) / (steps * runs);
		}
	}
	return cost;
}

inline Vector initialPilot() { return randomWeights(NeuralPilot::Weights{}.size(), .18f, 716); }

inline Vector trainFlight(int generations)
{
	Vector v = initialPilot(), best = v;
	const Vector scale(v.size(), 1.f);
	Search search(723);
	double lowest = course(decodePilot(v), 710000, 96, 1);
	std::printf("random flight validation %.6f\n", lowest);
	for (int t = 1; t <= generations; ++t)
	{
		const float progress = float(t) / generations;
		const double difficulty = std::min(1., 2. * progress);
		const double mean = search.step(v, scale, 32, .035f * (1 - .93f * progress), .024f * (1 - .94f * progress),
			[&](const Vector& x, unsigned seed) { return course(decodePilot(x), seed, 6, difficulty); });
		if (t % 25 == 0 || t == generations)
		{
			const double valid = course(decodePilot(v), 710000, 96, 1);
			if (valid < lowest) { best = v; lowest = valid; }
			std::printf("flight %4d train %.6f validation %.6f best %.6f\n", t, mean, valid, lowest);
			std::fflush(stdout);
		}
	}
	return best;
}
}

