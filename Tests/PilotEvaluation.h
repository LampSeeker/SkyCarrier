#pragma once
#include "../Source/SkyCarrier/Tactics.h"
#include <random>

namespace flight
{
struct Scores
{
	double error = 0, slew = 0;
	double loss() const { return error + .15 * slew; }
};

static Scores evaluate(const PilotPolicy& policy, unsigned seed, int episodes)
{
	std::mt19937 random(seed);
	std::uniform_real_distribution<double> sample(-1, 1);
	Scores scores;
	constexpr int steps = 720;
	for (int i = 0; i < episodes; ++i)
	{
		Vec velocity{ 235 + 85 * sample(random), 0, 0 }, desired;
		Attitude a;
		const double intensity = .7 + .3 * sample(random);
		for (int t = 0; t < steps; ++t)
		{
			if (t % 240 == 0)
			{
				const double yaw = sample(random) * (i % 2 ? 2.8 : .35);
				const double elevation = sample(random) * .35;
				desired = Vec{ std::cos(yaw) * std::cos(elevation), std::sin(yaw) * std::cos(elevation), std::sin(elevation) } * (245 + 125 * sample(random));
			}
			const auto prev = a;
			flyDrone(velocity, a, desired, 1. / 60, true, intensity, policy);
			scores.error += length(velocity - desired);
			scores.slew += 60 * (std::abs(a.roll - prev.roll) + std::abs(a.pitch - prev.pitch));
		}
	}
	return { scores.error / (episodes * steps), scores.slew / (episodes * steps) };
}

}
