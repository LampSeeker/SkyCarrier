#pragma once
#include "Adam.h"
#include "../Source/SkyCarrier/Tactics.h"
#include <numeric>
#include <random>

namespace control
{
using Actor = flight::NeuralPilot;
using Critic = flight::ControlNet<1>;
using Action = Actor::Output;
using View = Actor::View;

// Initialise the local slopes near trim from the old controller. All connections
// (including zero entries) and biases are trainable, with no residual controller.
inline Actor warmStart(const flight::PilotPolicy& p)
{
	Actor actor;
	auto& w = actor.weights;
	for (int i = 0; i < Actor::Inputs; ++i) { w[i * (Actor::Inputs + 1) + i] = .5f; }
	const auto connect = [&](int out, int in, double slope)
	{
		w[Actor::Head + out * (Actor::Hidden + 1) + in] = float(2 * slope);
	};
	connect(0, 0, p.rollGain / 3.5);
	connect(0, 1, -p.rollDamping);
	connect(1, 2, p.pitchGain * .38 / 1.2);
	connect(1, 3, (1 + p.pitchDamping) / 1.2);
	connect(1, 4, -p.pitchDamping);
	connect(2, 5, p.speedGain * 10 / 24);
	connect(2, 6, 1);
	connect(2, 7, 3);
	connect(2, 8, .5);
	return actor;
}

struct Step
{
	View x;
	Action raw;
	float logp, reward = 0, advantage = 0, target = 0;
};

// Score the unbounded Gaussian sample, before the simulator applies its limits.
constexpr Action Sigma{ .07f, .04f, .08f };
inline float logDensity(const Action& raw, const Action& mean)
{
	float sum = 0;
	for (int j = 0; j < 3; ++j)
	{
		const float z = (raw[j] - mean[j]) / Sigma[j];
		sum -= .5f * z * z;
	}
	return sum; // constant cancels in the likelihood ratio
}

struct Trace final : flight::ControlTrace
{
	std::mt19937 random;
	std::normal_distribution<float> noise;
	std::vector<Step> path;
	explicit Trace(unsigned seed) : random(seed) {}

	Action sample(const View& x, const Action& mean) override
	{
		Action raw = mean;
		for (int j = 0; j < 3; ++j) { raw[j] += Sigma[j] * noise(random); }
		path.push_back({ x, raw, logDensity(raw, mean) });
		return raw;
	}
	void reward(double error, double change) override
	{
		path.back().reward = -float(error / 30000 + .015 * change);
	}
	void finish(const Critic& critic, bool won)
	{
		if (path.empty()) { return; }
		path.back().reward += won ? .25f : -.25f;
		float next = 0, gae = 0;
		for (size_t i = path.size(); i-- > 0;)
		{
			auto& s = path[i];
			Critic::Layer h;
			const float v = critic.run(s.x, h)[0];
			constexpr float gamma = .998f, lambda = .985f;
			gae = s.reward + gamma * next - v + gamma * lambda * gae;
			s.advantage = gae;
			s.target = v + gae;
			next = v;
		}
	}
};

template<int N>
void backward(const flight::ControlNet<N>& net, const View& x, const Actor::Layer& h,
	const typename flight::ControlNet<N>::Output& dy, typename flight::ControlNet<N>::Weights& gradient)
{
	Actor::Layer dh{};
	for (int k = 0; k < N; ++k)
	{
		const int row = Actor::Head + k * (Actor::Hidden + 1);
		for (int j = 0; j < Actor::Hidden; ++j)
		{
			gradient[row + j] += dy[k] * h[j];
			dh[j] += dy[k] * net.weights[row + j];
		}
		gradient[row + Actor::Hidden] += dy[k];
	}
	for (int j = 0; j < Actor::Hidden; ++j)
	{
		const float d = dh[j] * (1 - h[j] * h[j]);
		const int row = j * (Actor::Inputs + 1);
		for (int i = 0; i < Actor::Inputs; ++i) { gradient[row + i] += d * x[i]; }
		gradient[row + Actor::Inputs] += d;
	}
}

inline Action lossGradient(const Step& s, const Action& mean, float advantage)
{
	const float ratio = std::exp(logDensity(s.raw, mean) - s.logp);
	Action dy{};
	if ((advantage > 0 && ratio > 1.2f) || (advantage < 0 && ratio < .8f)) { return dy; }
	for (int j = 0; j < 3; ++j)
	{
		dy[j] = -advantage * ratio * (s.raw[j] - mean[j]) / (Sigma[j] * Sigma[j]);
	}
	return dy;
}

struct Trainer
{
	Critic critic;
	Adam actorOpt, criticOpt;
	explicit Trainer(std::mt19937& rng)
	{
		std::normal_distribution<float> init(0, .08f);
		for (float& x : critic.weights) { x = init(rng); }
	}
	void update(Actor& actor, std::vector<Step>& batch, std::mt19937& rng)
	{
		double mean = 0, var = 0;
		for (const auto& s : batch) { mean += s.advantage / batch.size(); }
		for (const auto& s : batch) { var += (s.advantage - mean) * (s.advantage - mean) / batch.size(); }
		const float scale = float(1 / std::sqrt(var + 1e-8));
		constexpr size_t block = 2048;
		for (int epoch = 0; epoch < 3; ++epoch)
		{
			std::shuffle(batch.begin(), batch.end(), rng);
			for (size_t first = 0; first < batch.size(); first += block)
			{
				const size_t n = std::min(block, batch.size() - first);
				Actor::Weights ga{};
				Critic::Weights gc{};
				for (size_t i = first; i < first + n; ++i)
				{
					const auto& s = batch[i];
					Actor::Layer h;
					const Action mu = actor.run(s.x, h);
					backward(actor, s.x, h, lossGradient(s, mu, float(s.advantage - mean) * scale / n), ga);
					const float v = critic.run(s.x, h)[0];
					backward(critic, s.x, h, { (v - s.target) / n }, gc);
				}
				actorOpt.step(actor.weights, ga, 3e-5f);
				criticOpt.step(critic.weights, gc, 1e-3f);
			}
		}
	}
};
}
