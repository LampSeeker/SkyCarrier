#pragma once

#include <array>
#include <cmath>

namespace flight
{
// Small enough to run on every powered physics substep of every friendly drone.
template<int Outputs>
struct ControlNet
{
	static constexpr int Inputs = 12, Hidden = 12;
	static constexpr int Head = Hidden * (Inputs + 1);
	using View = std::array<float, Inputs>;
	using Layer = std::array<float, Hidden>;
	using Output = std::array<float, Outputs>;
	using Weights = std::array<float, Head + Outputs * (Hidden + 1)>;
	Weights weights{};

	Output run(const View& x, Layer& hidden) const
	{
		const float* w = weights.data();
		for (float& h : hidden)
		{
			float z = w[Inputs];
			for (int i = 0; i < Inputs; ++i) { z += w[i] * x[i]; }
			h = std::tanh(z);
			w += Inputs + 1;
		}
		Output result;
		for (float& y : result)
		{
			y = w[Hidden];
			for (int j = 0; j < Hidden; ++j) { y += w[j] * hidden[j]; }
			w += Hidden + 1;
		}
		return result;
	}
};

using NeuralPilot = ControlNet<3>;

// A negative slot traces all friendly drones, a nonnegative slot selects one. Inference has neither noise nor rollout storage.
struct ControlTrace
{
	int slot = -1;
	virtual NeuralPilot::Output sample(const NeuralPilot::View& view, const NeuralPilot::Output& mean) = 0;
	virtual void reward(double velocityError, double rateChange) = 0;
protected:
	~ControlTrace() = default;
};
}
