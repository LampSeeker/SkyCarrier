#pragma once
#include "../Source/SkyCarrier/Team.h"

#include <array>
#include <vector>

using flight::Net;

/** Adds the gradient for an error at the outputs. */
inline void back(const Net& net, const float* x, const Net::Pass& p, const float* error, std::vector<float>& grad)
{
	constexpr int H = Net::Hidden;
	const int second = (net.in + 1) * H, third = second + (H + 1) * H;
	std::array<float, H> eb{}, ea{};
	for (int j = 0; j < net.out; ++j)
	{
		const int o = third + j * (H + 1);
		for (int i = 0; i < H; ++i) { grad[o + i] += error[j] * p.b[i]; eb[i] += error[j] * net.weights[o + i]; }
		grad[o + H] += error[j];
	}
	for (int j = 0; j < H; ++j)
	{
		const int o = second + j * (H + 1);
		const float e = eb[j] * (1 - p.b[j] * p.b[j]);
		for (int i = 0; i < H; ++i) { grad[o + i] += e * p.a[i]; ea[i] += e * net.weights[o + i]; }
		grad[o + H] += e;
	}
	for (int j = 0; j < H; ++j)
	{
		const int o = j * (net.in + 1);
		const float e = ea[j] * (1 - p.a[j] * p.a[j]);
		for (int i = 0; i < net.in; ++i) { grad[o + i] += e * x[i]; }
		grad[o + net.in] += e;
	}
}
