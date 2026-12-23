#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

struct Adam
{
	std::vector<float> m, v;
	int t = 0;
	template<class Weights>
	void step(Weights& w, const Weights& g, float rate)
	{
		m.resize(w.size());
		v.resize(w.size());
		++t;
		double norm = 0;
		for (const float x : g) { norm += double(x) * x; }
		const float shrink = float(std::min(1., .5 / std::sqrt(norm + 1e-12)));
		const float a = 1 - std::pow(.9f, float(t)), b = 1 - std::pow(.999f, float(t));
		for (size_t i = 0; i < w.size(); ++i)
		{
			const float x = g[i] * shrink;
			m[i] = .9f * m[i] + .1f * x;
			v[i] = .999f * v[i] + .001f * x * x;
			w[i] -= rate * (m[i] / a) / (std::sqrt(v[i] / b) + 1e-6f);
		}
	}
};

