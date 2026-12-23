#include "Radar.h"

#include <algorithm>

namespace flight
{
void Radar::scan(double now, const Vec& self, const std::vector<Contact>& air, std::mt19937& random, double inbound)
{
	std::normal_distribution<> noise;
	std::uniform_real_distribution<> chance(0, 1);
	for (auto& [id, t] : tracks) { t.at = t.at + t.velocity * (now - last); }
	last = now;
	std::set<int> flying;
	for (const Contact& c : air)
	{
		flying.insert(c.id);
		const Vec to = c.at - self;
		const double range = std::max(length(to), 1.);
		// Echoes fade with the fourth power of the range.
		if (range > Range || chance(random) > .98 * std::min(1., std::pow(SureRange / range, 4))) { continue; }
		// Errors of 0.05 degrees and 10 m, as War Thunder gives its AN/APG-81.
		const double across = range * .00087;
		const Vec echo = c.at + Vec{ noise(random), noise(random), noise(random) } * across + to * (10 * noise(random) / range);
		const auto known = tracks.find(c.id);
		if (known == tracks.end())
		{
			tracks[c.id] = { echo, to * (-inbound / range), now, 1 }; // inbound until it shows otherwise
			continue;
		}
		Track& t = known->second;
		const Vec error = echo - t.at;
		const double gap = std::max(now - t.seen, .05), trust = std::max(.25, 1. / (t.echoes + 1));
		t.at = t.at + error * std::max(trust, .4);
		t.velocity = t.velocity + error * (trust * .4 / gap);
		t.seen = now;
		++t.echoes;
	}
	std::erase_if(tracks, [&](const auto& t) { return !flying.count(t.first) || now - t.second.seen > Memory; });
}
}
