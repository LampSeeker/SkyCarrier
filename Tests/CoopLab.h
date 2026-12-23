// Four drones share out the threats around a base. Only the question of who takes which: no flight model and no weapons,
// distances and times are plain numbers. The rules here are what a learned policy has to beat.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <random>
#include <vector>

namespace coop
{
constexpr int Drones = 4, Threats = 16, Charges = 5; // tuned until a cut link costs the rules something, see CoopTest.cpp
constexpr int Hold = -1; // action: go back to the base. Any other is the number of a threat
constexpr double Tick = .25, DecideEvery = .5;
constexpr double DroneSpeed = 1.1, ThreatSpeed = 1, Touch = .6, Chance = .75;
constexpr double Rest = 1; // s after a try, before the next

struct Point { double x = 0, y = 0; };
inline Point operator+(Point a, Point b) { return { a.x + b.x, a.y + b.y }; }
inline Point operator-(Point a, Point b) { return { a.x - b.x, a.y - b.y }; }
inline Point operator*(Point a, double k) { return { a.x * k, a.y * k }; }
inline double length(Point p) { return std::hypot(p.x, p.y); }

struct Drone { Point at; int charges = Charges; int target = Hold; double rest = 0; };
struct Threat { Point at; double appears = 0; bool gone = false; };

/** What one drone knows when it decides. Everybody sees the threats, friends are known only by what they last sent. */
struct View
{
	int self = 0;
	double now = 0, heard = 0; // time of the last message
	std::array<Drone, Drones> drones;
	std::vector<Threat> threats; // `gone` also for those that have not appeared
};

struct Result { double leaks = 0, handled = 0, spent = 0, overlap = 0; };

/** Where the friends probably are: while nothing is heard, at the threat they last went for, or where they last were. */
inline std::array<Drone, Drones> believed(const View& v)
{
	std::array<Drone, Drones> drones = v.drones;
	for (int d = 0; d < Drones; ++d)
	{
		if (d != v.self && v.heard < v.now && drones[d].target != Hold && !v.threats[drones[d].target].gone) { drones[d].at = v.threats[drones[d].target].at; }
	}
	return drones;
}

/** Seconds until the drone can touch the threat, or -1 if the base is hit first. */
inline double reach(const Drone& d, const Threat& t)
{
	const double left = length(t.at) / ThreatSpeed;
	for (double s = 0; s < left; s += Tick)
	{
		if (length(t.at * (1 - s / left) - d.at) <= Touch + DroneSpeed * s && s >= d.rest) { return s; }
	}
	return -1;
}

/** Everyone for himself: the closest one it can still catch. */
inline int nearest(const View& v)
{
	const Drone& me = v.drones[v.self];
	int best = Hold;
	double soonest = 1e9;
	for (int i = 0; i < int(v.threats.size()); ++i)
	{
		const double s = v.threats[i].gone || !me.charges ? -1 : reach(me, v.threats[i]);
		if (s >= 0 && s < soonest)
		{
			best = i;
			soonest = s;
		}
	}
	return best;
}

/**
 * Works out the whole plan and does its own part. Drones that know the same reach the same plan without a leader.
 * Most urgent threat first, to whoever gets there first.
 */
inline int planned(const View& v)
{
	const std::array<Drone, Drones> drones = believed(v);
	std::array<int, Drones> plan;
	plan.fill(Hold);
	std::vector<int> order;
	for (int i = 0; i < int(v.threats.size()); ++i) { if (!v.threats[i].gone) { order.push_back(i); } }
	std::sort(order.begin(), order.end(), [&](int a, int b) { return length(v.threats[a].at) < length(v.threats[b].at); });
	for (const int i : order)
	{
		int best = -1;
		double soonest = 1e9;
		for (int d = 0; d < Drones; ++d)
		{
			if (plan[d] != Hold || !drones[d].charges) { continue; }
			const double s = reach(drones[d], v.threats[i]);
			if (s >= 0 && s < soonest)
			{
				best = d;
				soonest = s;
			}
		}
		if (best >= 0) { plan[best] = i; }
	}
	return plan[v.self];
}

/** The place around the base where a drone waits. */
inline Point station(int d) { return { std::cos(d * 1.5707963), std::sin(d * 1.5707963) }; }

/** `team` drones fly, the others stay out of it. `cut` stops all messages for a part of the episode.
 * `policy` picks for one drone from its View. `watch` sees everything before each round of decisions and at the end. */
template<class Policy, class Watch>
Result play(Policy&& policy, unsigned seed, bool cut, int team, Watch&& watch)
{
	std::mt19937 random(seed);
	const auto any = [&](double low, double high) { return low + (high - low) * (random() / 4294967296.); };
	std::vector<Threat> threats(Threats);
	const double turn = any(0, 6.283185307);
	for (int i = 0; i < Threats; ++i)
	{
		// Waves of four from three sides.
		const double a = turn + i % 3 * 2.0943951 + any(-.35, .35), range = any(13, 17);
		threats[i] = { { range * std::cos(a), range * std::sin(a) }, i / 4 * 5 + any(0, 3), false };
	}
	const double cutFrom = any(1, 6), cutTo = cutFrom + any(18, 24); // drawn always, so that both cases meet the same threats
	std::array<Drone, Drones> drones;
	for (int d = 0; d < Drones; ++d)
	{
		drones[d].at = station(d);
		if (d >= team) { drones[d].charges = 0; }
	}
	// One draw for every try there could be, so that luck does not depend on who else tried.
	std::array<std::array<bool, Threats>, Drones * Charges> luck;
	for (auto& row : luck) { for (bool& l : row) { l = any(0, 1) < Chance; } }

	std::array<std::array<Drone, Drones>, Drones> heard;
	heard.fill(drones);
	std::array<double, Drones> last{};
	Result r;
	int step = 0;
	for (int open = Threats; open; ++step)
	{
		const double now = step * Tick;
		const bool silent = cut && now >= cutFrom && now < cutTo;
		if (step % int(DecideEvery / Tick) == 0)
		{
			watch(now, drones, threats, r);
			std::array<int, Drones> chosen;
			for (int d = 0; d < Drones; ++d)
			{
				if (!silent)
				{
					heard[d] = drones;
					last[d] = now;
				}
				heard[d][d] = drones[d];
				View v{ d, now, last[d], heard[d], threats };
				for (Threat& t : v.threats) { t.gone |= t.appears > now; }
				chosen[d] = policy(v);
			}
			// All at once: nobody sees what the others have just chosen.
			for (int d = 0; d < Drones; ++d) { drones[d].target = drones[d].charges ? chosen[d] : Hold; }
		}
		for (int d = 0; d < Drones; ++d)
		{
			for (int e = 0; e < d; ++e) { r.overlap += drones[d].target != Hold && drones[d].target == drones[e].target ? Tick : 0; }
		}
		for (int d = 0; d < Drones; ++d)
		{
			Drone& me = drones[d];
			me.rest = std::max(0., me.rest - Tick);
			Point aim = station(d);
			if (me.target != Hold && !threats[me.target].gone)
			{
				// Where they meet, or straight at it if they do not.
				const Threat& t = threats[me.target];
				const double s = reach(me, t);
				aim = s < 0 ? t.at : t.at * (1 - s * ThreatSpeed / std::max(length(t.at), 1e-9));
			}
			const Point way = aim - me.at;
			me.at = me.at + way * std::min(1., DroneSpeed * Tick / std::max(length(way), 1e-9));
		}
		for (Threat& t : threats)
		{
			if (t.gone || t.appears > now) { continue; }
			const double left = length(t.at);
			t.at = t.at * std::max(0., 1 - ThreatSpeed * Tick / std::max(left, 1e-9));
		}
		std::array<bool, Threats> down{};
		for (int d = 0; d < Drones; ++d)
		{
			Drone& me = drones[d];
			if (me.target == Hold || !me.charges || me.rest > 0) { continue; }
			const Threat& t = threats[me.target];
			if (t.gone || t.appears > now || length(t.at - me.at) > Touch) { continue; }
			// Two at once both spend one.
			down[me.target] |= luck[d * Charges + --me.charges][me.target];
			me.rest = Rest;
			++r.spent;
		}
		for (int i = 0; i < Threats; ++i)
		{
			Threat& t = threats[i];
			if (t.gone || t.appears > now) { continue; }
			if (down[i]) { ++r.handled; }
			else if (length(t.at) < 1e-6) { ++r.leaks; }
			else { continue; }
			t.gone = true;
			--open;
		}
	}
	watch(step * Tick, drones, threats, r);
	return r;
}

template<class Policy> Result play(Policy&& policy, unsigned seed, bool cut, int team = Drones)
{
	return play(policy, seed, cut, team, [](double, const auto&, const auto&, const Result&) {});
}
}
