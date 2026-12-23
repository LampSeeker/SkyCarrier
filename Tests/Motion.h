// How the own drones move, not whether they win: the same raids for every stack. Tests/train_team.cmd -motion [seeds] [CSV]
#pragma once
#include "EvolutionSearch.h"
#include "Lab.h"

#include <cstdio>
#include <fstream>
#include <string>

namespace motion
{
using namespace flight;

constexpr double Step = 1. / 30;
constexpr double Settled = 10;   // s after launch, the drop from the bay looks the same for all
constexpr double Rolling = .3;   // rad/s, slower than this is not seen as rolling
constexpr double Close = 40;     // m, the same as Team counts as a near miss
constexpr int Enough = 4;        // drones on one target, as in Team

/** One drone's flying, added up. Turned into rates at the end. */
struct Flying
{
	double time = 0, turning = 0, reversals = 0, load = 0;

	void add(const Flying& f) { time += f.time; turning += f.turning; reversals += f.reversals; load += f.load; }
};

/** Watches one drone from outside, from step to step. */
struct Eye
{
	Body last;
	double load = 0;
	int seen = 0, side = 0; // the way it last rolled

	void look(const Body& b, Flying& out)
	{
		const Vec push = (b.velocity - last.velocity) * (1 / Step) + Vec{ 0, 0, FlightModel::Gravity };
		const double g = dot(push, b.attitude.wing) / FlightModel::Gravity;
		const int way = b.attitude.roll > Rolling ? 1 : b.attitude.roll < -Rolling ? -1 : 0;
		if (seen >= 2) // the first change of load needs three looks
		{
			out.time += Step;
			out.turning += std::abs(b.attitude.roll - last.attitude.roll) + std::abs(b.attitude.pitch - last.attitude.pitch);
			out.reversals += way && side && way != side;
			out.load += std::abs(g - load);
		}
		side = way ? way : side;
		load = g;
		last = b;
		++seen;
	}
};

constexpr int Kinds = 7;
constexpr const char* Names[Kinds] = { "form_jerk", "form_reversals", "form_g", "fight_jerk", "fight_reversals", "fight_g", "crowding" };
struct Trial
{
	double won = 0, hull = 0, left = 0, close = 0;
	Flying form, fight;
	double crowd = 0, attackers = 0;

	void add(const Trial& t)
	{
		won += t.won; hull += t.hull; left += t.left; close += t.close; crowd += t.crowd; attackers += t.attackers;
		form.add(t.form);
		fight.add(t.fight);
	}
	/** Change of roll and pitch rate in rad/s2, roll reversals a minute, change of load in g/s, % of attackers too many on a target. */
	std::array<double, Kinds> rates() const
	{
		const double a = std::max(form.time, Step), b = std::max(fight.time, Step);
		return { form.turning / a, form.reversals * 60 / a, form.load / a, fight.turning / b, fight.reversals * 60 / b, fight.load / b, 100 * crowd / std::max(attackers, 1.) };
	}
};

struct Arm
{
	const char* name;
	void (*equip)(Battle&);
};

inline Trial fly(const Arm& arm, int own, Plan plan, unsigned seed, bool cameras)
{
	lab::Raid r(own, 30, plan, seed);
	Battle& b = r.battle;
	b.cameras = cameras;
	arm.equip(b);
	Trial t;
	std::map<int, Eye> eyes;
	while (!r.over())
	{
		r.step(Step);
		std::map<int, int> on;
		std::vector<Vec> places;
		for (const int id : r.ids)
		{
			const Drone* d = b.drone(id);
			if (!d || d->age < Settled) { continue; }
			const Role role = d->order.role;
			eyes[id].look(*b.body(id), role == Role::Form ? t.form : t.fight);
			if (role == Role::Engage || role == Role::Bracket) { ++on[d->order.target]; }
			for (const Vec& p : places) { t.close += length(p - b.body(id)->at) < Close ? Step : 0; }
			places.push_back(b.body(id)->at);
		}
		for (const auto& [target, n] : on)
		{
			t.attackers += n;
			t.crowd += std::max(n - Enough, 0);
		}
	}
	t.won = r.won();
	t.hull = std::max(r.hull, 0.);
	t.left = r.left();
	return t;
}

/** Flights whose numbers are known. */
inline bool check()
{
	const auto watch = [](auto roll, double pull)
	{
		Eye eye;
		Flying f;
		Body b;
		b.velocity = { 300, 0, 0 };
		for (int i = 0; i < 302; ++i) // ten seconds that count
		{
			b.attitude.roll = roll(i);
			b.velocity.z += pull * (i % 2 ? 1 : -1) * Step;
			eye.look(b, f);
		}
		return f;
	};
	const Flying straight = watch([](int) { return 0.; }, 0), once = watch([](int i) { return i < 150 ? 1. : -1.; }, 0);
	const Flying small = watch([](int i) { return i % 2 ? .1 : -.1; }, 0), rough = watch([](int) { return 0.; }, FlightModel::Gravity);
	const auto is = [](double a, double b) { return std::abs(a - b) < 1e-6; };
	return is(straight.time, 10) && is(straight.turning + straight.reversals + straight.load, 0) && is(once.reversals, 1) && is(once.turning, 2)
		&& is(small.reversals, 0) && is(rough.load, 600); // 2 g every step
}

inline int compare(int seeds, const char* path)
{
	if (!check()) { std::puts("the measures are wrong"); return 1; }
	std::ofstream csv;
	if (path)
	{
		csv.open(path);
		if (!csv) { std::printf("cannot write %s\n", path); return 1; }
		csv << "cameras,arm,seed,own,plan,won,hull,left,close_s";
		for (const char* n : Names) { csv << ',' << n; }
		csv << '\n';
	}
	// The last two take the stack apart: whose fault is it, the pilot's or the tactics'?
	static constexpr Arm arms[] = {
		{ "Rules", [](Battle&) {} },
		{ "JointStack", [](Battle& b) { b.useJointStack(); } },
		{ "RobustStack", [](Battle& b) { b.useRobustStack(); } },
		{ "Robust,rule pilot", [](Battle& b) { b.useRobustStack(); b.pilot = {}; } },
		{ "Rules,robust pilot", [](Battle& b) { Battle other(0); other.useRobustStack(); b.pilot = other.pilot; } },
	};
	constexpr int sizes[] = { 40, 44, 48, 56 };
	const int count = seeds * 16;
	for (const bool cameras : { false, true })
	{
		std::printf("%d raids each, cameras %s\n%-19s   won  hull  left close", count, cameras ? "on, as in the game" : "off, as in training", "");
		for (const char* n : Names) { std::printf(" %15s", n); }
		std::puts("");
		std::vector<Trial> rules;
		for (const Arm& arm : arms)
		{
			std::vector<Trial> trials(count);
			scratch::parallel(count, [&](int i) { trials[i] = fly(arm, sizes[i / 4 % 4], Plan(i % 4), 4300000 + i / 16, cameras); });
			if (rules.empty()) { rules = trials; }
			const auto total = [](const std::vector<Trial>& all, const std::vector<int>& which)
			{
				Trial sum;
				for (const int i : which) { sum.add(all[i]); }
				return sum;
			};
			std::vector<int> all(count);
			for (int i = 0; i < count; ++i)
			{
				all[i] = i;
				if (!csv.is_open()) { continue; }
				const Trial& t = trials[i];
				csv << cameras << ",\"" << arm.name << "\"," << 4300000 + i / 16 << ',' << sizes[i / 4 % 4] << ',' << i % 4 << ',' << t.won << ',' << t.hull << ',' << t.left << ',' << t.close;
				for (const double v : t.rates()) { csv << ',' << v; }
				csv << '\n';
			}
			const Trial sum = total(trials, all);
			const auto mean = sum.rates(), base = total(rules, all).rates();
			std::printf("%-19s %4.0f%% %5.1f %5.1f %5.1f", arm.name, 100 * sum.won / count, sum.hull / count, sum.left / count, sum.close / count);
			for (const double v : mean) { std::printf(" %15.2f", v); }
			std::puts("");
			if (&arm == arms) { continue; }
			// Against the rules on the same raids: the ratio, and where 95 % of resampled ones lie.
			std::array<std::vector<double>, Kinds> ratios;
			std::mt19937 random(5);
			for (int k = 0; k < 1000; ++k)
			{
				std::vector<int> some(count);
				for (int& i : some) { i = int(random() % count); }
				const auto a = total(trials, some).rates(), b = total(rules, some).rates();
				for (int j = 0; j < Kinds; ++j) { ratios[j].push_back(a[j] / std::max(b[j], 1e-9)); }
			}
			std::printf("%-19s %23s", "  times the rules", "");
			for (int j = 0; j < Kinds; ++j)
			{
				std::sort(ratios[j].begin(), ratios[j].end());
				std::printf(" %4.2f(%4.2f-%4.2f)", mean[j] / std::max(base[j], 1e-9), ratios[j][25], ratios[j][974]);
			}
			std::puts("");
			std::fflush(stdout);
		}
	}
	return 0;
}
}
