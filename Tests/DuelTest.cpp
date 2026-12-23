// Whole duels of carrier against carrier, see Duel.h.
#include "Duel.h"

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <thread>

using namespace flight;
using lab::Duel;

namespace
{
int failed = 0;
void check(const char* what, double value, double low, double high)
{
	const bool ok = value >= low && value <= high;
	failed += !ok;
	std::printf("%s  %-48s %10.2f  [%g, %g]\n", ok ? "ok  " : "FAIL", what, value, low, high);
}

struct Result { int won = 0, lost = 0, homeward = 0; double time = 0, hull = 0, enemy = 0, kills = 0; bool drop = true; int shots = 0; double nearest = 1e9, farthest = 0, height = 0, friends = 0, enemies = 0; };

Result fight(int games, int strikes, const std::function<void(Battle&)>& arm, bool cameras = false)
{
	std::vector<Result> each(games);
	std::atomic<int> next = 0;
	std::vector<std::thread> workers;
	for (unsigned w = 0; w < std::max(1u, std::thread::hardware_concurrency() / 2); ++w)
	{
		workers.emplace_back([&]
		{
			for (int i; (i = next++) < games;)
			{
				Duel d(7100000 + i, strikes, cameras);
				arm(d.b);
				d.play();
				each[i] = { d.hull[1] <= 0 && d.hull[0] > 0, d.hull[0] <= 0, d.landed[1], d.now, std::max(d.hull[0], 0.), std::max(d.hull[1], 0.), double(d.b.kills), d.homeDrop, d.shipShots, d.nearest, d.farthest, d.worstHeight, double(d.crashes[0]), double(d.crashes[1]) };
			}
		});
	}
	for (std::thread& w : workers) { w.join(); }
	Result s;
	for (const Result& r : each)
	{
		s.won += r.won; s.lost += r.lost; s.homeward += r.homeward; s.drop &= r.drop; s.shots += r.shots;
		s.time += r.time / games; s.hull += r.hull / games; s.enemy += r.enemy / games; s.kills += r.kills / games;
		s.friends += r.friends / games; s.enemies += r.enemies / games;
		s.nearest = std::min(s.nearest, r.nearest); s.farthest = std::max(s.farthest, r.farthest); s.height = std::max(s.height, r.height);
	}
	return s;
}
}

int main(int argc, char** argv)
{
	const int games = argc > 1 ? std::atoi(argv[1]) : 32;
	const auto rules = [](Battle&) {};
	const auto show = [&](const char* name, const Result& r)
	{
		std::printf("     %-34s won %3d%%  lost %3d%%  %4.0f s  hull %3.0f  enemy %3.0f  kills %3.0f  crashes: friends %5.1f, enemies %5.1f\n", name, 100 * r.won / games, 100 * r.lost / games, r.time, r.hull, r.enemy, r.kills, r.friends, r.enemies);
		return r;
	};
	std::printf("carrier duel, %d each\n", games);
	const Result passive = show("rules, nobody strikes", fight(games, 0, rules));
	const Result half = show("rules, every other wing strikes", fight(games, 1, rules));
	const Result all = show("rules, every wing strikes", fight(games, 2, rules));
	show("JointStack, every other", fight(games, 1, [](Battle& b) { b.useJointStack(); }));
	const Result best = show("Robust + rule pilot, every other", fight(games, 1, [](Battle& b) { b.useRobustStack(); b.pilot = {}; }));
	show("the same, cameras on", fight(games, 1, [](Battle& b) { b.useRobustStack(); b.pilot = {}; }, true));

	check("enemy drones start at their own ship", half.drop, 1, 1);
	check("enemy drones land there again", half.homeward, 1, 1e9);
	check("ships never fire", passive.shots + half.shots + all.shots + best.shots, 0, 0);
	check("ships keep apart, km", half.nearest / 1000, 7, 20);
	check("ships stay in reach, km", half.farthest / 1000, 7, 22); // left to themselves they swing between 16.5 and 21.7 in 15 minutes
	check("drones flying through a friend, a game", std::max({ passive.friends, half.friends, all.friends, best.friends }), 0, 1);
	check("drones ramming an enemy, a game", std::max({ passive.enemies, half.enemies, all.enemies, best.enemies }), 0, .3);
	check("ships hold their height, m", half.height, 0, 300);
	check("no win without a strike", passive.won, 0, 0);
	check("striking can win", half.won + all.won + best.won, 1, 1e9);
	check("duels end, %", 100. * (half.won + half.lost) / games, 80, 100);
	std::puts(failed ? "FAILED" : "ALL PASSED");
	return failed != 0;
}
