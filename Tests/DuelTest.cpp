// Carrier against carrier without Unreal: both ships fly the real flight model, the enemy has the game's own captain.
#include "../Source/SkyCarrier/Captain.h"

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <thread>

using namespace flight;

namespace
{
int failed = 0;
void check(const char* what, double value, double low, double high)
{
	const bool ok = value >= low && value <= high;
	failed += !ok;
	std::printf("%s  %-48s %10.2f  [%g, %g]\n", ok ? "ok  " : "FAIL", what, value, low, high);
}

struct Duel
{
	Battle b;
	FlightModel sails[2] = { { { 0, 0, 2500 }, 0, 150 }, { { Captain::Start, 0, 2700 }, 1.5708, 150 } };
	Captain captains[2];
	double hull[2] = { 100, 100 }, now = 0;
	int stock[2] = { 80, 80 }, sent[2] = {}, pending[2] = {}, landed[2] = {}, strikes;
	double release[2] = {}, nearest = 1e9, farthest = 0, worstHeight = 0;
	int shipShots = 0;
	bool homeDrop = true; // every enemy drone starts at its own ship

	Duel(unsigned seed, int strikes, bool cameras) : b(seed), strikes(strikes)
	{
		b.cameras = cameras;
		b.startDuel(ship(1));
		b.ship = ship(0);
	}
	Ship ship(int side) const { return { sails[side].position, sails[side].velocity, sails[side].attitude }; }
	bool over() const { return hull[0] <= 0 || hull[1] <= 0 || now > 900; }

	void step(double seconds)
	{
		now += seconds;
		for (int side = 0; side < 2; ++side)
		{
			Command c;
			c.bank = Captain::steer(ship(side), ship(1 - side)) * .489; // 28 degrees, as in ACarrier::Fly
			c.throttle = Captain::Throttle;
			sails[side].advance(seconds, c);
			worstHeight = std::max(worstHeight, std::abs(sails[side].position.z - (side ? 2700 : 2500)));
		}
		b.ship = ship(0);
		b.rival = ship(1);
		if (const double range = length(b.ship.at - b.rival.at); now > 120) { nearest = std::min(nearest, range); farthest = std::max(farthest, range); }
		for (int side = 0; side < 2; ++side)
		{
			pending[side] += captains[side].launch(seconds, b.count(side) + pending[side], stock[side] - pending[side]);
			release[side] -= seconds;
			if (!pending[side] || release[side] > 0) { continue; }
			release[side] = .18;
			--pending[side]; --stock[side];
			const int slot = sent[side]++;
			const Vec bay{ 0, slot % 2 ? 150. : -150., 0 };
			const int id = b.launch(slot, b.base(side).place(bay), bay, side, side && Captain::striker(slot));
			homeDrop &= length(b.body(id)->at - b.base(side).at) < 200;
			if (!side && slot % 8 == 0 && slot / 8 % 2 < strikes) { b.order(b.drone(id)->wing(), Mission::Strike); }
		}
		b.advance(seconds);
		for (const Event& e : b.events)
		{
			shipShots += e.kind == Event::Defended;
			if (e.kind == Event::ShipHit) { hull[e.hostile] -= e.damage / Captain::Armour; }
			if (e.kind == Event::Landed) { ++stock[e.hostile]; ++landed[e.hostile]; }
		}
	}
	void play() { while (!over()) { step(1. / 30); } }
};

struct Result { int won = 0, lost = 0, homeward = 0; double time = 0, hull = 0, enemy = 0, kills = 0; bool drop = true; int shots = 0; double nearest = 1e9, farthest = 0, height = 0; };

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
				each[i] = { d.hull[1] <= 0 && d.hull[0] > 0, d.hull[0] <= 0, d.landed[1], d.now, std::max(d.hull[0], 0.), std::max(d.hull[1], 0.), double(d.b.kills), d.homeDrop, d.shipShots, d.nearest, d.farthest, d.worstHeight };
			}
		});
	}
	for (std::thread& w : workers) { w.join(); }
	Result s;
	for (const Result& r : each)
	{
		s.won += r.won; s.lost += r.lost; s.homeward += r.homeward; s.drop &= r.drop; s.shots += r.shots;
		s.time += r.time / games; s.hull += r.hull / games; s.enemy += r.enemy / games; s.kills += r.kills / games;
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
		std::printf("     %-34s won %3d%%  lost %3d%%  %4.0f s  hull %3.0f  enemy %3.0f  kills %3.0f\n", name, 100 * r.won / games, 100 * r.lost / games, r.time, r.hull, r.enemy, r.kills);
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
	check("ships stay in reach, km", half.farthest / 1000, 7, 20);
	check("ships hold their height, m", half.height, 0, 300);
	check("no win without a strike", passive.won, 0, 0);
	check("striking can win", half.won + all.won + best.won, 1, 1e9);
	check("duels end, %", 100. * (half.won + half.lost) / games, 80, 100);
	std::puts(failed ? "FAILED" : "ALL PASSED");
	return failed != 0;
}
