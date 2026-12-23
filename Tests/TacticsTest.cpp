// Checks the air combat rules, one by one and in whole battles. Built and run by Tests/run.cmd.
#include "../Source/SkyCarrier/Tactics.h"

#include <algorithm>
#include <array>
#include <cstdio>
#include <random>
#include <set>

using namespace flight;

static int failures = 0;

static void check(const char* what, double value, double low, double high)
{
	const bool ok = value >= low && value <= high;
	failures += !ok;
	std::printf("%s %-46s %10.3f  [%g, %g]\n", ok ? "ok  " : "FAIL", what, value, low, high);
}

static Vec unit2(const Vec& v) { return v * (1 / length(v)); }

struct Fighter
{
	int id, side;
	Vec at, velocity;
	int health = 3;
	double cooldown = 0;
	Attitude attitude;
};

struct Outcome
{
	int alive[2];
	double closest = 1e9; // between friends
};

// Side 0 uses the rules. Side 1 does too, or else everybody chases the nearest enemy. Everyone sees everything.
static Outcome battle(int n, bool both, unsigned seed)
{
	std::mt19937 random(seed);
	std::uniform_real_distribution<> r(-1, 1);
	std::vector<Fighter> all;
	for (int i = 0; i < 2 * n; ++i)
	{
		const int side = i % 2;
		const double x = side ? 2000 : -2000;
		all.push_back({ i, side, { x + 150 * r(random), (i / 2 - n / 2) * 150 + 40 * r(random), 5200 + 200 * r(random) }, { side ? -240. : 240., 0, 0 } });
	}
	Tactics brains[] = { Tactics(false), Tactics(false) };
	std::map<int, Order> orders;
	Outcome out{};
	const double dt = 1.0 / 60;
	for (int frame = 0; frame < 60 * 60; ++frame)
	{
		if (frame % 12 == 0)
		{
			orders.clear();
			for (int side = 0; side < (both ? 2 : 1); ++side)
			{
				std::vector<Pilot> pilots;
				std::vector<Contact> contacts;
				for (const Fighter& f : all)
				{
					if (f.health <= 0) { continue; }
					if (f.side == side) { pilots.push_back({ f.id, f.at, f.velocity, f.health }); }
					else { contacts.push_back({ f.id, f.at, f.velocity }); }
				}
				orders.merge(brains[side].decide(frame * dt, { 0, 0, 5200 }, pilots, contacts));
			}
		}
		for (Fighter& f : all)
		{
			if (f.health <= 0) { continue; }
			f.cooldown -= dt;
			const auto order = orders.find(f.id);
			std::vector<Contact> foes;
			const Fighter* nearest = nullptr;
			for (const Fighter& g : all)
			{
				if (g.side == f.side || g.health <= 0) { continue; }
				foes.push_back({ g.id, g.at, g.velocity });
				if (!nearest || length(g.at - f.at) < length(nearest->at - f.at)) { nearest = &g; }
			}
			Vec desired = f.velocity;
			if (order != orders.end() && order->second.role != Role::Form) { desired = steer(order->second, f.at, frame % 12 * dt); }
			else if (nearest) { desired = steer({ Role::Engage, nearest->id, nearest->at, nearest->velocity }, f.at, 0); }
			const int hit = f.cooldown <= 0 ? inSights(f.at, f.velocity, foes) : -1;
			if (hit >= 0)
			{
				f.cooldown = .5;
				--all[hit].health;
			}
			flyDrone(f.velocity, f.attitude, desired, dt, true);
			f.at = f.at + f.velocity * dt;
		}
	}
	for (const Fighter& f : all) { out.alive[f.side] += f.health > 0; }
	return out;
}

int main()
{
	const Vec home{ 0, 0, 5200 };
	const auto line = [](int n, double x, double speed)
	{
		std::vector<Pilot> v;
		for (int i = 0; i < n; ++i) { v.push_back({ i, { x, i * 200., 5200 }, { speed, 0, 0 } }); }
		return v;
	};
	const auto count = [](const std::map<int, Order>& orders, Role role) { return double(std::count_if(orders.begin(), orders.end(), [&](const auto& o) { return o.second.role == role; })); };

	std::puts("rules");
	{
		Tactics brain(true);
		std::vector<Contact> far{ { 100, { 4000, 0, 5200 }, { -240, 0, 0 } }, { 101, { 4000, 800, 5200 }, { -240, 0, 0 } } };
		auto orders = brain.decide(0, home, line(12, 0, 240), far);
		check("few enemies: every pair closes in side by side", count(orders, Role::Spread), 12, 12);
		std::set<int> targets;
		for (const auto& [id, o] : orders) { targets.insert(o.target); }
		check("both targets taken", double(targets.count(100) + targets.count(101)), 2, 2);

		Tactics pair(true);
		orders = pair.decide(0, home, line(2, 2000, 240), { far[0] });
		check("nearer: split attack", count(orders, Role::Bracket), 2, 2);
		const Vec a = orders[0].point, b = orders[1].point;
		check("the two sides of the split, m apart", length(a - b), 500, 1500);
		orders = pair.decide(1, home, line(2, 3000, 240), { far[0] });
		check("close in: one presses", count(orders, Role::Engage), 1, 1);
		check("close in: one covers", count(orders, Role::Cover), 1, 1);

		// An enemy 500 m behind whichever is pressing.
		const int lead = orders[0].role == Role::Engage ? 0 : 1;
		const Contact chaser{ 102, { 2500, lead * 200., 5200 }, { 280, 0, 0 } };
		orders = pair.decide(1.2, home, line(2, 3000, 240), { far[0], chaser });
		check("chased one turns to defend", orders[lead].role == Role::Defend, 1, 1);
		check("its partner no longer covers but attacks", orders[1 - lead].role == Role::Engage || orders[1 - lead].target == 102, 1, 1);

		auto hurt = line(3, 0, 240);
		hurt[1].health = 1;
		orders = pair.decide(2, home, hurt, {});
		check("damaged one goes home", orders[1].role == Role::Retire, 1, 1);
		orders = pair.decide(3, home, hurt, { far[0] });
		check("the two left form a new pair", orders[0].target == orders[2].target && orders[0].role == Role::Spread, 1, 1);
		orders = pair.decide(4, home, line(2, 27000, 240), { { 100, { 23900, 0, 5200 }, {} } });
		check("too far out: both turn back", count(orders, Role::Regroup), 2, 2);
		{
			// The nearer one flies away, the other is about to fire at the ship.
			const std::vector<Contact> two{ { 100, { 6000, 3000, 5200 }, { 240, 0, 0 } }, { 101, { 9000, -3000, 5200 }, { -240, 80, 0 } } };
			check("who threatens the ship comes first", Tactics(true).decide(0, home, line(2, 0, 240), two)[0].target, 101, 101);
			check("nobody but the ship's own drones cares", Tactics(false).decide(0, home, line(2, 0, 240), two)[0].target, 100, 100);
		}
		check("out of reach: ignored", count(Tactics(true).decide(0, home, line(2, 0, 240), { { 100, { 27000, 0, 5200 }, {} } }), Role::Form), 2, 2);
	}

	std::puts("drone flight");
	{
		const auto fly = [](Vec v, double seconds, auto want)
		{
			Attitude a;
			for (double t = 0; t < seconds; t += 1. / 60) { flyDrone(v, a, want(v), 1. / 60, true); }
			return v;
		};
		const auto circle = [](const Vec& v) { return Vec{ -v.y, v.x, 0 } * (DroneSpeed / std::max(std::hypot(v.x, v.y), 1.)); };
		check("level top speed m/s", length(fly({ 200, 0, 0 }, 60, [](const Vec&) { return Vec{ DroneSpeed, 0, 0 }; })), 290, 301);
		check("no faster when asked for more m/s", length(fly({ 200, 0, 0 }, 60, [](const Vec&) { return Vec{ 400, 0, 0 }; })), 280, 301);
		check("speed after a 6 s hard turn m/s", length(fly({ 300, 0, 0 }, 6, circle)), 150, 260);
		check("speed in an endless hard turn m/s", length(fly({ 300, 0, 0 }, 60, circle)), 100, 220);
		check("dive beats level flight m/s", length(fly({ 250, 0, 0 }, 20, [](const Vec&) { return Vec{ 212, 0, -212 }; })), 301, 380);
		const double degrees = 180 / 3.14159265358979;
		{
			// Asked to turn left at full speed: rolls, then the nose comes round, then the path.
			struct Turn { double bank, nose, path, roll; };
			const auto turn = [&](double seconds)
			{
				Vec v{ 300, 0, 0 };
				Attitude a;
				for (double t = 0; t < seconds - 1e-9; t += 1. / 60) { flyDrone(v, a, { 0, 300, 0 }, 1. / 60, true); }
				return Turn{ std::atan2(a.wing.y, a.wing.z) * degrees, std::atan2(a.nose.y, a.nose.x) * degrees, std::atan2(v.y, v.x) * degrees, a.roll };
			};
			check("roll starts heavily, share of the full rate after 0.05 s", std::abs(turn(.05).roll) / 3.5, .1, .5);
			check("bank after 0.4 s of a turn", turn(.4).bank, 25, 70);
			check("course has hardly changed by then", turn(.4).path, 0, 3);
			check("nose leads the path after 1.5 s, deg", turn(1.5).nose - turn(1.5).path, 3, 15);
			check("course after 3 s", turn(3).path, 25, 60);
		}
		{
			Vec v{ 300, 0, 0 };
			Attitude a;
			for (int i = 0; i < 60 * 14; ++i) { flyDrone(v, a, { -300, 0, 0 }, 1. / 60, true); }
			check("turns round for something straight behind, m/s", v.x, -301, -200);
		}
		{
			// The tightest and quickest turn is near the corner speed.
			const auto rate = [&](double speed)
			{
				Vec v{ speed, 0, 0 };
				Attitude a;
				double best = 0;
				for (int i = 0; i < 240; ++i)
				{
					const Vec before = unit2(v);
					flyDrone(v, a, circle(v), 1. / 60, true);
					v = v * (speed / length(v)); // held, to look at one speed
					best = std::max(best, std::acos(std::min(1., dot(before, unit2(v)))) * 60 * degrees);
				}
				return best;
			};
			const double slow = rate(110), corner = rate(180), fast = rate(300), dive = rate(400);
			std::printf("     turn rate deg/s at 110, 180, 300, 400 m/s: %.1f %.1f %.1f %.1f\n", slow, corner, fast, dive);
			check("corner speed beats slow flight", corner / slow, 1.2, 4);
			check("and fast flight", corner / fast, 1.2, 4);
			check("and a dive even more", corner / dive, 1.6, 6);
		}
		for (const double dt : { 1. / 120, 1. / 60, 1. / 30, 1. / 20 })
		{
			// A new course 40 degrees off, at several speeds: it must arrive and then sit still.
			double over = 0, wobble = 0, rocking = 0, away = 0;
			for (const double speed : { 150., 220., 299., 350. }) for (const double hard : { .4, 1. })
			{
				const Vec want{ speed * std::cos(.7), speed * std::sin(.7), 0 };
				Vec v{ speed, 0, 0 };
				Attitude a;
				double low = 1e9, high = -1e9;
				for (double t = 0; t < 40; t += dt)
				{
					flyDrone(v, a, want, dt, true, hard);
					const double course = std::atan2(v.y, v.x) * degrees;
					over = std::max(over, course - .7 * degrees);
					if (t > 25)
					{
						low = std::min(low, course);
						high = std::max(high, course);
						rocking = std::max(rocking, std::abs(a.roll) * degrees);
						away = std::max(away, std::abs(course - .7 * degrees));
					}
				}
				wobble = std::max(wobble, high - low);
			}
			std::printf("     %.0f steps a second\n", 1 / dt);
			check("overshoot deg", over, -1, 5);
			check("wobble once there deg", wobble, 0, .5);
			check("still rolling deg/s", rocking, 0, 2);
			check("off course deg", away, 0, 1.5);
		}
		{
			Vec v{ 280, 0, 0 };
			Attitude a;
			for (int i = 0; i < 300; ++i) { flyDrone(v, a, { 150, 0, 260 }, 1. / 60, true); }
			check("a steep climb costs speed m/s", length(v), 150, 250);
			v = { 50, 0, 0 };
			a = {};
			double sink = 0;
			for (int i = 0; i < 120; ++i) { flyDrone(v, a, { 300, 0, 0 }, 1. / 60, true); sink = std::min(sink, v.z); }
			check("stalled it sinks m/s", sink, -40, -3);
		}
		check("in formation it turns gently, g", [&]
		{
			Vec v{ 300, 0, 0 };
			Attitude a;
			double most = 0;
			for (int i = 0; i < 180; ++i) { most = std::max(most, length(flyDrone(v, a, { 0, 300, 0 }, 1. / 60, true, effort(Role::Form))) / 9.81); }
			return most;
		}(), 2, 3);
		check("too slow to fly: drops, then recovers m/s", length(fly({ 40, 0, 0 }, 20, [](const Vec&) { return Vec{ 300, 0, 0 }; })), 200, 301);
	}

	std::puts("battles, 60 s each");
	for (const int n : { 4, 8, 12 })
	{
		double rules = 0, naive = 0;
		for (unsigned seed = 1; seed <= 60; ++seed)
		{
			const Outcome o = battle(n, false, seed);
			rules += o.alive[0];
			naive += o.alive[1];
		}
		std::printf("     %2d against %d: %.1f with rules survive, %.1f chasing the nearest\n", n, n, rules / 60, naive / 60);
		check("losses without rules over losses with", (n * 60 - naive) / (n * 60 - rules), 1.15, 100);
	}
	std::printf("%s\n", failures ? "FAILED" : "ALL PASSED");
	return failures != 0;
}
