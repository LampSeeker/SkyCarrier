// Standalone carrier simulation shared by the wave and duel game modes.
#pragma once
#include "../Source/SkyCarrier/Captain.h"
#include "../Source/SkyCarrier/BayLayout.h"

#include <set>
#include <vector>

namespace lab
{
using namespace flight;

constexpr double Width = 25; // m, a little less than the 28 m wingspan the game draws

enum class Scenario { Defense, Duel };

struct CarrierScenario
{
	const Scenario scenario;
	bool isDuel() const { return scenario == Scenario::Duel; }
	Battle b;
	FlightModel sails[2] = { { { 0, 0, 2500 }, 0, 150 }, { { Captain::Start, 0, 2700 }, 1.5708, 150 } };
	Captain captains[2];
	double hull[2] = { 100, 100 }, now = 0;
	int stock[2] = { 80, 80 }, sent[2] = {}, pending[2] = {}, landed[2] = {}, strikes;
	double release[2] = {}, nearest = 1e9, farthest = 0, worstHeight = 0;
	int shipShots = 0;
	std::vector<int> ids;
	std::set<std::pair<int, int>> touching;
	bool counting = true;
	int crashes[2] = {}; // two drones in the same place, by side: friends, enemies
	bool homeDrop = true; // every enemy drone starts at its own ship

	CarrierScenario(Scenario mode, unsigned seed, int strikes, bool cameras)
		: scenario(mode), b(seed), strikes(strikes)
	{
		b.cameras = cameras;
		if (isDuel()) { b.startDuel(ship(1)); }
		else { stock[1] = 0; hull[1] = 0; }
		b.ship = ship(0);
	}
	Ship ship(int side) const { return { sails[side].position, sails[side].velocity, sails[side].attitude, false, true, sails[side].rates }; }
	bool over() const { return hull[0] <= 0 || (isDuel() && hull[1] <= 0) || now > 900; }

	void step(double seconds)
	{
		now += seconds;
		const int carriers = isDuel() ? 2 : 1;
		if (b.hierarchy && !b.lesson)
		{
			b.navigate(seconds, stock[0], pending[0], hull[0], isDuel() ? Captain::steer(ship(0), ship(1)) : 0.);
		}
		for (int side = 0; side < carriers; ++side)
		{
			Command c;
			c.bank = isDuel() ? Captain::steer(ship(side), ship(1 - side)) * .489 : 0.;
			c.throttle = Captain::Throttle;
			if (side == 0 && b.hierarchy && !b.lesson)
			{
				const auto& policy = *b.hierarchy;
				const double altitude = sails[side].position.z;
				c.bank = policy.bank * .4886921905584123;
				c.climb = std::clamp(policy.climb * 7., std::clamp((1200 - altitude) / 40, -7., 7.),
					std::clamp((10500 - altitude) / 80, -7., 7.)) * .017453292519943295;
				c.throttle = policy.power;
			}
			sails[side].advance(seconds, c);
			worstHeight = std::max(worstHeight, std::abs(sails[side].position.z - (side ? 2700 : 2500)));
		}
		b.ship = ship(0);
		if (isDuel())
		{
			b.rival = ship(1);
			if (const double range = length(b.ship.at - b.rival.at); now > 120) { nearest = std::min(nearest, range); farthest = std::max(farthest, range); }
		}
		for (int side = 0; side < carriers; ++side)
		{
			if (b.lesson) { continue; }
			pending[side] += !side && b.team.link.enabled
				? b.dispatch(seconds, stock[side], pending[side], hull[side])
				: captains[side].launch(seconds, b.count(side) + pending[side], stock[side] - pending[side]);
			release[side] -= seconds;
			if (!pending[side] || release[side] > 0) { continue; }
			release[side] = .18;
			--pending[side]; --stock[side];
			const int slot = sent[side]++;
			const Vec bay = b.hierarchy ? baySlot(stock[side]).position : Vec{0,slot%2 ? 150. : -150.,0};
			const Vec home = b.hierarchy ? baySlot(slot%Formation).position : bay;
			const int id = b.launch(slot, b.base(side).place(bay), home, side, side && Captain::striker(slot));
			ids.push_back(id);
			homeDrop &= length(b.body(id)->at - b.base(side).place(bay)) < .01;
			if (!side && !b.hierarchy && slot % 8 == 0 && slot / 8 % 2 < strikes) { b.order(b.drone(id)->wing(), Mission::Strike); }
		}
		b.advance(seconds);
		if (counting) { touch(seconds); }
		for (const Event& e : b.events)
		{
			shipShots += e.kind == Event::Defended;
			if (e.kind == Event::ShipHit) { hull[e.hostile] -= isDuel() ? e.damage / Captain::Armour : e.damage; }
			if (e.kind == Event::Landed) { ++stock[e.hostile]; ++landed[e.hostile]; }
		}
	}
	/** Pairs that came closer than the drones are wide, counted once each time. Not in the bays, where they hang side by side. */
	void touch(double seconds)
	{
		std::erase_if(ids, [&](int id) { return !b.drone(id); });
		for (std::size_t i = 0; i < ids.size(); ++i)
		{
			const Body& p = *b.body(ids[i]);
			const Drone& mine = *b.drone(ids[i]);
			if (mine.age < 3 || (b.returning(mine) && length(p.at - b.base(mine.hostile).at) < 900)) { continue; }
			for (std::size_t j = i + 1; j < ids.size(); ++j)
			{
				const Body& q = *b.body(ids[j]);
				const Vec apart = q.at - p.at, back = (p.velocity - q.velocity) * seconds;
				if (length(apart) > 60) { touching.erase({ ids[i], ids[j] }); continue; }
				const Drone& other = *b.drone(ids[j]);
				if (other.age < 3 || (b.returning(other) && length(q.at - b.base(other.hostile).at) < 900)) { continue; }
				const double t = std::clamp(-dot(apart, back) / std::max(dot(back, back), 1e-9), 0., 1.);
				if (length(apart + back * t) < Width && touching.insert({ ids[i], ids[j] }).second) { ++crashes[mine.hostile != other.hostile]; }
			}
		}
	}
	void play() { while (!over()) { step(1. / 30); } }
};
}
