// A whole raid without Unreal. The ship flies straight and has no engines to lose, all the rest is the game's own Battle.
#pragma once
#include "../Source/SkyCarrier/Battle.h"

#include <algorithm>

namespace lab
{
using namespace flight;

struct Raid
{
	Battle battle;
	double now = 0, hull = 100;
	int launched = 0, own, landed = 0;
	bool training;
	double lastLoss = 0; // when either side last lost a drone
	int alive = 0;
	std::vector<int> ids; // of all own drones launched so far

	/**
	 * For training the raid starts where the commander has to act at once: enemies at 40 % of the usual range from any
	 * side and height, own drones already on station. The game and the exams keep the long approach.
	 */
	Raid(int drones, int enemies, Plan plan, unsigned seed, bool inTraining = false) : battle(seed), own(drones), training(inTraining)
	{
		std::mt19937 random(seed);
		battle.cameras = false;
		battle.ship.at = { 0, 0, 2500 };
		battle.ship.velocity = { 150, 0, 0 };
		std::uniform_real_distribution<> any(0, 1);
		const double turn = training ? any(random) * 6.283185307 : 0, higher = training ? any(random) * 2000 - 500 : 0;
		int slot = 0;
		for (const Raider& r : raid(plan, enemies, random))
		{
			Vec from = r.at;
			if (training) { from = Vec{ r.at.x * std::cos(turn) - r.at.y * std::sin(turn), r.at.x * std::sin(turn) + r.at.y * std::cos(turn), 0 } * .4 + Vec{ 0, 0, r.at.z + higher }; }
			battle.attack(battle.ship.at + from, from * -1, r.striker, slot++);
		}
		for (; training && launched < own; ++launched)
		{
			Drone d;
			d.slot = launched;
			ids.push_back(battle.launch(launched, battle.post(d), { 0, launched % 2 ? 150. : -150., 0 }));
		}
	}

	bool over() const { return hull <= 0 || now > 360 || battle.count(true) == 0 || (training && now - lastLoss > 60); } // nothing happens any more
	bool won() const { return hull > 0 && battle.count(true) == 0; }
	int left() const { return own - launched + battle.count(false) + landed; }

	void step(double seconds)
	{
		now += seconds;
		for (; launched < own && now > .18 * launched; ++launched) { ids.push_back(battle.launch(launched, battle.ship.at, { 0, launched % 2 ? 150. : -150., 0 })); }
		battle.ship.at = battle.ship.at + battle.ship.velocity * seconds;
		battle.advance(seconds);
		if (const int left = battle.count(false) + battle.count(true); left != alive)
		{
			alive = left;
			lastLoss = now;
		}
		for (const Event& e : battle.events)
		{
			hull -= e.damage;
			landed += e.kind == Event::Landed;
		}
	}
	void play() { while (!over()) { step(1. / 30); } }
};
}
