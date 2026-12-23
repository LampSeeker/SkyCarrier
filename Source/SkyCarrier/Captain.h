#pragma once

#include "Battle.h"

#include <algorithm>

/** Who sails the enemy's carrier in a duel. Plain rules. Standard C++, metres and seconds. */
namespace flight
{
struct Captain
{
	static constexpr double Start = 18000;   // between the ships when a duel begins
	static constexpr double Station = 13000; // it closes to this and then circles
	static constexpr double Period = 14;     // between two launches of eight
	static constexpr int Out = 40;           // it keeps this many in the air while the bays last

	static constexpr double Throttle = .7, Helm = .6; // a harder turn or less power bleeds the speed until the wing drops

	/** Hulls take this much less in a duel. Without it everybody attacking at once always wins, now that the ships have no guns. */
	static constexpr double Armour = 2;

	double timer = 6;

	/** Stick, left negative, never beyond Helm. */
	static double steer(const Ship& own, const Ship& enemy)
	{
		constexpr double Pi = 3.14159265358979;
		const Vec to = enemy.at - own.at;
		const double range = std::hypot(to.x, to.y), course = std::atan2(own.velocity.y, own.velocity.x);
		double off = std::remainder(std::atan2(to.y, to.x) - course, 2 * Pi);
		// Broadside on at the station, turned in or out by up to 60 degrees when it is too far or too close.
		const double turned = Pi / 2 - std::clamp((range - Station) / 3000, -1., 1.) * Pi / 3;
		off -= off >= 0 ? turned : -turned;
		return std::clamp(std::remainder(off, 2 * Pi) / .35, -Helm, Helm);
	}

	/** How many drones to send out now. */
	int launch(double seconds, int out, int stock)
	{
		timer -= seconds;
		if (timer > 0 || out + 8 > Out || stock <= 0) { return 0; }
		timer = Period;
		return std::min(8, stock);
	}

	/** Every other wing goes for the enemy ship, the rest stay to defend. */
	static bool striker(int slot) { return slot / 8 % 2 == 1; }
};
}
