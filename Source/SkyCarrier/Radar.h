#pragma once

#include "Tactics.h"

#include <random>

/**
 * The ship's radar, made for play: fixed electronically steered faces all round, so no sweep to wait for.
 * Far targets are found by chance and measured roughly, near ones at once and well. The commander, the wings
 * and the player's scope know only what is tracked here. Standard C++, metres and seconds.
 */
namespace flight
{
struct Track
{
	Vec at, velocity; // estimated for the time of the last scan
	double seen = 0;  // time of the last echo
	int echoes = 1;
};

class Radar
{
public:
	static constexpr double Range = 40000;
	static constexpr double SureRange = 25000; // an echo from every look up to here
	static constexpr double Memory = 4;        // a track lives this long without an echo

	/**
	 * One look at everything in the air. shortcut: echoes know whose they are, so tracks never get swapped,
	 * and nothing hides behind mountains. Add both if low flying or jamming becomes part of the game.
	 * `inbound` is the closing speed assumed for something seen for the first time.
	 */
	void scan(double now, const Vec& self, const std::vector<Contact>& air, std::mt19937& random, double inbound = 240);

	std::map<int, Track> tracks;

private:
	double last = 0;
};
}
