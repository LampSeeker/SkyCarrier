#pragma once

#include "Tactics.h"

#include <array>
#include <random>

/**
 * The middle layer: every drone in a fight picks its next move while watching the friends around it. All of them share
 * one small network. The commander above says which enemies are a wing's business, flyDrone below does the flying.
 * Without a network everyone follows Tactics. Standard C++, trained by Tests/TrainTeam.cpp.
 */
namespace flight
{
/** Fully connected, two hidden layers. */
struct Net
{
	static constexpr int Hidden = 48;
	int in = 0, out = 0;
	std::vector<float> weights;

	Net() = default;
	Net(int inputs, int outputs) : in(inputs), out(outputs), weights(size()) {}
	int size() const { return (in + 1) * Hidden + (Hidden + 1) * Hidden + (Hidden + 1) * out; }
	struct Pass { std::array<float, Hidden> a, b; std::array<float, 10> y; };
	void run(const float* x, Pass& pass) const;
};

enum class Move
{
	Rules,   // what Tactics says
	Press,   // straight at the main target
	Flank,   // the same target from another side than the friend on it
	Free,    // an enemy nobody is on
	Support, // whoever is chasing a friend
	Evade,
};
constexpr int Moves = 6;

/** How fast it does that, a second choice for networks with that many more outputs. */
constexpr int Paces = 4;
constexpr double PaceSpeed[Paces] = { 0, 200, 250, DroneSpeed }; // as the rules would, tight turns, saving fuel, flat out

class Team
{
public:
	static constexpr double Period = .6; // s, between two decisions of a drone
	static constexpr double Range = 4000; // no enemy closer than this, no fight
	static constexpr int Friends = 3;
	static constexpr int Seen = 24 + Friends * 8 + 4;
	static constexpr int Full = Seen + 1; // and the fuel, for networks that choose their speed
	using View = std::array<float, Full>;

	/** Replaces the orders of the drones that are in a fight. */
	void direct(double now, const Vec& home, const std::vector<Pilot>& pilots, const std::vector<Contact>& contacts, std::map<int, Order>& orders, std::mt19937& random);

	const Net* net = nullptr;

	/** What the network made of one drone's situation, for showing. Whoever sets `watch` empties `thoughts`. */
	struct Thought
	{
		int id, move, target;
		std::array<float, Moves> odds; // 0 for a move that is not open to it
		int pace;
	};
	bool watch = false;
	std::vector<Thought> thoughts;

	// For training only.
	struct Step
	{
		int id;
		View view;
		int allowed; // a bit for every move
		int move;
		float chance; // log, of the pace as well
		int pace = 0;
		std::array<float, Friends * 2> beside{}; // how fast the friends in the view chose to be and their fuel, for the critic
	};
	bool explore = false;
	std::array<int, Moves>* histogram = nullptr; // optional count of decisions, before order execution
	bool maskFriends = false; // ablation: hide the three neighbour slots, preserve legal moves
	std::vector<Step> log;
	std::map<int, double> merit; // for working together: a friend saved, two sides of one target, less for crowding

private:
	struct Memory
	{
		Move move = Move::Rules;
		double until = -100;
		int target = -1, saving = -1, pace = 0;
	};
	std::map<int, Memory> memory;
};
}
