#pragma once

#include "Tactics.h"

#include <array>
#include <random>

/**
 * The layer above Tactics: tells enemy groups apart and carries out what the player asked of each wing of eight.
 * Wings without an order choose for themselves. Sharing them out by rule from here was tried in the lab and won no more raids.
 */
namespace flight
{
enum class Mission { Auto, Intercept, Escort, Return, Strike, Defense, Reserve };

/** Enemies that fly together. */
struct Threat
{
	std::set<int> contacts;
	Vec at;
	double range = 1e9; // of the closest one from the ship
	double eta = 1e9;   // seconds until it could be there
};

/** Most urgent first. */
std::vector<Threat> groups(const Vec& home, const std::vector<Contact>& contacts);

class Commander
{
public:
	static constexpr double GroupGap = 3000; // further apart than this is another group
	static constexpr double ThinkPeriod = 2; // s, a wing left to itself does not change its mind more often
	static constexpr double Reach = 2;       // a wing sent by the player goes this much further out than others

	/** `focus` is any member of the group meant, or -1 for the most urgent one. */
	void order(int wing, Mission mission, int focus = -1);
	struct Planner
	{
		virtual void plan(Commander& commander, const std::vector<Pilot>& pilots) = 0;
	protected:
		~Planner() = default;
	};
	Planner* planner = nullptr;
	void recommend(int wing, Mission task, int group = -1)
	{
		if (wishes.count(wing) || task == Mission::Auto) { return; }
		if (task == Mission::Intercept && (group < 0 || group >= int(threats.size()))) { return; }
		advice[wing] = { task, task == Mission::Intercept ? threats[group].contacts : std::set<int>{} };
	}
	void clearAdvice(int wing) { advice.erase(wing); }
	void detachPlanner() { planner = nullptr; advice.clear(); thought = -100; }
	Mission mission(int wing) const;
	// Effective objective, preserving the distinction between player and automatic orders.
	Mission assigned(int wing) const
	{
		const auto active = mission(wing);
		const auto it = advice.find(wing);
		return active == Mission::Auto && it != advice.end() ? it->second.mission : active;
	}

	/** Fills in what the pilots may attack. An interception ends when its group is gone. */
	void direct(double now, const Vec& home, std::vector<Pilot>& pilots, const std::vector<Contact>& contacts);

	std::vector<Threat> threats; // as of the last call

	/**
	 * What Tests/Train.cpp learns: how much each fact about the battle speaks for holding a wing back or sending it
	 * at a group. All zero leaves every wing to choose its own targets.
	 */
	static constexpr int Facts = 5;
	using Policy = std::array<double, 3 * Facts>;
	Policy policy{};
	double adviceReach = Reach; // player orders always retain full reach
	/**
	 * From Tests/policies/commander-2026-12-23.txt. Off in the game: it wins only by sending every wing out at once, before
	 * it has formed up. Held to the usual range it does no better than the rules, and the rules let out as far do better.
	 */
	static constexpr Policy Learned{ -1.142, -.370, -.166, -.491, .166, .370, .909, .735, -.011, .197, -.499, -.322, .630, .539, 1.839 };

private:
	struct Wish
	{
		Mission mission;
		std::set<int> group;
	};
	void think(const std::vector<Pilot>& pilots);

	std::map<int, Wish> wishes; // of the player
	std::map<int, Wish> advice; // of the policy, for the other wings
	double thought = -100;
	const std::set<int> nobody;
};

/** How a raid comes in. */
enum class Plan { Mass, Feint, Pincer, Flank };
constexpr int Plans = 4;

struct Raider
{
	Vec at; // from the ship: ahead, right, up
	bool striker;
};

std::vector<Raider> raid(Plan plan, int count, std::mt19937& random);

// Game and standalone training use the same wave in ship-relative metres.
std::vector<Raider> carrierWave(int wave, std::mt19937& random);

/** Where the missiles of one salvo start, from the ship: three groups 120 degrees apart, `range` metres out. */
std::vector<Vec> salvo(int count, double range, std::mt19937& random);
}
