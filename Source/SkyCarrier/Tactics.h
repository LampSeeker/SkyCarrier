#pragma once

#include "FlightModel.h"
#include "NeuralPilot.h"

#include <map>
#include <set>
#include <vector>

/**
 * Air combat rules for a group of drones, after the usual two-ship doctrine. Pairs are the unit that fights:
 * pairs share out the targets, split to attack from two sides, then one presses while the other covers.
 * Standard C++ only, so Tests/TacticsTest.cpp can fight whole battles without Unreal. Metres and seconds.
 */
namespace flight
{
constexpr double DroneSpeed = 300;
constexpr double GunRange = 700;

enum class Role
{
	Form,    // nobody to fight: hold formation around the carrier
	Spread,  // far out: close in side by side, able to see behind each other
	Bracket, // approach to one side while the partner takes the other
	Engage,  // press the attack
	Cover,   // stay behind and above the partner, kill whoever goes after it
	Defend,  // someone is on the tail: turn hard into them
	Regroup, // too far from the carrier
	Retire,  // badly damaged: go home
	Block,   // put itself in the way of a missile, the ship gives this order and puts the velocity in pace
	Aim,     // turn towards a missile to fire at it, given the same way
};

struct Pilot
{
	int id;
	Vec at, velocity;
	int health = 3;
	bool free = true; // false for one with a job of its own, it still defends itself
	int wing = 0;
	const std::set<int>* targets = nullptr; // contacts the commander prefers for its wing, an empty set keeps it with the ship
	double reach = 1; // how much further out than usual it may go
	double fuel = 1;  // share of a full tank
	Vec station{}; // local formation objective for hierarchy workers
	bool joining = false;
	std::array<float,8> flightState{};
};

struct Contact
{
	int id;
	Vec at, velocity;
};

struct Order
{
	Role role = Role::Form;
	int target = -1;  // contact to track and shoot, if any
	Vec point, pace;  // where to go and the speed to match there, pace is unused for a pursuit
	double speed = 0; // m/s to do it at, 0 leaves that to the rules
	double joinGain = 1;
	Vec stationOffset{};
};

class Tactics
{
public:
	static constexpr double CommitRange = 16000; // from the carrier to a contact worth meeting, picked in the lab with ShareCost
	static constexpr double LeashRange = 18000;  // from the carrier to a pilot
	static constexpr double SplitRange = 2500;  // pairs close in side by side until here
	static constexpr double MergeRange = 1300;  // the split attack ends here
	static constexpr double ThreatRange = 900;
	static constexpr double ShareCost = 6000;   // m, how much further a pair flies to a contact nobody has yet
	static constexpr double StrayCost = 6000;   // m, how much closer a contact outside its orders must be
	static constexpr double Forward = 8000;     // m, the ship's own drones go this much further out, to meet attackers before they fire
	static constexpr double FireLine = 8000;    // from the carrier, where attackers can fire their missiles at it
	static constexpr double DangerTime = 30;    // s before one gets there that it starts to count
	static constexpr double DangerCost = 6000;  // m, how much further a pair flies to one that is there
	static constexpr int PairsPerContact = 2;   // further pairs stay with the carrier
	static constexpr int FewContacts = 8;       // the ship's own drones finish off this many in greater numbers
	static constexpr int PairsPerLast = 6;

	/** Pilots based on the ship stay near it and go home when badly damaged. */
	explicit Tactics(bool based) : bBased(based) {}

	/** Decides for every pilot from what the group knows. A few times a second is enough. */
	std::map<int, Order> decide(double now, const Vec& home, const std::vector<Pilot>& pilots, const std::vector<Contact>& contacts);

private:
	struct Memory
	{
		int partner = -1;
		int target = -1;
		bool pressing = false;
		bool regrouping = false;
		double since = -100; // last change of who presses
		double defendUntil = -100;
		int threat = -1;
	};
	std::map<int, Memory> memory;
	bool bBased;
};

/** The contact a pilot's gun bears on when it points along `nose`, or -1. Keeps the current one while it stays in the sights. */
int inSights(const Vec& at, const Vec& nose, const std::vector<Contact>& contacts, int current = -1);

/** Velocity that carries out an order given `age` seconds ago. Form and Retire are up to the caller. */
Vec steer(const Order& order, const Vec& at, double age);

/** Where a drone points and how fast it is turning. */
struct Attitude
{
	Vec nose;            // set from the velocity in the first step
	Vec wing{ 0, 0, 1 }; // up for whoever sits in it
	double roll = 0, pitch = 0; // rad/s
	double yaw = 0;
	Vec controls{}; // normalized aileron, elevator and rudder
	double engine = 0, brake = 0;
};

// Optional diagnostics sampled inside the flight integrator, before any camera transform.
struct MotionAudit
{
	long long samples = 0, reversing = 0, flipped = 0, invalid = 0;
	double minForward = 1e9, minGround = 1e9, maxStepDegrees = 0;
	void sample(Vec previous, Vec current, Vec nose, Vec wind = {});
};

/** Feedback policy fitted on velocity tracking episodes. Defaults reproduce the original pilot. */
struct PilotPolicy
{
	double pathGain = 1 / .7, rollGain = 4, rollDamping = 0;
	double pitchGain = 3, pitchDamping = 0, speedGain = 4;
	const NeuralPilot* network = nullptr;
	// Optional simulation conditions. Default flight is still air at reference mass.
	struct Conditions
	{
		Vec wind;
		double mass = 1, drag = 1, thrust = 1;
	};
	const Conditions* conditions = nullptr;
	MotionAudit* audit = nullptr;
};

/**
 * Drone flight made for play, with its own pilot. The nose leads and the path follows as the wing builds lift, turning
 * hard costs speed, too slow it stalls, too fast it gets heavy, and rolling and pitching take time to start and stop.
 * `effort` up to 1 is how hard the pilot rolls and pulls. Returns the lift.
 */
Vec flyDrone(Vec& velocity, Attitude& attitude, const Vec& desired, double seconds, bool powered, double effort = 1, const PilotPolicy& policy = {}, ControlTrace* trace = nullptr);

/** How hard a drone flies in this role: calm in formation, everything it has when it is chased. */
double effort(Role role);
}
