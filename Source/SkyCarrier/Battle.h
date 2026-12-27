#pragma once

#include "Commander.h"
#include "Radar.h"
#include "Rocket.h"
#include "Team.h"
#include "Hierarchy.h"
#include "FlightSafety.h"

#include <array>
#include <memory>

/**
 * The air battle itself: every drone and missile, who shoots whom, and what that does. The entities live in an EnTT
 * registry inside. Unreal only draws them, and Tests/Lab.h fights whole raids with the same code.
 * Standard C++, metres and seconds. Entities are known by a number that is never used again.
 */
namespace flight
{
constexpr double LaunchTime = 1.5;  // until a drone is clear of the ship
constexpr double EngineStart = 0.4;
constexpr double Endurance = 240;   // s at full speed on one tank, longer the slower it flies
constexpr int Formation = 80;       // places around the ship, eight to a wing

struct Ship
{
	Vec at, velocity;
	Quat attitude;
	bool shield = false, guns = true;
	Vec rates{}; // angular velocity in the carrier's body frame, rad/s
	/** Half axes and centre of the shield, which drones also keep out of. */
	static constexpr Vec Envelope{ 170, 740, 170 }, EnvelopeCentre{ -10, 0, 25 };

	Vec place(const Vec& local) const { return at + attitude.rotate(local); }
	Vec velocityAt(Vec world) const { return velocity + cross(attitude.rotate(rates),world-at); }
	Vec envelopePoint(Vec world, double ahead = 0.) const;
	/** Below 1 is inside the envelope. */
	double envelope(const Vec& world) const;
	double sweptEnvelope(Vec from, Vec to) const;
};

struct Body
{
	Vec at, velocity;
	Attitude attitude;
};

struct Drone
{
	bool hostile = false;
	bool striker = false; // hostile that goes for the ship, the others escort it
	int slot = 0;
	int health = 3;
	int hits = 0;     // of the next health point lost to guns
	int missiles = 0;
	double launchRange = 0; // m, fires them from here
	int interceptors = 2; // of an own one, against missiles. A landed drone goes out again with new ones
	double interceptorTimer = 0;
	double age = 0, cooldown = 0, missileTimer = 0, breakTime = 0;
	int credit = 0;   // health points its gun took from others
	double burst = 0, gunTimer = 0; // seconds of firing left, until the next round
	Vec spot;       // its bay on the ship it came from
	Vec mark;       // on the enemy ship, where it aims
	Vec breakPoint; // from the ship
	Order order;
	double orderAge = 0;
	// Its plan for the next two seconds, see Battle::foresee.
	static constexpr int Ahead = 20; // steps of .1 s
	std::array<Vec, Ahead + 1> path; // told to its own side
	double planned = -1;             // when, by the battle's clock
	Vec pull;                        // m/s2, how its flight bends right now, for everybody to see
	double swerve = 0, around = 0, pace = 1; // rad off the way it wants to go, towards which side, share of the speed
	double fuel = 1;     // share of a full tank, only the ship fills it up again
	bool low = false;    // just enough left to get home

	int assignedWing = -1, consent = 3;
	Mission objective = Mission::Auto;
	Airframe airframe{};
	Vec previousAt{};
	bool measurable = false, clearOfBay = false;
	bool unsafePlan = false;
	double consentUntil = 0;
	int wing() const { return hostile ? 0 : assignedWing >= 0 ? assignedWing : slot % Formation / 8; }
	/** Two of every eight stay with the ship, to be there when a missile comes. */
	bool guard() const { return !hostile && slot % 8 >= 6; }
};

struct Missile
{
	Rocket rocket;
	Vec spot;      // on the ship
	int goal = -1; // drone, or -1 for the ship
	bool hostile = true;
	Vec ahead;     // where it expects to meet its goal
};

/** The same missile, fired by an own drone at a missile. */
struct Interceptor
{
	Rocket rocket;
	int goal = -1, shooter = -1;
};

/** What own drones do about missiles coming for the ship. */
enum class MissileDefense
{
	Block,   // fly in the way and be lost
	Nearest, // each fires at the closest one it can reach, knowing only its own shots. For comparison
	Shared,  // the wings share out the targets, most urgent first, and fire again after a miss
};

/** A gun round in flight. Not an entity: nothing ever asks for a particular one, and there are hundreds. */
struct Round
{
	Vec at, velocity;
	Vec spot;          // on the ship, for one fired at the hull
	bool hull = false;
	bool hostile = false;
	double age = 0;
	int shooter = -1;
};

/**
 * Where to point the gun to hit something moving: ahead of it and above, since the round keeps the shooter's own
 * velocity, slows down in the air and falls.
 */
Vec leadShot(const Vec& at, const Vec& velocity, const Vec& target, const Vec& targetVelocity);
void flyRound(Round& round, double seconds);

struct Event
{
	enum Kind
	{
		ShipHit,     // by `damage`
		Defended,    // the ship's gun fired at `to`
		Fired,       // missile id left its drone
		Landed,      // drone id is back in its bay
	} kind;
	int id = -1;
	Vec to;
	double damage = 0;
	bool hostile = false; // it is about the enemy's ship or drone
};

class Battle
{
public:
	explicit Battle(unsigned seed);
	~Battle();

	/** Gives the enemy a ship of its own: its drones come from there, defend it and go home to it. The caller moves both. */
	void startDuel(const Ship& enemy);
	int launch(int slot, const Vec& from, const Vec& bay, bool hostile = false, bool striker = false);
	int attack(const Vec& from, const Vec& heading, bool striker, int slot);
	/** A missile already on its way to the ship, from outside the battle. */
	int incoming(const Vec& from);
	/** Orders take effect in the next step. */
	void order(int wing, Mission mission, int focus = -1);
	void advance(double seconds);

	/** Null once it is gone. */
	const Body* body(int id) const;
	const Drone* drone(int id) const;
	const Missile* missile(int id) const;
	const Rocket* rocket(int id) const; // of a missile or an interceptor
	int count(bool hostile) const;
	int inbound() const; // missiles on their way to the ship
	Vec post(const Drone& d) const; // its place in the formation around its ship
	bool based(const Drone& d) const { return !d.hostile || duel; } // has a ship to go home to
	bool raiding(const Drone& d) const; // on its way to the enemy ship
	bool returning(const Drone& d) const;
	const Ship& base(bool hostile) const { return hostile && duel ? rival : ship; }

	Ship ship;
	Ship rival; // only in a duel
	Radar radar; // all that the own side knows about where the enemy is
	Commander commander;
	Team team;
	PilotPolicy pilot;
	ControlTrace* controlTrace = nullptr;
	// Optional lab adapter for delayed or noisy observations. Never changes the radar state.
	struct ObservationFilter
	{
		virtual void apply(std::vector<Contact>& contacts) = 0;
	protected:
		~ObservationFilter() = default;
	};
	ObservationFilter* observationFilter = nullptr;
	static const Net& learnedTeam();
	static PilotPolicy learnedPilot();
	void useLearnedStack();
	void usePaceStack(); // JointStack taught to choose its speed as well
	void useJointStack();
	void useFleet(const FleetPolicy& weights, bool silent = false);
	void useFleet(bool silent = false);
	std::unique_ptr<Hierarchy> hierarchy;
	FlightSafety safety;
	// Optional offline lesson. The game always follows the live commander.
	struct Lesson
	{
		virtual Vec target(int slot, double time, Vec at, Vec normal) const = 0;
	protected:
		~Lesson() = default;
	};
	const Lesson* lesson = nullptr;
	void placeForLesson(int id, Vec at, Vec velocity, Vec nose);
	void useHierarchy(const FleetModel* model = nullptr, bool silent = false);
	void navigate(double seconds, int stock, int pending, double hull, double helm);
	int dispatch(double seconds, int stock, int pending, double hull);
	void useScratchStack();
	void useRobustStack();
	std::vector<Event> events; // of the last step
	std::vector<Round> rounds;
	bool cameras = true; // drones aim through their TargetTracker, else a fixed share of shots misses, which is far quicker
	int kills = 0, blocked = 0, intercepted = 0;
	int expired = 0; // missiles for the ship that ended without reaching anything

	MissileDefense missileDefense = MissileDefense::Shared;
	Radar missileRadar; // tracks missiles, idle while the drones only block
	int shots = 0, doubled = 0, downed = 0; // interceptors fired, of those at a target that had one coming, missiles destroyed by them
	double firstDowned = 0; // m from the ship

private:
	struct World;
	double residual = 0;
	void stepWorld(double seconds);
	void decide();
	void regroup();
	void block();
	void engage();
	void chase(double seconds); // the interceptors
	void fly(double seconds);
	void integrate(Vec& at, Vec& velocity, Attitude& attitude, const Drone& drone,
		Vec desired, double dt, double hard, ControlTrace* trace, bool preview, double offset = 0);
	void auditFlight(double seconds);
	void home(double seconds); // the missiles
	void trigger(int id, Drone& d, const Body& b, const Vec& target, const Vec& targetVelocity, bool hull);
	bool clearGameShot(int id, const Drone& d, Vec from, Vec to);
	void hit(double seconds); // the gun rounds
	void defend(double seconds);
	Vec wanted(int id, Drone& d, const Body& b);
	/**
	 * Model predictive control: flies the next two seconds through the real flight model, first the way it wants to go,
	 * then other manoeuvres if that comes too close to somebody, and keeps the cheapest.
	 */
	void foresee(int id, Drone& d, const Body& b, const Vec& desired, double hard, double elapsed);
	double roll() { return std::uniform_real_distribution<>(-1, 1)(random); }

	std::unique_ptr<World> world;
	std::mt19937 random;
	std::mt19937 defenseRandom; // apart, so that the defence chosen does not change the rest of the battle's luck
	Tactics brains[2] = { Tactics(true), Tactics(false) }; // own drones, hostile ones
	double now = 0, decideTimer = 0, gunTimer = 0;
	bool duel = false;
	int lastId = 0;
};
}
