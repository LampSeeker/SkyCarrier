#include "Battle.h"

#include "TargetTracker.h"

#include <algorithm>
#include <entt.hpp>
#include <unordered_map>

namespace flight
{
namespace
{
constexpr double DecidePeriod = .2;
// The guns, tuned for play.
constexpr double MuzzleSpeed = 1000;  // on top of the shooter's own velocity
constexpr double RoundDrag = .0003;   // 1/m, a third of the speed is gone after 1.3 km
constexpr double RoundLife = 1;
constexpr double RoundPeriod = .05, Burst = .6, BurstPause = .4;
constexpr double Spread = .004;       // rad
constexpr double GunSwing = .95;      // cosine, how far off the nose the gun still reaches
constexpr double RoundRadius = 11;    // a round passing closer than this hits
constexpr int HitsPerHealth = 2;
constexpr double RoundDamage = .12;   // to the hull
constexpr double BlindError = 15;     // m/s, how wrong a drone is about its target's velocity without cameras, about what the trackers achieve
constexpr double Joining = 15;        // m/s2, closing speed that can still be braked away
constexpr double Elbow = 50;          // m, room a drone wants around it. It is drawn 28 m wide, places in the formation are 100 m apart
constexpr double Lookout = 1200;     // m, two drones head on cover that in the two seconds they plan ahead
constexpr double HardDeck = 1000;     // the hills around Seoul reach 800
constexpr double HullRange = 480;     // hostile guns against the ship
constexpr double ShipFuse = 30; // around a spot on the hull
constexpr double BlockRadius = 30;    // a drone this close to the path takes the hit for the ship
constexpr double BlockTurn = 50;      // m/s2, below a drone's limit to leave a margin
constexpr double BlockRoll = .8;      // s, to roll into that turn and build up lift
constexpr double ShipGunRange = 1200, ShipGunPeriod = .35, ShipGunChance = .5;
// Fired from here, or closer if the rocket would not get there: chasing the ship from astern costs it a third of its range.
constexpr double LaunchNear = 6000, LaunchFar = 8000;
constexpr double InterceptorChance = .67; // one in three fails, so that time for a second shot is worth having
constexpr double InterceptorPeriod = 1;   // s, between two shots of a drone
constexpr double SmallSeekerRange = 1000; // sees a missile itself from here, before that it follows the radar
constexpr double ShotCone = 1.6;           // rad, how far off the way to the meeting point a shot may start. The nozzle turns it there
constexpr double AimRate = .4;            // rad/s, how fast a drone comes round to aim, on the low side

Vec unit(const Vec& v)
{
	const double l = length(v);
	return l > 1e-6 ? v * (1 / l) : Vec{ 1, 0, 0 };
}

/** Winds around the way to go, which the flight model turns into a barrel roll. */
Vec corkscrew(const Vec& desired, double phase, double width)
{
	const Vec ahead = unit(desired), side = unit(cross({ 0, 0, 1 }, ahead)), up = cross(ahead, side);
	return unit(ahead + (side * std::cos(phase) + up * std::sin(phase)) * width) * length(desired);
}

/** On the hull, `span` from -1 at the left tip to 1. Follows the raised wing. */
Vec hullSpot(double span) { return { 10 - 50 * std::abs(span), 450 * span, 50 * span * span }; }

double passes(const Vec& p, const Vec& a, const Vec& b)
{
	const Vec ab = b - a;
	return length(p - (a + ab * std::clamp(dot(p - a, ab) / std::max(dot(ab, ab), 1e-9), 0., 1.)));
}
}

Vec leadShot(const Vec& at, const Vec& velocity, const Vec& target, const Vec& targetVelocity)
{
	Vec aim = unit(target - at);
	double time = length(target - at) / MuzzleSpeed;
	for (int i = 0; i < 4; ++i)
	{
		const Vec to = target + targetVelocity * time + Vec{ 0, 0, .5 * FlightModel::Gravity * time * time } - at, way = unit(to);
		const double along = dot(way, velocity), aside = dot(velocity, velocity) - along * along;
		const double speed = along + std::sqrt(std::max(MuzzleSpeed * MuzzleSpeed - aside, 0.));
		aim = unit(way * speed - velocity);
		time = std::min((std::exp(RoundDrag * length(to)) - 1) / (RoundDrag * speed), 3.);
	}
	return aim;
}

void flyRound(Round& round, double seconds)
{
	const Vec before = round.velocity;
	round.velocity = before * (1 / (1 + RoundDrag * length(before) * seconds)) - Vec{ 0, 0, FlightModel::Gravity * seconds };
	round.at = round.at + (before + round.velocity) * (seconds / 2);
	round.age += seconds;
}

struct Id { int value; };

/** What the drone's camera is on: whoever is in the sights, else the ordered one. */
struct Aim
{
	int target = -1;
	std::unique_ptr<TargetTracker> tracker;
	Vec error; // of the target's velocity, without cameras
};

struct Battle::World
{
	entt::registry all;
	std::unordered_map<int, entt::entity> byId;

	template<class T> T* get(int id)
	{
		const auto it = byId.find(id);
		return it == byId.end() ? nullptr : all.try_get<T>(it->second);
	}
	entt::entity add(int id)
	{
		const entt::entity e = all.create();
		all.emplace<Id>(e, id);
		return byId[id] = e;
	}
	void remove(int id)
	{
		// Something can end twice in one step, landing under fire for one.
		if (const auto it = byId.find(id); it != byId.end())
		{
			all.destroy(it->second);
			byId.erase(it);
		}
	}
	Drone* living(int id)
	{
		Drone* d = get<Drone>(id);
		return d && d->health > 0 ? d : nullptr;
	}
};

double Ship::envelope(const Vec& world) const
{
	const Vec v = attitude.unrotate(world - at) - EnvelopeCentre;
	return length({ v.x / Envelope.x, v.y / Envelope.y, v.z / Envelope.z });
}

Battle::Battle(unsigned seed) : world(std::make_unique<World>()), random(seed), defenseRandom(seed ^ 0x5ea5a1fu) {}
Battle::~Battle() = default;

// Embed the evaluated snapshots so packaged games need no external policy files.
const Net& Battle::learnedTeam()
{
	static const Net actor = []
	{
		static constexpr double weights[] = {
#include "../../Tests/policies/team-2026-12-23.txt"
		};
		constexpr int h = Net::Hidden;
		static_assert(sizeof(weights) / sizeof(double) == (Team::Seen + 1) * h + (h + 1) * (h + Moves));
		Net net(Team::Seen, Moves);
		for (int i = 0; i < net.size(); ++i) { net.weights[i] = float(weights[i]); }
		return net;
	}();
	return actor;
}

PilotPolicy Battle::learnedPilot()
{
	return {
#include "../../Tests/policies/pilot-2026-12-23.txt"
	};
}

void Battle::useLearnedStack()
{
	commander.policy = Commander::Learned;
	commander.adviceReach = 1; // keep the normal formation phase
	team.net = &learnedTeam();
	pilot = learnedPilot();
}

namespace
{
// Both checkpoint types store commander, team, and motor in the same order.
struct StackSnapshot
{
	Commander::Policy command;
	Net actor;
	NeuralPilot motor;

	template<size_t N>
	explicit StackSnapshot(const double (&data)[N])
	{
		constexpr int h = Net::Hidden;
		constexpr size_t rest = std::tuple_size_v<Commander::Policy> + std::tuple_size_v<NeuralPilot::Weights>;
		constexpr size_t plain = (Team::Seen + 1) * h + (h + 1) * (h + Moves), paced = (Team::Full + 1) * h + (h + 1) * (h + Moves + Paces);
		static_assert(N == rest + plain || N == rest + paced);
		actor = N == rest + paced ? Net(Team::Full, Moves + Paces) : Net(Team::Seen, Moves);
		size_t i = 0;
		for (double& v : command) { v = data[i++]; }
		for (float& v : actor.weights) { v = float(data[i++]); }
		for (float& v : motor.weights) { v = float(data[i++]); }
	}

	void apply(Battle& battle, PilotPolicy policy) const
	{
		battle.commander.policy = command;
		battle.commander.adviceReach = 1;
		battle.team.net = &actor;
		battle.pilot = policy;
		battle.pilot.network = &motor;
	}
};
}

void Battle::useJointStack()
{
	static constexpr double data[] = {
#include "../../Tests/policies/joint-2026-12-23.txt"
	};
	static const StackSnapshot selected(data);
	selected.apply(*this, learnedPilot());
}

void Battle::usePaceStack()
{
	static constexpr double data[] = {
#include "../../Tests/policies/pace-2026-12-23.txt"
	};
	static const StackSnapshot selected(data);
	selected.apply(*this, learnedPilot());
}

void Battle::useScratchStack()
{
	static constexpr double data[] = {
#include "../../Tests/policies/scratch-2026-12-23.txt"
	};
	static const StackSnapshot selected(data);
	selected.apply(*this, {});
}

void Battle::useRobustStack()
{
	static constexpr double data[] = {
#include "../../Tests/policies/robust-2026-12-23.txt"
	};
	static const StackSnapshot selected(data);
	selected.apply(*this, {});
}

void Battle::startDuel(const Ship& enemy)
{
	duel = true;
	rival = enemy;
	brains[1] = Tactics(true);
}

bool Battle::raiding(const Drone& d) const { return d.hostile ? d.striker || !duel : commander.mission(d.wing()) == Mission::Strike; }

bool Battle::returning(const Drone& d) const
{
	return based(d) && (d.low || d.order.role == Role::Retire || (raiding(d) && d.health <= 1) || (!d.hostile && commander.mission(d.wing()) == Mission::Return));
}

int Battle::launch(int slot, const Vec& from, const Vec& bay, bool hostile, bool striker)
{
	Drone d;
	d.hostile = hostile;
	d.striker = striker;
	d.slot = slot;
	d.spot = bay;
	d.missiles = hostile && !striker ? 1 : 2;
	d.missileTimer = 1.5 + 1.5 * roll();
	d.launchRange = LaunchNear + (LaunchFar - LaunchNear) * (.5 + .5 * roll());
	d.mark = hullSpot(roll());
	// The first of a new wing takes over from one that flew under this number before.
	if (!hostile && slot % 8 == 0) { commander.order(d.wing(), Mission::Auto); }
	const Ship& home = base(hostile);
	const entt::entity e = world->add(++lastId);
	world->all.emplace<Body>(e, from, home.velocity + home.attitude.rotate({ 100, 0, 0 }) + Vec{ 0, 0, -6 });
	world->all.emplace<Drone>(e, d);
	world->all.emplace<Aim>(e);
	return lastId;
}

int Battle::attack(const Vec& from, const Vec& heading, bool striker, int slot)
{
	Drone d;
	d.hostile = true;
	d.striker = striker;
	d.slot = slot;
	d.missiles = striker ? 2 : 1;
	d.missileTimer = 1.5 + 1.5 * roll(); // so that a raid does not fire as one
	d.launchRange = LaunchNear + (LaunchFar - LaunchNear) * (.5 + .5 * roll());
	d.mark = hullSpot(roll());
	const entt::entity e = world->add(++lastId);
	world->all.emplace<Body>(e, from, unit(heading) * (DroneSpeed * .8));
	world->all.emplace<Drone>(e, d);
	world->all.emplace<Aim>(e);
	return lastId;
}

int Battle::incoming(const Vec& from)
{
	const Vec spot = hullSpot(roll());
	const Vec way = ship.place(spot) - from;
	const entt::entity e = world->add(++lastId);
	world->all.emplace<Body>(e, from, unit(way) * DroneSpeed); // just off the rail
	world->all.emplace<Missile>(e, Missile{ {}, spot, -1, true, from + way });
	return lastId;
}

void Battle::order(int wing, Mission mission, int focus)
{
	commander.order(wing, mission, focus);
	decideTimer = 0;
}

const Body* Battle::body(int id) const { return world->get<Body>(id); }
const Drone* Battle::drone(int id) const { return world->get<Drone>(id); }
const Missile* Battle::missile(int id) const { return world->get<Missile>(id); }

const Rocket* Battle::rocket(int id) const
{
	if (const Missile* m = world->get<Missile>(id)) { return &m->rocket; }
	const Interceptor* i = world->get<Interceptor>(id);
	return i ? &i->rocket : nullptr;
}

int Battle::count(bool hostile) const
{
	int n = 0;
	for (const auto [e, d] : world->all.view<Drone>().each()) { n += d.hostile == hostile; }
	return n;
}

int Battle::inbound() const
{
	int n = 0;
	for (const auto [e, m] : world->all.view<Missile>().each()) { n += m.goal < 0 && m.hostile; }
	return n;
}

Vec Battle::post(const Drone& d) const
{
	// Chevrons of eight either side of the wing.
	const int row = d.slot % Formation / 8, column = d.slot % 8 / 2;
	return base(d.hostile).place({ 80. - row * 90 - column * 50, (d.slot % 2 ? 1 : -1) * (220. + column * 110), 210. + row % 3 * 50 });
}

void Battle::advance(double seconds)
{
	events.clear();
	now += seconds;
	if (!duel) { defend(seconds); } // in a duel the ships only carry, their drones do all the fighting
	decideTimer -= seconds;
	if (decideTimer <= 0)
	{
		decideTimer = DecidePeriod;
		decide();
		if (missileDefense == MissileDefense::Block) { block(); }
		else { engage(); }
	}
	fly(seconds);
	hit(seconds);
	chase(seconds);
	home(seconds);

	std::vector<int> gone;
	for (const auto [e, id, d] : world->all.view<const Id, const Drone>().each())
	{
		if (d.health <= 0)
		{
			gone.push_back(id.value);
			kills += d.hostile;
		}
	}
	for (const Event& event : events)
	{
		if (event.kind == Event::Landed) { gone.push_back(event.id); }
	}
	for (const int id : gone) { world->remove(id); }
}

void Battle::decide()
{
	std::vector<Pilot> pilots[2];
	std::vector<Contact> contacts[2];
	for (const auto [e, id, b, d] : world->all.view<const Id, const Body, const Drone>().each())
	{
		pilots[d.hostile].push_back({ id.value, b.at, b.velocity, d.health, (!based(d) || d.age > LaunchTime) && !d.guard() && !d.striker && !d.low, d.wing(), nullptr, 1, d.fuel });
		contacts[!d.hostile].push_back({ id.value, b.at, b.velocity });
	}
	// Own drones hear of the enemy from the ship's radar and aim with their own cameras. The attackers simply know.
	radar.scan(now, ship.at, contacts[0], random);
	contacts[0].clear();
	for (const auto& [id, track] : radar.tracks) { contacts[0].push_back({ id, track.at, track.velocity }); }
	if (observationFilter) { observationFilter->apply(contacts[0]); }
	commander.direct(now, ship.at, pilots[0], contacts[0]);
	for (int side = 0; side < 2; ++side)
	{
		auto orders = brains[side].decide(now, base(side == 1).at, pilots[side], contacts[side]);
		if (side == 0) { team.direct(now, ship.at, pilots[0], contacts[0], orders, random); }
		for (const auto& [id, order] : orders)
		{
			Drone& d = *world->get<Drone>(id);
			d.order = order;
			d.orderAge = 0;
		}
	}
}

void Battle::block()
{
	std::set<int> sent;
	for (const auto [e, at, m] : world->all.view<const Body, const Missile>().each())
	{
		if (m.goal >= 0 || !m.hostile) { continue; }
		const double speed = length(at.velocity);
		const Vec path = m.ahead - at.at, moving = unit(path) * speed;
		// The drone that can be on the path soonest. In a few seconds its course only bends so far, whatever its speed.
		int best = -1;
		Vec course;
		double soonest = length(path) / speed;
		for (const auto [f, id, b, d] : world->all.view<const Id, const Body, const Drone>().each())
		{
			const bool fighting = d.order.role == Role::Engage || d.order.role == Role::Bracket || d.order.role == Role::Defend;
			if (d.hostile || d.age <= LaunchTime || fighting || commander.mission(d.wing()) == Mission::Return || raiding(d) || sent.count(id.value)) { continue; }
			for (double t = .1; t < soonest; t += .1)
			{
				const Vec way = at.at + moving * t - b.at;
				if (length(way - b.velocity * t) <= .5 * BlockTurn * std::pow(std::max(t - BlockRoll, 0.), 2) && length(way) <= DroneSpeed * t)
				{
					best = id.value;
					soonest = t;
					course = way * (1 / t);
					break;
				}
			}
		}
		if (best >= 0)
		{
			sent.insert(best);
			Drone& d = *world->get<Drone>(best);
			d.order = { Role::Block, -1, {}, course };
			d.orderAge = 0;
		}
	}
}

void Battle::engage()
{
	std::vector<Contact> air;
	for (const auto [e, id, b, m] : world->all.view<const Id, const Body, const Missile>().each())
	{
		if (m.goal < 0 && m.hostile) { air.push_back({ id.value, b.at, b.velocity }); }
	}
	missileRadar.scan(now, ship.at, air, defenseRandom, DroneSpeed);
	if (missileRadar.tracks.empty()) { return; }

	std::map<int, int> coming; // interceptors on their way to each missile
	std::set<int> waiting;     // drones with a shot in the air
	for (const auto [e, i] : world->all.view<const Interceptor>().each())
	{
		++coming[i.goal];
		waiting.insert(i.shooter);
	}

	struct Shooter
	{
		int id;
		Drone* drone;
		const Body* body;
		Reach reach;
		bool busy; // in a fight: fires at what it happens to face, does not turn for it
	};
	std::vector<Shooter> ready;
	int stock = 0;
	for (const auto [e, id, b, d] : world->all.view<const Id, Body, Drone>().each())
	{
		if (d.hostile || d.health <= 0 || d.age <= LaunchTime || d.interceptors <= 0 || commander.mission(d.wing()) == Mission::Return) { continue; }
		stock += d.interceptors;
		if (d.interceptorTimer <= 0) { ready.push_back({ id.value, &d, &b, Reach(b.at.z, length(b.velocity), Sidewinder9X), d.order.role != Role::Form || raiding(d) }); }
	}

	struct Threat { int id; Vec at, velocity; double eta; };
	std::vector<Threat> threats;
	int open = 0; // nothing coming for them yet
	for (const auto& [id, t] : missileRadar.tracks)
	{
		const Vec to = ship.at - t.at;
		threats.push_back({ id, t.at, t.velocity, length(to) / std::max(dot(t.velocity - ship.velocity, unit(to)), 1.) });
		open += !coming[id];
	}
	std::sort(threats.begin(), threats.end(), [](const Threat& a, const Threat& b) { return a.eta < b.eta; });

	const auto angle = [](const Vec& a, const Vec& b) { return std::acos(std::clamp(dot(unit(a), unit(b)), -1., 1.)); };
	/** Seconds until a shot of this drone gets there, or -1, with the turn towards the meeting point first. That point goes into `ahead`. */
	const auto time = [&](const Shooter& s, const Threat& t, double limit, Vec* ahead = nullptr)
	{
		double turning = 0, flying = 0;
		for (int pass = 0; pass < 2; ++pass) // the turn moves the point, once more is close enough
		{
			flying = s.reach.meets(s.body->at, t.at + t.velocity * turning, t.velocity, limit - turning);
			if (flying < Rocket::FuseDelay) { return -1.; }
			const Vec way = t.at + t.velocity * (turning + flying) - s.body->at;
			if (ahead) { *ahead = way; }
			const double off = angle(s.body->velocity, way) - ShotCone;
			if (off > 0 && s.busy) { return -1.; }
			turning = std::max(off, 0.) / AimRate;
		}
		return turning + flying < limit ? turning + flying : -1.;
	};
	struct Shot { Vec at, velocity; int goal, shooter; };
	std::vector<Shot> fired;
	/** Fires, or turns to do so. */
	const auto use = [&](const Shooter& s, const Threat& t)
	{
		Vec way = t.at - s.body->at;
		time(s, t, t.eta, &way);
		if (angle(s.body->velocity, way) > ShotCone)
		{
			s.drone->order = { Role::Aim, -1, {}, unit(way) * DroneSpeed };
			s.drone->orderAge = 0;
			return;
		}
		++shots;
		doubled += coming[t.id]++ > 0;
		--s.drone->interceptors;
		s.drone->interceptorTimer = InterceptorPeriod;
		--stock;
		fired.push_back({ s.body->at, s.body->velocity, t.id, s.id });
	};
	if (missileDefense == MissileDefense::Nearest)
	{
		for (const Shooter& s : ready)
		{
			if (waiting.count(s.id)) { continue; }
			const Threat* best = nullptr;
			for (const Threat& t : threats)
			{
				if ((!best || length(t.at - s.body->at) < length(best->at - s.body->at)) && time(s, t, t.eta) >= 0) { best = &t; }
			}
			if (best) { use(s, *best); }
		}
	}
	else
	{
		// Whoever gets there first takes it.
		const auto send = [&](const Threat& t, bool second)
		{
			size_t best = ready.size();
			double soonest = t.eta;
			for (size_t i = 0; i < ready.size(); ++i)
			{
				const double needed = time(ready[i], t, soonest);
				if (needed >= 0)
				{
					best = i;
					soonest = needed;
				}
			}
			// A second one at once only if a miss would leave no time for it, going by how long the first shot takes.
			if (best == ready.size() || (second && t.eta > 2 * soonest + DecidePeriod)) { return; }
			use(ready[best], t);
			ready.erase(ready.begin() + best);
		};
		for (const Threat& t : threats)
		{
			if (!coming[t.id])
			{
				send(t, false);
				open -= coming[t.id] > 0;
			}
		}
		for (const Threat& t : threats)
		{
			if (stock <= open) { break; } // keep one for everybody first
			if (coming[t.id] == 1) { send(t, true); }
		}
	}
	for (const Shot& s : fired)
	{
		const entt::entity e = world->add(++lastId);
		world->all.emplace<Body>(e, s.at, s.velocity);
		world->all.emplace<Interceptor>(e, Rocket{ &Sidewinder9X }, s.goal, s.shooter);
		events.push_back({ Event::Fired, lastId });
	}
}

void Battle::chase(double seconds)
{
	std::vector<int> gone;
	for (const auto [e, id, b, i] : world->all.view<const Id, Body, Interceptor>().each())
	{
		const Body* target = world->get<Body>(i.goal);
		// Nothing left to hit, or it slipped past.
		if (!target || i.rocket.spent() || std::count(gone.begin(), gone.end(), i.goal))
		{
			gone.push_back(id.value);
			continue;
		}
		const auto track = missileRadar.tracks.find(i.goal);
		Vec at = target->at, velocity = target->velocity;
		const bool sees = length(at - b.at) < SmallSeekerRange && inSeeker(b.at, b.velocity, at, *i.rocket.type), told = track != missileRadar.tracks.end();
		if (!sees && told)
		{
			velocity = track->second.velocity;
			at = track->second.at + velocity * (DecidePeriod - decideTimer); // the radar picture is that old
		}
		const Vec from = b.at;
		i.rocket.fly(b.at, b.velocity, sees || told ? &at : nullptr, velocity, seconds, !sees && told);
		// Both move during the step, so look from the target.
		if (i.rocket.armed() && passes({}, from - target->at, b.at - target->at - target->velocity * seconds) < Rocket::Fuse)
		{
			gone.push_back(id.value);
			if (std::uniform_real_distribution<>(0, 1)(defenseRandom) < InterceptorChance)
			{
				if (!downed++) { firstDowned = length(target->at - ship.at); }
				gone.push_back(i.goal);
			}
		}
	}
	for (const int id : gone) { world->remove(id); }
}

/** `desired` turned aside by a manoeuvre. */
Vec swerved(const Vec& desired, double swerve, double around, double pace)
{
	const Vec ahead = unit(desired), side = unit(cross({ 0, 0, 1 }, ahead)), up = cross(ahead, side);
	return (ahead * std::cos(swerve) + (side * std::cos(around) + up * std::sin(around)) * std::sin(swerve)) * (length(desired) * pace);
}

void Battle::foresee(int id, Drone& d, const Body& b, const Vec& desired, double hard)
{
	constexpr double Step = .1;
	using Path = std::array<Vec, Drone::Ahead + 1>;
	// Everybody who could come near, where they say they will be, or where their flight bends to if they are not telling.
	std::vector<Path> others;
	for (const auto [e, other, body, drone] : world->all.view<const Id, const Body, const Drone>().each())
	{
		const Vec apart = body.at - b.at;
		if (other.value == id || drone.health <= 0 || dot(apart, apart) > Lookout * Lookout) { continue; }
		const Vec closing = body.velocity - b.velocity;
		const double t = std::clamp(-dot(apart, closing) / std::max(dot(closing, closing), 1.), 0., Drone::Ahead * Step);
		if (length(apart + closing * t) > Elbow + 70 * t * t) { continue; } // both turning as hard as they can
		Path& path = others.emplace_back();
		const double age = now - drone.planned;
		const bool told = drone.hostile == d.hostile && drone.planned >= 0 && age < .5;
		for (int k = 0; k <= Drone::Ahead; ++k)
		{
			const double ahead = k * Step, place = (ahead + age) / Step;
			const int from = std::min(int(place), Drone::Ahead - 1);
			path[k] = told ? drone.path[from] + (drone.path[from + 1] - drone.path[from]) * (place - from) : body.at + body.velocity * ahead + drone.pull * (.5 * ahead * ahead);
		}
	}

	struct Move { double swerve, around, pace, cost; };
	std::array<Move, 19> moves;
	int count = 0;
	moves[count++] = { 0, 0, 1, 0 };
	if (d.swerve > 0 || d.pace < 1) { moves[count++] = { d.swerve, d.around, d.pace, .1 + .2 * d.swerve }; } // stays with what it began
	moves[count++] = { 0, 0, .7, .25 };
	for (const double swerve : { .35, 1. })
	{
		for (int k = 0; k < 8; ++k) { moves[count++] = { swerve, k * .7853981633974483, 1, .1 + .3 * swerve }; }
	}
	PilotPolicy hand = d.hostile ? PilotPolicy{} : pilot;
	hand.audit = nullptr;
	double best = 1e9;
	Path flown;
	for (int m = 0; m < count; ++m)
	{
		const Move& move = moves[m];
		double cost = move.cost;
		if (cost >= best) { continue; }
		const Vec way = swerved(desired, move.swerve, move.around, move.pace);
		Vec at = b.at, velocity = b.velocity;
		Attitude attitude = b.attitude;
		flown[0] = at;
		std::array<double, 64> nearest;
		nearest.fill(Elbow);
		const std::size_t known = std::min(others.size(), nearest.size());
		for (int k = 1; k <= Drone::Ahead; ++k)
		{
			flyDrone(velocity, attitude, way, Step, true, m ? 1 : hard, hand);
			at = at + velocity * Step;
			flown[k] = at;
			for (std::size_t i = 0; i < known; ++i)
			{
				// The closest they come between the two steps.
				const Vec before = flown[k - 1] - others[i][k - 1], change = at - others[i][k] - before;
				const double t = std::clamp(-dot(before, change) / std::max(dot(change, change), 1e-9), 0., 1.);
				nearest[i] = std::min(nearest[i], length(before + change * t));
			}
			if (m && at.z < HardDeck) { cost += 1; }
			if (m && !returning(d) && (ship.envelope(at - ship.velocity * (k * Step)) < 1 || (duel && rival.envelope(at - rival.velocity * (k * Step)) < 1))) { cost += 1; }
		}
		for (std::size_t i = 0; i < known; ++i) { cost += 4 * (1 - nearest[i] / Elbow); }
		if (cost >= best) { continue; }
		best = cost;
		d.swerve = move.swerve;
		d.around = move.around;
		d.pace = move.pace;
		d.path = flown;
	}
	d.planned = now;
}

void Battle::fly(double seconds)
{
	std::vector<Contact> foes[2]; // of own drones, of hostile ones
	for (const auto [e, id, b, d] : world->all.view<const Id, const Body, const Drone>().each()) { foes[!d.hostile].push_back({ id.value, b.at, b.velocity }); }

	struct Fire { Vec at, velocity; Missile missile; };
	std::vector<Fire> fired;
	std::set<int> chased; // enemy drones an own missile is after. One at a time, the rest is for the guns
	for (const auto [e, m] : world->all.view<const Missile>().each())
	{
		if (!m.hostile) { chased.insert(m.goal); }
	}
	for (const auto [e, id, b, d, aim] : world->all.view<const Id, Body, Drone, Aim>().each())
	{
		if (d.health <= 0) { continue; }
		d.age += seconds;
		d.cooldown -= seconds;
		d.orderAge += seconds;
		d.breakTime -= seconds;
		d.missileTimer -= seconds;
		d.interceptorTimer -= seconds;
		d.burst -= seconds;
		d.gunTimer = std::max(d.gunTimer - seconds, -seconds);

		if (!based(d) || d.age > LaunchTime)
		{
			const Vec nose = length(b.attitude.nose) > .5 ? b.attitude.nose : b.velocity; // gun and camera are fixed to it, not set before the first step
			const int seen = cameras || d.cooldown <= 0 || d.burst > 0 ? inSights(b.at, nose, foes[d.hostile], aim.target) : -1;
			const int next = seen >= 0 ? seen : world->living(d.order.target) ? d.order.target : -1;
			if (next != aim.target && aim.tracker) { aim.tracker->reset(); }
			aim.target = next;
			const Drone* target = world->living(next);
			if (cameras && target)
			{
				if (!aim.tracker) { aim.tracker = std::make_unique<TargetTracker>(unsigned(id.value)); }
				const Vec there = world->get<Body>(next)->at;
				aim.tracker->advance(seconds, b.at, nose, there);
				// Aimed with what the filter believes, so a poor track misses.
				if (seen >= 0 && aim.tracker->tracking() && aim.tracker->unseen() <= .3) { trigger(id.value, d, b, aim.tracker->position(), aim.tracker->velocity(), false); }
			}
			else if (seen >= 0 && target)
			{
				if (d.cooldown <= 0) { aim.error = Vec{ roll(), roll(), roll() } * (BlindError * 1.7); } // evenly spread
				const Body& there = *world->get<Body>(next);
				trigger(id.value, d, b, there.at, there.velocity + aim.error, false);
			}

			// Those on a raid fire at the ship, all others at the drone they were told to fight.
			const int goal = !(d.hostile ? d.striker : raiding(d)) && world->living(d.order.target) ? d.order.target : -1;
			if (d.missiles > 0 && d.missileTimer <= 0 && ((goal >= 0 && (d.hostile || !chased.count(goal))) || (raiding(d) && !returning(d))))
			{
				const Ship& prey = base(!d.hostile);
				const Vec to = (goal >= 0 ? world->get<Body>(goal)->at : prey.place(d.mark)) - b.at;
				const double range = length(to);
				const Vec moving = goal >= 0 ? world->get<Body>(goal)->velocity : prey.velocity;
				if (range > 600 && range < d.launchRange && dot(unit(b.velocity), to) > .9 * range && Reach(b.at.z, length(b.velocity)).meets(b.at, b.at + to, moving) >= 0)
				{
					fired.push_back({ b.at + Vec{ 0, 0, -6 }, b.velocity, { {}, d.mark, goal, d.hostile, b.at + to } });
					if (!d.hostile && goal >= 0) { chased.insert(goal); }
					--d.missiles;
					d.missileTimer = 6;
				}
			}
		}
		Vec desired = wanted(id.value, d, b);
		// Pulls up in time, whatever it is after. shortcut: a fixed height above the sea, ask the terrain if fights go down into valleys.
		if (b.at.z + std::min(b.velocity.z, 0.) * 7 < HardDeck) { desired = unit({ desired.x, desired.y, std::max(desired.z, .4 * DroneSpeed) }) * DroneSpeed; }
		if (d.health <= 0) { continue; }
		// Hurries to its place in the formation, settles in gently.
		const bool raid = d.hostile ? d.striker : raiding(d), forming = based(d) && !raid && d.order.role == Role::Form;
		double hard = d.breakTime > 0 ? 1 : raid && d.order.role == Role::Form ? .7
			: effort(d.order.role) + (forming ? .5 * std::clamp((length(post(d) - b.at) - 150) / 500, 0., 1.) : 0);
		if (length(desired) > DroneSpeed) { desired = unit(desired) * DroneSpeed; }
		// Not while it is shot out, throws itself at a missile, or among the bays, which are closer together than this allows.
		if (d.age < LaunchTime || d.order.role == Role::Block || (returning(d) && length(b.at - base(d.hostile).at) < 900))
		{
			d.swerve = 0; d.pace = 1; d.planned = -1;
		}
		else if (d.planned < 0 || now - d.planned > (id.value % 2 ? .19 : .16)) // not everybody at once
		{
			foresee(id.value, d, b, desired, hard);
		}
		if (d.swerve > 0 || d.pace < 1) { desired = swerved(desired, d.swerve, d.around, d.pace); hard = 1; }
		if (based(d)) // the others come from where nobody asks about their tanks
		{
			const double share = length(desired) / DroneSpeed;
			d.fuel = std::max(0., d.fuel - share * share * seconds / Endurance);
			d.low |= d.fuel * Endurance < 20 + 1.3 * length(base(d.hostile).at - b.at) / DroneSpeed;
		}
		const Vec before = b.velocity;
		flyDrone(b.velocity, b.attitude, desired, seconds, !based(d) || d.age > EngineStart, hard, d.hostile ? PilotPolicy{} : pilot,
			!d.hostile && controlTrace && (controlTrace->slot < 0 || d.slot == controlTrace->slot) ? controlTrace : nullptr);
		b.at = b.at + b.velocity * seconds;
		d.pull = d.pull + ((b.velocity - before) * (1 / seconds) - d.pull) * std::min(1., seconds * 10);
	}
	for (Fire& f : fired)
	{
		const entt::entity e = world->add(++lastId);
		world->all.emplace<Body>(e, f.at, f.velocity);
		world->all.emplace<Missile>(e, f.missile);
		events.push_back({ Event::Fired, lastId });
	}
}

void Battle::trigger(int id, Drone& d, const Body& b, const Vec& target, const Vec& targetVelocity, bool hull)
{
	const Vec aim = leadShot(b.at, b.velocity, target, targetVelocity);
	if (dot(aim, b.attitude.nose) < GunSwing) { return; }
	if (d.cooldown <= 0)
	{
		d.burst = Burst;
		d.cooldown = Burst + BurstPause;
	}
	if (d.burst <= 0) { return; }
	for (; d.gunTimer <= 0; d.gunTimer += RoundPeriod)
	{
		const Vec off = unit(aim + Vec{ roll(), roll(), roll() } * Spread);
		rounds.push_back({ b.at, b.velocity + off * MuzzleSpeed, hull ? d.mark : Vec{}, hull, d.hostile, 0, id });
	}
}

void Battle::hit(double seconds)
{
	struct Mark { Vec at, before; Drone* drone; };
	std::vector<Mark> marks[2]; // for own rounds, for hostile ones
	for (const auto [e, b, d] : world->all.view<const Body, Drone>().each()) { marks[!d.hostile].push_back({ b.at, b.at - b.velocity * seconds, &d }); }
	std::erase_if(rounds, [&](Round& r)
	{
		const Vec from = r.at;
		flyRound(r, seconds);
		if (r.hull)
		{
			const Ship& prey = base(!r.hostile);
			if (passes(prey.place(r.spot), from, r.at) < 30 || (prey.shield && prey.envelope(r.at) < 1))
			{
				events.push_back({ Event::ShipHit, -1, r.at, RoundDamage, !r.hostile });
				return true;
			}
		}
		else
		{
			const double step = length(r.at - from) + 100;
			for (const Mark& m : marks[r.hostile])
			{
				// Both move during the step, so look from the target.
				if (std::abs(m.at.x - r.at.x) > step || std::abs(m.at.y - r.at.y) > step || m.drone->health <= 0 || passes({}, from - m.before, r.at - m.at) > RoundRadius) { continue; }
				if (++m.drone->hits >= HitsPerHealth)
				{
					m.drone->hits = 0;
					--m.drone->health;
					if (Drone* shooter = world->living(r.shooter)) { ++shooter->credit; }
				}
				return true;
			}
		}
		return r.age > RoundLife || r.at.z < 0;
	});
}

Vec Battle::wanted(int id, Drone& d, const Body& b)
{
	const Ship &own = base(d.hostile), &prey = base(!d.hostile);
	const double envelope = own.envelope(b.at);
	const auto towards = [&](const Vec& p) { return unit(p - b.at) * DroneSpeed; };
	// Pushes away from the hull, harder the deeper inside the envelope.
	const auto away = [&](const Ship& s) { return unit(b.at - s.at) * (std::clamp(1.25 - s.envelope(b.at), 0., 1.) * DroneSpeed * 3); };
	const Vec avoid = duel ? away(ship) + away(rival) : away(ship);
	if (d.hostile && ship.shield && ship.envelope(b.at) < 1)
	{
		d.health = 0;
		events.push_back({ Event::ShipHit, id, b.at, 3 });
		return b.velocity;
	}
	const bool homeward = returning(d);
	if (based(d) && d.age < LaunchTime) { return own.attitude.rotate({ DroneSpeed, 0, 0 }) + Vec{ 0, 0, -25 }; } // shot out below the wing, then full power
	if (d.order.role != Role::Form && !homeward)
	{
		Order order = d.order;
		double age = d.orderAge;
		const Aim& aim = *world->get<Aim>(id);
		if (order.role == Role::Engage && aim.target == order.target && aim.tracker && aim.tracker->tracking())
		{
			order.point = aim.tracker->position();
			order.pace = aim.tracker->velocity();
			age = 0;
		}
		Vec way = steer(order, b.at, age);
		if (order.speed > 0) { way = unit(way) * order.speed; }
		// Chased, half of them break hard into the attacker and half barrel roll.
		if (order.role == Role::Defend && id % 2) { way = corkscrew(way, d.age * 2.5, .8); }
		return way + (order.role == Role::Block ? Vec{} : avoid);
	}
	if (raiding(d) && !homeward)
	{
		const Vec spot = prey.place(d.mark);
		const double range = length(spot - b.at);
		if (d.breakTime <= 0 && range < 240)
		{
			d.breakTime = 4.5 + 1.5 * roll();
			d.breakPoint = unit({ roll(), roll(), .35 + .25 * roll() }) * 2200;
		}
		if (d.breakTime > 0) { return towards(prey.at + d.breakPoint) + avoid; }
		if (range < HullRange) { trigger(id, d, b, spot, prey.velocity, true); }
		// Runs in on a loose spiral, straight only for the last stretch.
		return (range > 700 && range < 5000 ? corkscrew(towards(spot), d.age * .7 + id, .1) : towards(spot)) + avoid;
	}
	const auto join = [&](const Vec& p)
	{
		const double gap = length(p - b.at);
		return own.velocity + unit(p - b.at) * std::min(gap * .8, std::sqrt(Joining * gap));
	};
	if (homeward)
	{
		const Vec bay = own.place(d.spot) + Vec{ 0, 0, -12 };
		if (length(b.at - bay) < 25)
		{
			events.push_back({ Event::Landed, id, {}, 0, d.hostile });
			return b.velocity;
		}
		// Line up below the ship first, then rise into the bay.
		return join(bay - Vec{ 0, 0, std::clamp(std::hypot(b.at.x - bay.x, b.at.y - bay.y) - 15, 0., 200.) });
	}
	return join(post(d)) + avoid * (envelope < 1.05 ? 1 : 0);
}

void Battle::home(double seconds)
{
	std::vector<int> gone;
	for (const auto [e, id, b, m] : world->all.view<const Id, Body, Missile>().each())
	{
		Drone* drone = world->living(m.goal);
		const Body* chased = drone ? world->get<Body>(m.goal) : nullptr;
		const bool atShip = m.goal < 0, homing = atShip || drone;
		const Ship& prey = base(!m.hostile);
		const Vec point = atShip ? prey.place(m.spot) : chased ? chased->at : Vec{};
		const Vec moving = atShip ? prey.velocity : chased ? chased->velocity : Vec{};
		if (homing) { m.ahead = point + moving * std::min(length(point - b.at) / length(b.velocity), 3.); }
		const Vec from = b.at;
		m.rocket.fly(b.at, b.velocity, homing ? &point : nullptr, moving, seconds);
		// The whole step counts, a fast missile must not jump over its goal.
		bool done = m.rocket.spent() || b.at.z < 0;
		if (atShip)
		{
			for (const auto [f, body, d] : world->all.view<const Body, Drone>().each())
			{
				if (d.hostile != m.hostile && d.health > 0 && passes(body.at, from, b.at) < BlockRadius)
				{
					d.health = 0;
					blocked += m.hostile;
					gone.push_back(id.value);
					break;
				}
			}
			if (!gone.empty() && gone.back() == id.value) { continue; }
		}
		bool reached = false;
		if (homing && (atShip || m.rocket.armed()) && passes(point, from, b.at) < (atShip ? ShipFuse : Rocket::Fuse)) // the hull sets it off by itself
		{
			if (atShip) { events.push_back({ Event::ShipHit, id.value, b.at, 2, !m.hostile }); }
			else { drone->health -= 2; } // of 3, so a fresh drone limps home
			reached = done = true;
		}
		expired += done && atShip && !reached && m.hostile;
		if (done) { gone.push_back(id.value); }
	}
	for (const int id : gone) { world->remove(id); }
}

void Battle::defend(double seconds)
{
	gunTimer -= seconds;
	if (gunTimer > 0 || !ship.guns) { return; }
	int nearest = -1;
	double best = ShipGunRange;
	for (const auto [e, id, b, m] : world->all.view<const Id, const Body, const Missile>().each())
	{
		const double range = length(b.at - ship.at);
		if (m.goal < 0 && range < best)
		{
			nearest = id.value;
			best = range;
		}
	}
	if (nearest < 0) { return; }
	gunTimer = ShipGunPeriod;
	events.push_back({ Event::Defended, nearest, body(nearest)->at });
	if (roll() < 2 * ShipGunChance - 1)
	{
		++intercepted;
		world->remove(nearest);
	}
}
}
