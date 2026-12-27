#include "Battle.h"

#include "TargetTracker.h"

#include <algorithm>
#include <entt.hpp>
#include <unordered_map>
#if defined(WITH_ENGINE) && WITH_ENGINE
#include "ProfilingDebugging/CpuProfilerTrace.h"
#define SKY_ZONE(Name) TRACE_CPUPROFILER_EVENT_SCOPE(Name)
#else
#define SKY_ZONE(Name) ((void)0)
#endif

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
	struct Sweep
	{
		Vec from, to;
		double left, right;
		bool measurable, obstacle;
		double gap = FlightSafety::Margin;
	};
	std::vector<Sweep> sweeps;
	std::vector<std::array<Vec, Drone::Ahead + 1>> predicted;
	std::vector<double> gaps;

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

Vec Ship::envelopePoint(Vec world, double ahead) const
{
	const Quat frame = ahead == 0. ? attitude : turned(attitude,rates,ahead);
	const Vec v = frame.unrotate(world - at - velocity*ahead) - EnvelopeCentre;
	return { v.x / Envelope.x, v.y / Envelope.y, v.z / Envelope.z };
}

double Ship::envelope(const Vec& world) const { return length(envelopePoint(world)); }

double Ship::sweptEnvelope(Vec from, Vec to) const
{
	return closestDuring(envelopePoint(from),envelopePoint(to));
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
	commander.detachPlanner();
	hierarchy.reset();
	team.link = {};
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
		battle.commander.detachPlanner();
		battle.hierarchy.reset();
		battle.team.link = {};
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

void Battle::useFleet(const FleetPolicy& weights, bool silent)
{
	const auto selected = weights;
	useJointStack();
	commander.policy = selected.command;
	team.link.enabled = true;
	team.link.silent = silent;
	team.link.weights = selected;
}

void Battle::useFleet(bool silent)
{
	static const FleetPolicy trained = []
	{
		static constexpr double data[] = {
#include "../../Tests/policies/fleet/fleet.txt"
		};
		static_assert(std::size(data) == FleetPolicy::Size);
		FleetPolicy result;
		size_t i = 0;
		result.visit([&](auto& row) { for (double& x : row) { x = data[i++]; } });
		return result;
	}();
	useFleet(trained, silent);
}

void Battle::useHierarchy(const FleetModel* model, bool silent)
{
	auto next = std::make_unique<Hierarchy>();
	if (model) { next->model = *model; }
	useFleet(silent);
	if (!model) { next->model.warm(team, *pilot.network); }
	// Launch priors are the same built-in fleet snapshot during training and play.
	next->model.messages.launch = team.link.weights.launch;
	hierarchy = std::move(next);
	hierarchy->hasRival = duel;
	team.link.weights = hierarchy->model.messages;
	team.net = &hierarchy->model.worker;
	pilot.network = &hierarchy->model.motor;
	commander.planner = hierarchy.get();
}

void Battle::navigate(double seconds, int stock, int pending, double hull, double helm)
{
	if (!hierarchy) { return; }
	hierarchy->observe(seconds, count(false), stock, pending, int(radar.tracks.size()),
		int(missileRadar.tracks.size()), hull, ship.velocity, duel ? rival.at - ship.at : Vec{}, ship.at.z, helm);
}

int Battle::dispatch(double seconds, int stock, int pending, double hull)
{
	if ((!duel && !hierarchy) || !team.link.enabled) { return 0; }
	if (hierarchy) { return hierarchy->launch(team.link, seconds, count(false), stock, pending, int(radar.tracks.size()), hull); }
	return team.link.dispatch(seconds, count(false), stock, pending, int(radar.tracks.size()), hull);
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
	if (hierarchy) { hierarchy->hasRival = true; }
	rival = enemy;
	brains[1] = Tactics(true);
}

bool Battle::raiding(const Drone& d) const { return d.hostile ? d.striker || !duel : commander.assigned(d.wing()) == Mission::Strike; }

bool Battle::returning(const Drone& d) const
{
	return based(d) && (d.low || d.order.role == Role::Retire || (raiding(d) && d.health <= 1) || (!d.hostile && commander.assigned(d.wing()) == Mission::Return));
}

int Battle::launch(int slot, const Vec& from, const Vec& bay, bool hostile, bool striker)
{
	Drone d;
	if (hierarchy) { d.airframe = safety.make(slot + (hostile ? Formation : 0)); }
	d.hostile = hostile;
	d.striker = striker;
	d.slot = slot;
	d.spot = bay;
	d.missiles = hostile && !striker ? 1 : 2;
	d.missileTimer = 1.5 + 1.5 * roll();
	d.launchRange = LaunchNear + (LaunchFar - LaunchNear) * (.5 + .5 * roll());
	d.mark = hullSpot(roll());
	// The first of a new wing takes over from one that flew under this number before.
	if (!hostile && hierarchy)
	{
		hierarchy->regroup = true;
		d.consent = 0;
	}
	else if (!hostile && slot % 8 == 0) { commander.order(d.wing(), Mission::Auto); }
	const Ship& home = base(hostile);
	const entt::entity e = world->add(++lastId);
	world->all.emplace<Body>(e, from, home.velocity + home.attitude.rotate({ 100, 0, 0 }) + Vec{ 0, 0, -6 });
	world->all.emplace<Drone>(e, d);
	world->all.emplace<Aim>(e);
	return lastId;
}

void Battle::placeForLesson(int id, Vec at, Vec velocity, Vec nose)
{
	if (!lesson) { return; }
	auto* b = world->get<Body>(id);
	auto* d = world->get<Drone>(id);
	if (!d || !b || d->hostile) { return; }
	d->age = LaunchTime + .1;
	d->clearOfBay = true;
	b->at = at; b->velocity = velocity;
	b->attitude = {};
	b->attitude.nose = normalizedAxis(nose, {1,0,0});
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
	if (hierarchy)
	{
		hierarchy->previous.erase(wing);
		commander.clearAdvice(wing);
		hierarchy->regroup = true;
		for (auto [e, id, d] : world->all.view<const Id, Drone>().each())
		{
			if (!d.hostile && d.wing() == wing) { team.forget(id.value); d.consentUntil = 0; }
		}
	}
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
	// Leave vertical room for a fixed-wing drone to settle at a rotating station.
	const double height = hierarchy && !d.hostile ? 290. : 210.;
	return base(d.hostile).place({ 80. - row * 90 - column * 50, (d.slot % 2 ? 1 : -1) * (220. + column * 110), height + row % 3 * 50 });
}

void Battle::advance(double seconds)
{
	SKY_ZONE(SkyCarrier_Simulation);
	events.clear();
	if (!std::isfinite(seconds) || seconds <= 0.) { return; }
	if (!hierarchy) { stepWorld(seconds); return; }
	// Carry fractional frames. The lab and Unreal share the same physics clock.
	constexpr double tick = 1./60.;
	residual += seconds;
	while (residual + 1.e-10 >= tick)
	{
		stepWorld(tick);
		residual -= tick;
	}
}

void Battle::stepWorld(double seconds)
{
	const size_t firstEvent = events.size();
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
	if (hierarchy) { auditFlight(seconds); }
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
	for (size_t i = firstEvent; i < events.size(); ++i)
	{
		const Event& event = events[i];
		if (event.kind == Event::Landed) { gone.push_back(event.id); }
	}
	for (const int id : gone)
	{
		if (hierarchy)
		{
			const Drone* d = drone(id);
			if (d && !d->hostile) { hierarchy->regroup = true; }
		}
		world->remove(id);
	}
}

void Battle::regroup()
{
	// Logical wings can change size. Physical bay slots and player-controlled wings stay put.
	constexpr int lanes = Formation / 8;
	std::array<int, lanes> fixed{};
	std::vector<std::pair<int, Drone*>> free;
	for (auto [e, id, d] : world->all.view<const Id, Drone>().each())
	{
		if (d.hostile) { continue; }
		if (commander.mission(d.wing()) != Mission::Auto ||
			(d.assignedWing >= 0 && commander.assigned(d.wing()) == Mission::Return))
		{
			d.assignedWing = d.wing();
			++fixed[d.wing()];
		}
		else { free.emplace_back(id.value, &d); }
	}
	std::vector<int> open;
	for (int i = 0; i < lanes; ++i)
	{
		if (!fixed[i] && commander.mission(i) == Mission::Auto)
		{
			open.push_back(i);
			if (commander.assigned(i) == Mission::Return)
			{
				commander.clearAdvice(i);
				hierarchy->previous.erase(i);
			}
		}
	}
	hierarchy->regroup = false;
	if (open.empty()) { return; }
	std::sort(free.begin(), free.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
	const size_t width = std::max(size_t(hierarchy->groupSize), (free.size() + open.size() - 1) / open.size());
	for (size_t i = 0; i < free.size(); ++i)
	{
		Drone& d = *free[i].second;
		const int next = open[i / width];
		if (d.assignedWing != next)
		{
			team.forget(free[i].first);
			d.consentUntil = 0;
			d.assignedWing = next;
		}
	}
}

void Battle::decide()
{
	SKY_ZONE(SkyCarrier_Decision);
	if (hierarchy && hierarchy->regroup) { regroup(); }
	std::vector<Pilot> pilots[2];
	std::vector<Contact> contacts[2];
	for (const auto [e, id, b, d] : world->all.view<const Id, const Body, const Drone>().each())
	{
		pilots[d.hostile].push_back({ id.value, b.at, b.velocity, d.health, (!based(d) || d.age > LaunchTime) && (hierarchy || !d.guard()) && !d.striker && !d.low, d.wing(), nullptr, 1, d.fuel });
		if (hierarchy && !d.hostile)
		{
			Pilot& p = pilots[0].back();
			p.station = post(d);
			p.joining = hierarchy->formationWorkers;
			const Vec air = b.velocity - safety.flow(b.at,now);
			const double forward = dot(air,b.attitude.nose);
			const double alpha = std::atan2(-dot(air,b.attitude.wing),std::max(1.,forward));
			p.flightState = {float(std::clamp((b.at.z - safety.floorAt(b.at))/500.,-2.,2.)),
				float(length(air)/DroneSpeed),float(alpha/d.airframe.stall),float(b.attitude.yaw),
				float(d.swerve),float(1.-d.pace),float(d.unsafePlan),float(d.airframe.mass/4200.-1.)};
		}
		contacts[!d.hostile].push_back({ id.value, b.at, b.velocity });
	}
	// Own drones hear of the enemy from the ship's radar and aim with their own cameras. The attackers simply know.
	radar.scan(now, ship.at, contacts[0], random);
	contacts[0].clear();
	for (const auto& [id, track] : radar.tracks) { contacts[0].push_back({ id, track.at, track.velocity }); }
	if (observationFilter) { observationFilter->apply(contacts[0]); }
	commander.direct(now, ship.at, pilots[0], contacts[0]);
	if (hierarchy)
	{
		for (const Pilot& p : pilots[0])
		{
			Drone& d = *world->get<Drone>(p.id);
			const Mission task = commander.assigned(p.wing);
			if (d.objective != task)
			{
				team.forget(p.id);
				d.objective = task;
				d.consentUntil = 0;
				d.consent = 0;
			}
		}
	}
	for (int side = 0; side < 2; ++side)
	{
		auto orders = brains[side].decide(now, base(side == 1).at, pilots[side], contacts[side]);
		if (side == 0)
		{
			SKY_ZONE(SkyCarrier_WorkersAndMessages);
			team.direct(now, ship.at, pilots[0], contacts[0], orders, random);
		}
		if (!side && hierarchy)
		{
			for (const Pilot& p : pilots[0])
			{
				Drone& d = *world->get<Drone>(p.id);
				const Mission task = d.objective;
				if (task == Mission::Reserve || task == Mission::Defense || task == Mission::Return || d.low)
				{
					orders[p.id] = {};
					d.consent = 0;
					d.consentUntil = 0;
				}
				else if (d.age >= LaunchTime && (now >= d.consentUntil || d.order.target != orders[p.id].target))
				{
					const bool active = !returning(d) && d.health > 1 &&
						(task == Mission::Strike || world->living(orders[p.id].target) != nullptr);
					d.consent = hierarchy->consent(task, p, orders[p.id], d.missiles,
						active && (d.burst > 0 || d.cooldown <= 0), active && d.missiles > 0 && d.missileTimer <= 0);
					d.consentUntil = now + Team::Period;
				}
			}
		}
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
			if (d.hostile || d.age <= LaunchTime || fighting || commander.assigned(d.wing()) == Mission::Return || raiding(d) || sent.count(id.value)) { continue; }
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
		if (d.hostile || d.health <= 0 || d.age <= LaunchTime || d.interceptors <= 0 || commander.assigned(d.wing()) == Mission::Return) { continue; }
		if (hierarchy && (d.low || commander.assigned(d.wing()) == Mission::Reserve || raiding(d))) { continue; }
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
			bool dedicated = false;
			for (size_t i = 0; i < ready.size(); ++i)
			{
				const bool assigned = hierarchy && commander.assigned(ready[i].drone->wing()) == Mission::Defense;
				if (dedicated && !assigned) { continue; }
				const double needed = time(ready[i], t, assigned && !dedicated ? t.eta : soonest);
				if (needed >= 0)
				{
					dedicated = assigned;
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

void Battle::integrate(Vec& at, Vec& velocity, Attitude& attitude, const Drone& d,
	Vec desired, double dt, double hard, ControlTrace* trace, bool preview, double offset)
{
	PilotPolicy hand = d.hostile ? PilotPolicy{} : pilot;
	if (preview) { hand.audit = nullptr; }
	const bool powered = !based(d) || d.age > EngineStart;
	if (hierarchy && safety.rigid)
	{
		flyRigid(at,velocity,attitude,d.airframe,safety,now + (preview ? offset : -dt),
			desired,dt,hard,powered,hand,preview ? nullptr : trace,
			!preview && d.measurable ? &safety.costs : nullptr);
	}
	else
	{
		flyDrone(velocity,attitude,desired,dt,powered,hard,hand,preview ? nullptr : trace);
		at = at + velocity * dt;
	}
}

void Battle::auditFlight(double seconds)
{
	SKY_ZONE(SkyCarrier_SeparationAudit);
	auto& costs = safety.costs;
	auto& sweeps = world->sweeps;
	sweeps.clear();
	for (const auto [e,b,d] : world->all.view<const Body, const Drone>().each())
	{
		const bool obstacle = d.age > LaunchTime && d.health > 0;
		if (!d.measurable && !obstacle) { continue; }
		sweeps.push_back({d.previousAt,b.at,std::min(d.previousAt.x,b.at.x),std::max(d.previousAt.x,b.at.x),
			d.measurable,obstacle});
	}
	// Sweep the full displacement, so a fast crossing cannot slip between ticks.
	std::sort(sweeps.begin(),sweeps.end(),[](const auto& a,const auto& b){ return a.left < b.left; });
	for (size_t i = 0; i < sweeps.size(); ++i)
	{
		auto& a = sweeps[i];
		for (size_t j = i+1; j < sweeps.size(); ++j)
		{
			auto& b = sweeps[j];
			if (b.left > a.right + FlightSafety::Margin) { break; }
			if (!(a.measurable && b.obstacle) && !(b.measurable && a.obstacle)) { continue; }
			const Vec start = a.from-b.from, finish = a.to-b.to;
			const auto outside = [](double u,double v)
			{
				return std::min(u,v) > FlightSafety::Margin || std::max(u,v) < -FlightSafety::Margin;
			};
			if (outside(start.y,finish.y) || outside(start.z,finish.z)) { continue; }
			const double gap = closestDuring(start,finish);
			if (b.obstacle) { a.gap = std::min(a.gap,gap); }
			if (a.obstacle) { b.gap = std::min(b.gap,gap); }
		}
		if (!a.measurable) { continue; }
		const double distance = a.gap;
		const double clearance = a.to.z - safety.floorAt(a.to);
		const double hull = std::min(ship.sweptEnvelope(a.from,a.to), duel ? rival.sweptEnvelope(a.from,a.to) : 10.);
		costs.hullContact += seconds * (hull < 1.);
		const double danger = std::max({1. - distance / FlightSafety::Margin, 1. - clearance / 100., 1. - hull});
		costs.proximity += seconds * std::clamp(danger,0.,1.);
		costs.overlap += seconds * (distance < FlightSafety::HullWidth);
		costs.terrain += seconds * (clearance < 0);
		costs.exposure += seconds;
	}
}

void Battle::foresee(int id, Drone& d, const Body& b, const Vec& desired, double hard, double elapsed)
{
	SKY_ZONE(SkyCarrier_PathPrediction);
	constexpr double Step = .1;
	using Path = std::array<Vec, Drone::Ahead + 1>;
	// Everybody who could come near, where they say they will be, or where their flight bends to if they are not telling.
	auto& others = world->predicted;
	others.clear();
	for (const auto [e, other, body, drone] : world->all.view<const Id, const Body, const Drone>().each())
	{
		const Vec apart = body.at - b.at;
		if (other.value == id || drone.health <= 0) { continue; }
		const Vec closing = body.velocity - b.velocity;
		constexpr double horizon = Drone::Ahead * Step;
		const double t = std::clamp(-dot(apart, closing) / std::max(dot(closing, closing), 1.), 0., horizon);
		const double buffer = hierarchy ? FlightSafety::Margin : Elbow;
		// Curved paths can approach after the instant of closest straight-line travel.
		// Use the whole prediction horizon for the maneuver allowance in hierarchy mode.
		const double allowance = hierarchy ? horizon : t;
		if ((!hierarchy && dot(apart,apart) > Lookout*Lookout) ||
			length(apart + closing * t) > buffer + 70 * allowance * allowance) { continue; }
		Path& path = others.emplace_back();
		const double age = now - drone.planned;
		const bool told = drone.hostile == d.hostile && drone.planned >= 0 && age < .5;
		const auto sharedPosition = [&](double time)
		{
			const double place = time/Step;
			const int from = std::clamp(int(place),0,Drone::Ahead-1);
			return drone.path[from] + (drone.path[from+1]-drone.path[from])*(place-from);
		};
		// Anchor stale plans at the observed position. Continue the final segment
		// briefly instead of jumping to an unrelated estimate at the plan boundary.
		const Vec offset = hierarchy && told ? body.at-sharedPosition(age) : Vec{};
		for (int k = 0; k <= Drone::Ahead; ++k)
		{
			const double ahead = k * Step;
			path[k] = told && (hierarchy || ahead+age <= horizon) ? sharedPosition(ahead+age) + offset
				: body.at + body.velocity * ahead + drone.pull * (.5 * ahead * ahead);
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
	double best = 1e9;
	PathRisk safest{1e9,1e9,1e9};
	const bool constrained = hierarchy != nullptr;
	const bool homeward = returning(d);
	auto& nearest = world->gaps;
	nearest.resize(others.size());
	unsigned requestedRisks = 0;
	Path flown;
	for (int m = 0; m < count; ++m)
	{
		const Move& move = moves[m];
		double cost = move.cost;
		if (!constrained && cost >= best) { continue; }
		if (constrained && safest.breach == 0 && safest.barrier == 0 && cost >= safest.deviation) { continue; }
		PathRisk risk{0,0,move.cost};
		const Vec way = swerved(desired, move.swerve, move.around, move.pace);
		Vec at = b.at, velocity = b.velocity;
		Attitude attitude = b.attitude;
		flown[0] = at;
		std::fill(nearest.begin(),nearest.end(),Elbow);
		const std::size_t known = others.size();
		double floor = constrained ? safety.floorAt(at) : HardDeck;
		bool dominated = false;
		for (int k = 1; k <= Drone::Ahead; ++k)
		{
			integrate(at,velocity,attitude,d,way,Step,m ? 1 : hard,nullptr,true,(k-1)*Step-elapsed);
			if (constrained && !std::isfinite(dot(at,at) + dot(velocity,velocity)))
			{
				risk.reasons |= PathRisk::Invalid;
				dominated = true;
				break;
			}
			flown[k] = at;
			for (std::size_t i = 0; i < known; ++i)
			{
				// The closest they come between the two steps.
				const Vec before = flown[k - 1] - others[i][k - 1], change = at - others[i][k] - before;
				const double t = std::clamp(-dot(before, change) / std::max(dot(change, change), 1e-9), 0., 1.);
				const double gap = length(before + change * t);
				nearest[i] = std::min(nearest[i], gap);
				if (constrained) { risk.constrain(length(before),length(before+change),gap,FlightSafety::Margin,PathRisk::Peer); }
			}
			if (constrained)
			{
				const double nextFloor = safety.floorAt(at);
				const double from = flown[k-1].z - floor + 100., to = at.z - nextFloor + 100.;
				risk.constrain(from,to,std::min(from,to),100.,PathRisk::Floor);
				floor = nextFloor;
				const auto avoidShip = [&](const Ship& carrier)
				{
					const Vec p = carrier.envelopePoint(flown[k-1],(k-1)*Step);
					const Vec q = carrier.envelopePoint(at,k*Step);
					risk.constrain(length(p),length(q),closestDuring(p,q),1.05,PathRisk::Carrier);
				};
				if (!homeward || d.hostile) { avoidShip(ship); }
				if (duel && (!homeward || !d.hostile)) { avoidShip(rival); }
				// All three risk terms are monotone, so a losing prefix cannot recover.
				if (!risk.better(safest)) { dominated = true; break; }
			}
			else
			{
				if (m && at.z < HardDeck) { cost += 1; }
				if (m && !homeward && (ship.envelope(at - ship.velocity * (k * Step)) < 1 || (duel && rival.envelope(at - rival.velocity * (k * Step)) < 1))) { cost += 1; }
			}
		}
		if (m == 0) { requestedRisks = risk.reasons; }
		if (dominated) { continue; }
		for (std::size_t i = 0; i < known; ++i) { cost += 4 * (1 - nearest[i] / Elbow); }
		if (constrained ? !risk.better(safest) : cost >= best) { continue; }
		safest = risk;
		best = cost;
		d.swerve = move.swerve;
		d.around = move.around;
		d.pace = move.pace;
		d.path = flown;
		if (constrained && safest.breach == 0 && safest.barrier == 0 && safest.deviation == 0) { break; }
	}
	if (constrained && !d.hostile)
	{
		d.unsafePlan = safest.breach > 0 || safest.barrier > 0;
		++safety.costs.plans;
		safety.costs.peerRisk += (requestedRisks & PathRisk::Peer) != 0;
		safety.costs.floorRisk += (requestedRisks & PathRisk::Floor) != 0;
		safety.costs.shipRisk += (requestedRisks & PathRisk::Carrier) != 0;
		safety.costs.invalidPath += (requestedRisks & PathRisk::Invalid) != 0;
		safety.costs.infeasible += d.unsafePlan;
		safety.costs.corrections += safest.breach != 1e9 && (d.swerve > 0 || d.pace < 1);
	}
	if (constrained && safest.breach == 1e9)
	{
		d.planned = -1;
		d.swerve = 0;
		d.pace = 1;
		return;
	}
	d.planned = now;
}

void Battle::fly(double seconds)
{
	SKY_ZONE(SkyCarrier_Flight);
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
		d.previousAt = b.at;
		d.measurable = false;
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
			int seen = cameras || d.cooldown <= 0 || d.burst > 0 ? inSights(b.at, nose, foes[d.hostile], aim.target) : -1;
			if (hierarchy && !d.hostile && seen != d.order.target) { seen = -1; }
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
			if ((d.consent & 2) && d.missiles > 0 && d.missileTimer <= 0 && ((goal >= 0 && (d.hostile || !chased.count(goal))) || (raiding(d) && !returning(d))))
			{
				const Ship& prey = base(!d.hostile);
				const Vec to = (goal >= 0 ? world->get<Body>(goal)->at : prey.place(d.mark)) - b.at;
				const double range = length(to);
				const Vec moving = goal >= 0 ? world->get<Body>(goal)->velocity : prey.velocity;
				if (range > 600 && range < d.launchRange && dot(unit(b.velocity), to) > .9 * range &&
					Reach(b.at.z, length(b.velocity)).meets(b.at, b.at + to, moving) >= 0 &&
					clearGameShot(id.value,d,b.at,b.at+to))
				{
					fired.push_back({ b.at + Vec{ 0, 0, -6 }, b.velocity, { {}, d.mark, goal, d.hostile, b.at + to } });
					if (!d.hostile && goal >= 0) { chased.insert(goal); }
					--d.missiles;
					d.missileTimer = 6;
				}
			}
		}
		Vec desired = wanted(id.value, d, b);
		if (lesson && !d.hostile) { desired = lesson->target(d.slot,now,b.at,desired); }
		const Vec requested = desired;
		// Start recovery at the edge of the same 100 m buffer scored by auditFlight.
		const double deck = hierarchy ? std::max({safety.floorAt(b.at), safety.floorAt(b.at+b.velocity),
			safety.floorAt(b.at+b.velocity*2.)}) : HardDeck;
		const double clearance = b.at.z + std::min(b.velocity.z, 0.) * 7 - deck;
		const double recovery = hierarchy ? std::clamp(1. - clearance/100., 0., 1.) : double(clearance < 0.);
		if (recovery > 0.)
		{
			const Vec climb = unit({desired.x, desired.y, std::max(desired.z,.4*DroneSpeed)}) * DroneSpeed;
			desired = desired*(1.-recovery) + climb*recovery;
		}
		if (d.health <= 0) { continue; }
		// Hurries to its place in the formation, settles in gently.
		const bool raid = d.hostile ? d.striker : raiding(d), forming = based(d) && !raid && d.order.role == Role::Form;
		double hard = d.breakTime > 0 ? 1 : raid && d.order.role == Role::Form ? .7
			: effort(d.order.role) + (forming ? .5 * std::clamp((length(post(d) - b.at) - 150) / 500, 0., 1.) : 0);
		if (hierarchy) { hard = std::max(hard,recovery); }
		if (length(desired) > DroneSpeed) { desired = unit(desired) * DroneSpeed; }
		// Not while it is shot out, throws itself at a missile, or among the bays, which are closer together than this allows.
		// Latch the first exit so that re-entering the hull always counts. Bound the egress grace period.
		if (hierarchy && !d.hostile && !d.clearOfBay && d.age >= LaunchTime)
		{
			d.clearOfBay = ship.envelope(b.at) >= 1.05 || d.age >= 3.;
		}
		if (d.age < LaunchTime || (hierarchy && !d.hostile && !d.clearOfBay) || d.order.role == Role::Block || (returning(d) && length(b.at - base(d.hostile).at) < 900))
		{
			d.swerve = 0; d.pace = 1; d.planned = -1; d.unsafePlan = false;
		}
		else if (d.planned < 0 || now - d.planned > (id.value % 2 ? .19 : .16)) // not everybody at once
		{
			foresee(id.value, d, b, desired, hard, seconds);
		}
		if (d.swerve > 0 || d.pace < 1) { desired = swerved(desired, d.swerve, d.around, d.pace); hard = 1; }
		if (based(d)) // the others come from where nobody asks about their tanks
		{
			const double share = length(desired) / DroneSpeed;
			d.fuel = std::max(0., d.fuel - share * share * seconds / Endurance);
			d.low |= d.fuel * Endurance < 20 + 1.3 * length(base(d.hostile).at - b.at) / DroneSpeed;
		}
		const Vec before = b.velocity;
		const double correctedBefore = safety.costs.intervention;
		d.measurable = hierarchy && !d.hostile && d.clearOfBay &&
			!(returning(d) && length(b.at-ship.at) < 900.);
		if (d.measurable)
		{
			safety.costs.intervention += seconds * std::min(1.,length(desired-requested) / DroneSpeed);
			safety.costs.tracking += seconds * length(requested - b.velocity);
		}
		integrate(b.at,b.velocity,b.attitude,d,desired,seconds,hard,
			!d.hostile && controlTrace && (controlTrace->slot < 0 || d.slot == controlTrace->slot) ? controlTrace : nullptr,false);
		if (d.measurable) { safety.costs.intervention = std::min(safety.costs.intervention, correctedBefore + seconds); }
		if (hierarchy && !std::isfinite(dot(b.at,b.at) + dot(b.velocity,b.velocity) +
			dot(b.attitude.nose,b.attitude.nose) + dot(b.attitude.wing,b.attitude.wing)))
		{
			++safety.costs.invalid;
			b.at = d.previousAt;
			b.velocity = before;
			b.attitude = {};
			b.attitude.nose = normalizedAxis(before,{1,0,0});
			d.planned = -1;
			if (d.measurable) { safety.costs.intervention = correctedBefore + seconds; }
		}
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

// Conservative line-of-sight veto against our own game actors, evaluated again at release.
bool Battle::clearGameShot(int id, const Drone& d, Vec from, Vec to)
{
	if (!hierarchy || d.hostile) { return true; }
	if (!d.clearOfBay || d.health <= 1 || d.low || returning(d) || d.order.role == Role::Block || d.unsafePlan)
	{
		++safety.costs.heldState;
		++safety.costs.heldFire;
		return false;
	}
	if (ship.sweptEnvelope(from,to) <= 1.)
	{
		++safety.costs.heldShip;
		++safety.costs.heldFire;
		return false;
	}
	for (const auto [e, other, body, mate] : world->all.view<const Id, const Body, const Drone>().each())
	{
		if (other.value == id || mate.hostile || mate.health <= 0) { continue; }
		if (closestDuring(from-body.at,to-body.at) < FlightSafety::HullWidth)
		{
			++safety.costs.heldPeer;
			++safety.costs.heldFire;
			return false;
		}
	}
	return true;
}

void Battle::trigger(int id, Drone& d, const Body& b, const Vec& target, const Vec& targetVelocity, bool hull)
{
	if (!(d.consent & 1)) { return; }
	const Vec aim = leadShot(b.at, b.velocity, target, targetVelocity);
	if (dot(aim, b.attitude.nose) < GunSwing || !clearGameShot(id,d,b.at,b.at+aim*length(target-b.at))) { return; }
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
	if (hierarchy && !d.hostile && d.order.role == Role::Form)
	{
		const Vec station = post(d);
		Vec relative = (join(station + d.order.stationOffset) - own.velocity) * d.order.joinGain;
		if (d.order.speed > 0) { relative = relative * (d.order.speed / DroneSpeed); }
		return own.velocityAt(station) + relative + avoid * (envelope < 1.05 ? 1 : 0);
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
