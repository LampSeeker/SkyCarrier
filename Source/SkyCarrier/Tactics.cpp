#include "Tactics.h"

#include <algorithm>

namespace flight
{
namespace
{
Vec unit(const Vec& v)
{
	const double l = length(v);
	return l > 1e-6 ? v * (1 / l) : Vec{ 1, 0, 0 };
}

// 1 when flying straight at the point.
double facing(const Vec& at, const Vec& velocity, const Vec& point) { return dot(unit(velocity), unit(point - at)); }
}

std::map<int, Order> Tactics::decide(double now, const Vec& home, const std::vector<Pilot>& pilots, const std::vector<Contact>& contacts)
{
	const double farther = bBased ? Forward : 0;
	std::map<int, Order> orders;
	std::map<int, const Pilot*> byId;
	std::map<int, const Contact*> known;
	for (const Pilot& p : pilots) { byId[p.id] = &p; }
	for (const Contact& c : contacts) { known[c.id] = &c; }
	std::erase_if(memory, [&](const auto& m) { return !byId.count(m.first); });

	const auto available = [&](int id)
	{
		const auto it = byId.find(id);
		return it != byId.end() && it->second->free && !(bBased && it->second->health <= 1);
	};

	// Wings on the same job fight as one, so a survivor finds a new partner there.
	const auto together = [](const Pilot& p, const Pilot& q)
	{
		return p.wing == q.wing || (p.reach == q.reach && (p.targets && q.targets ? *p.targets == *q.targets : p.targets == q.targets));
	};

	// Pairs last until one is lost, then the survivor joins the nearest other single.
	for (const Pilot& p : pilots)
	{
		Memory& m = memory[p.id];
		if (!available(p.id) || !available(m.partner) || memory[m.partner].partner != p.id || !together(p, *byId[m.partner]))
		{
			m.partner = -1;
		}
	}
	for (const Pilot& p : pilots)
	{
		if (!available(p.id) || memory[p.id].partner >= 0) { continue; }
		const Pilot* best = nullptr;
		for (const Pilot& q : pilots)
		{
			if (q.id != p.id && together(p, q) && available(q.id) && memory[q.id].partner < 0 && (!best || length(q.at - p.at) < length(best->at - p.at))) { best = &q; }
		}
		if (best)
		{
			memory[p.id].partner = best->id;
			memory[best->id].partner = p.id;
		}
	}

	struct Pair
	{
		const Pilot* a;
		const Pilot* b; // null for a single
		Vec at;
		const Contact* target = nullptr;
		int order = 0; // of the pairs on this target
	};
	std::vector<Pair> pairs;
	for (const Pilot& p : pilots)
	{
		if (!available(p.id))
		{
			orders[p.id].role = bBased && p.free ? Role::Retire : Role::Form;
			continue;
		}
		const int partner = memory[p.id].partner;
		if (partner >= 0 && partner < p.id) { continue; }
		Pair pair{ &p, partner >= 0 ? byId[partner] : nullptr, p.at };
		if (pair.b) { pair.at = (p.at + pair.b->at) * .5; }
		Memory& m = memory[p.id];
		m.regrouping = bBased && length(pair.at - home) > (m.regrouping ? .6 : 1) * (LeashRange + farther) * p.reach;
		pairs.push_back(pair);
	}

	// How soon it can fire at the ship, going by its course: 1 for at once, 0 for not in sight of doing so. The radar can not tell attackers from escorts.
	const auto danger = [&](const Contact& c)
	{
		const double range = length(c.at - home), closing = dot(c.velocity, unit(home - c.at));
		if (closing < .7 * length(c.velocity) || closing < 1) { return 0.; }
		return std::clamp(1 - std::max(0., range - FireLine) / closing / DangerTime, 0., 1.);
	};

	// Share out the targets: closest first, those about to fire at the ship before others, but a fresh target beats doubling up, and nobody switches for a small gain.
	std::map<int, int> taken;
	for (;;)
	{
		Pair* bestPair = nullptr;
		const Contact* best = nullptr;
		double bestCost = 1e12;
		for (Pair& pair : pairs)
		{
			if (pair.target || memory[pair.a->id].regrouping) { continue; }
			for (const Contact& c : contacts)
			{
				if (taken[c.id] >= (bBased && int(contacts.size()) <= FewContacts ? PairsPerLast : PairsPerContact) || length(c.at - home) > (CommitRange + farther) * pair.a->reach || (pair.a->targets && pair.a->targets->empty())) { continue; }
				const double cost = length(c.at - pair.at) + ShareCost * taken[c.id] - (memory[pair.a->id].target == c.id ? 800 : 0) + (pair.a->targets && !pair.a->targets->count(c.id) ? StrayCost : 0) - (bBased ? DangerCost * danger(c) : 0);
				if (cost < bestCost)
				{
					bestCost = cost;
					bestPair = &pair;
					best = &c;
				}
			}
		}
		if (!best) { break; }
		bestPair->target = best;
		bestPair->order = taken[best->id]++;
	}

	// Who has an enemy behind it, pointing at it?
	for (const Pilot& p : pilots)
	{
		Memory& m = memory[p.id];
		const Contact* threat = nullptr;
		for (const Contact& c : contacts)
		{
			const double range = length(c.at - p.at);
			if (range < ThreatRange && facing(c.at, c.velocity, p.at) > .85 && facing(p.at, p.velocity, c.at) < .3
				&& (!threat || range < length(threat->at - p.at))) { threat = &c; }
		}
		if (threat)
		{
			m.threat = threat->id;
			m.defendUntil = now + 1.5;
		}
		else if (now > m.defendUntil || !known.count(m.threat))
		{
			m.threat = -1;
		}
	}

	for (const Pair& pair : pairs)
	{
		memory[pair.a->id].target = pair.target ? pair.target->id : -1;
		const Pilot* both[] = { pair.a, pair.b };
		if (!pair.target)
		{
			for (const Pilot* p : both)
			{
				if (p) { orders[p->id] = { memory[pair.a->id].regrouping ? Role::Regroup : Role::Form, -1, home, {} }; }
			}
			continue;
		}
		const Contact& t = *pair.target;
		if (!pair.b)
		{
			orders[pair.a->id] = { Role::Engage, t.id, t.at, t.velocity };
			continue;
		}
		const double range = length(t.at - pair.at);
		if (range > SplitRange)
		{
			// Side by side at the same speed. A second pair on the same target follows higher and behind.
			const Vec ahead = unit(t.at - pair.at), side = unit(cross({ 0, 0, 1 }, ahead));
			const double rightmost = dot(pair.b->at - pair.a->at, side) >= 0 ? 1 : -1;
			orders[pair.a->id] = { Role::Spread, t.id, pair.a->at + ahead * 1000 + Vec{ 0, 0, pair.order * 150. }, ahead * (DroneSpeed * .85) };
			orders[pair.b->id] = { Role::Spread, t.id, pair.a->at + side * (rightmost * 300), pair.a->velocity };
			continue;
		}
		if (range > MergeRange)
		{
			// Split about 11 degrees each way: wider, and each arrives alone against the whole enemy group, so that the target can only turn towards one of the two.
			const Vec side = unit(cross({ 0, 0, 1 }, t.at - pair.at));
			const double rightmost = dot(pair.a->at - pair.b->at, side) >= 0 ? 1 : -1;
			for (int i = 0; i < 2; ++i)
			{
				const Vec offset = side * ((i ? -rightmost : rightmost) * .2 * range) + Vec{ 0, 0, pair.order * .3 * range };
				orders[both[i]->id] = { Role::Bracket, t.id, t.at + t.velocity * std::min(range / (2 * DroneSpeed), 3.) + offset, t.velocity };
			}
			continue;
		}
		Memory &a = memory[pair.a->id], &b = memory[pair.b->id];
		if (a.pressing == b.pressing)
		{
			a.pressing = true;
			b.pressing = false;
		}
		// The one in the better position presses. A defending one always hands over.
		const auto merit = [&](const Pilot& p) { return -length(t.at - p.at) + 500 * facing(p.at, p.velocity, t.at) - (memory[p.id].threat >= 0 ? 5000 : 0); };
		const Pilot *lead = a.pressing ? pair.a : pair.b, *wing = a.pressing ? pair.b : pair.a;
		const double gain = merit(*wing) - merit(*lead);
		if (gain > 4000 || (gain > 300 && now - a.since > 2.5))
		{
			std::swap(a.pressing, b.pressing);
			std::swap(lead, wing);
			a.since = now;
		}
		orders[lead->id] = { Role::Engage, t.id, t.at, t.velocity };
		const auto threat = known.find(memory[lead->id].threat);
		orders[wing->id] = threat != known.end()
			? Order{ Role::Engage, threat->first, threat->second->at, threat->second->velocity }
			: Order{ Role::Cover, t.id, lead->at - unit(lead->velocity) * 250 + Vec{ 0, 0, 120 }, lead->velocity };
	}

	for (const Pilot& p : pilots)
	{
		const auto threat = known.find(memory[p.id].threat);
		if (threat != known.end())
		{
			// Turn into the attacker and down, which spoils its aim and keeps the speed up.
			const Contact& c = *threat->second;
			orders[p.id] = { Role::Defend, c.id, p.at + unit(c.at - p.at) * 1000 + Vec{ 0, 0, -250 }, {} };
		}
	}
	return orders;
}

int inSights(const Vec& at, const Vec& nose, const std::vector<Contact>& contacts, int current)
{
	int best = -1;
	double nearest = GunRange;
	for (const Contact& c : contacts)
	{
		const double range = length(c.at - at);
		if (range < GunRange && facing(at, nose, c.at) > .95 && (c.id == current || range < nearest))
		{
			best = c.id;
			nearest = c.id == current ? 0 : range;
		}
	}
	return best;
}

Vec steer(const Order& order, const Vec& at, double age)
{
	if (order.role == Role::Block || order.role == Role::Aim) { return order.pace; }
	const Vec point = order.point + order.pace * age;
	if (order.role == Role::Cover || order.role == Role::Spread)
	{
		// Hold the position: match the speed there and close the gap at a rate that can still be braked away.
		const double gap = length(point - at);
		return order.pace + unit(point - at) * std::min(gap * .5, std::sqrt(30 * gap));
	}
	const double lead = order.role == Role::Engage ? std::min(length(point - at) / DroneSpeed, 2.) : 0;
	return unit(point + order.pace * lead - at) * DroneSpeed;
}

double effort(Role role)
{
	switch (role)
	{
	case Role::Form: case Role::Retire: case Role::Regroup: return .4;
	case Role::Spread: return .5;
	case Role::Cover: return .65;
	case Role::Bracket: return .75;
	default: return 1;
	}
}

void MotionAudit::sample(Vec previous, Vec current, Vec nose, Vec wind)
{
	++samples;
	const auto air = current-wind;
	const double forward = dot(air,nose), ground = dot(current,nose);
	const double angle = std::atan2(length(cross(previous,air)),dot(previous,air))*57.29577951308232;
	if (!std::isfinite(forward+ground+angle) || std::abs(dot(nose,nose)-1) > .001) { ++invalid; return; }
	minForward = std::min(minForward,forward);
	minGround = std::min(minGround,ground);
	maxStepDegrees = std::max(maxStepDegrees,angle);
	reversing += forward < 0;
	flipped += angle > 90;
}

Vec flyDrone(Vec& velocity, Attitude& a, const Vec& desired, double seconds, bool powered, double effort, const PilotPolicy& policy, ControlTrace* trace)
{
	// All tuned for play, not taken from a real aircraft.
	constexpr double MaxLoad = 7 * FlightModel::Gravity, Push = 2 * FlightModel::Gravity; // up and down
	constexpr double CornerSpeed = 180;  // slowest speed that still reaches MaxLoad, where it turns tightest
	constexpr double HeavySpeed = 300;   // the controls stiffen above
	constexpr double StallAngle = .38;   // rad, 22 degrees
	constexpr double Thrust = 15, Brake = 15, Drag = Thrust / (DroneSpeed * DroneSpeed);
	constexpr double ThrottleScale = 24; // of the networks' throttle, they were trained with it
	constexpr double TurnDrag = 230;     // 12 m/s2 lost at MaxLoad and full speed
	constexpr double RollRate = 3.5, PitchRate = 1.2; // rad/s
	constexpr double RollLag = .12, PitchLag = .12;   // s, the weight of the aircraft
	// The pilot. Each loop is about three times slower than the one it steers through, so that none of them hunts.
	const Vec up{ 0, 0, FlightModel::Gravity };

	if (dot(a.nose, a.nose) < .5) { a.nose = unit(velocity); }
	Vec lift;
	const int steps = std::max(1, int(std::ceil(seconds * 60 - 1e-6)));
	const double dt = seconds / steps;
	for (int i = 0; i < steps; ++i)
	{
		const auto* env = policy.conditions;
		if (env) { velocity = velocity - env->wind; }
		const Vec previousAir = velocity;
		const double speed = std::max(length(velocity), 1.);
		const Vec path = velocity * (1 / speed);
		a.wing = unit(a.wing - a.nose * dot(a.wing, a.nose));
		const Vec side = cross(a.nose, a.wing);
		if (!powered)
		{
			lift = {};
			velocity = velocity - up * dt;
			if (env) { velocity = velocity + env->wind; }
			if (policy.audit) { policy.audit->sample(previousAir,velocity,a.nose,env ? env->wind : Vec{}); }
			continue;
		}
		const double ahead = dot(velocity, a.nose), across = dot(velocity, side);
		const double alpha = std::atan2(-dot(velocity, a.wing), std::max(ahead, 1.));
		const double pressure = speed * speed / (CornerSpeed * CornerSpeed);
		// Lift grows with the angle of attack up to the stall, then breaks down.
		const double past = std::abs(alpha) - StallAngle;
		const double grip = past <= 0 ? alpha / StallAngle : std::copysign(std::max(1 - 3 * past, .3), alpha);
		const Vec normal = unit(a.wing - path * dot(a.wing, path));
		const double load = std::clamp(grip * pressure, -1.2, 1.2) * MaxLoad;
		lift = normal * load;

		Vec aside = desired - path * dot(desired, path);
		if (dot(desired, path) < 0)
		{
			// Something behind takes a full turn. The sideways part alone fades to nothing for a point straight astern.
			const double part = length(aside);
			aside = (part > 1 ? aside * (1 / part) : side) * length(desired);
		}
		const Vec turn = aside * policy.pathGain + up - path * dot(up, path);
		const double control = std::min(1., speed / CornerSpeed) * std::min(1., HeavySpeed / speed);
		// A small correction downwards is pushed, it is not worth rolling over for.
		const double bank = std::atan2(dot(cross(a.wing, turn), a.nose), dot(a.wing, turn)) * std::min(1., length(turn) / 5);
		const double most = MaxLoad * std::min(1., pressure) * std::min(1., HeavySpeed / speed) * effort;
		const double pull = std::clamp(dot(turn, normal), -std::min(Push, most), most);
		const double angle = pull / (MaxLoad * pressure) * StallAngle;
		// Follow the path as it bends, plus what the angle of attack still lacks.
		const double bend = (load - dot(up, normal)) / speed;
		// The throttle follows the speed asked for, not the direction, or every turn would hit the brakes.
		const double drag = Drag * speed * speed + TurnDrag * load * load / (speed * speed) + (past > 0 ? 10 * std::min(past * 4, 1.) : 0);
		const double asked = length(desired);
		double roll, pitch, push;
		if (policy.network)
		{
			// Local path geometry and body state. No teacher actions enter the network.
			const NeuralPilot::View view{
				float(bank), float(a.roll / RollRate), float((angle - alpha) / StallAngle),
				float(bend), float(a.pitch / PitchRate), float(std::clamp((asked - speed) / 10, -1., 1.)),
				float((dot(up, path) + drag) / ThrottleScale), float(asked > DroneSpeed - 1),
				float(asked > DroneSpeed + 1), float(speed / DroneSpeed - 1), float(alpha), float(effort)
			};
			NeuralPilot::Layer hidden;
			auto action = policy.network->run(view, hidden);
			if (trace) { action = trace->sample(view, action); }
			roll = RollRate * action[0];
			pitch = PitchRate * action[1];
			push = std::clamp(ThrottleScale * action[2], -Brake, Thrust);
		}
		else
		{
			roll = bank * policy.rollGain - a.roll * policy.rollDamping;
			pitch = bend + (angle - alpha) * policy.pitchGain - (a.pitch - bend) * policy.pitchDamping;
			const double need = (asked - speed) * policy.speedGain + dot(up, path) + drag;
			push = asked > DroneSpeed - 1 ? Thrust : std::clamp(need, -Brake, Thrust);
		}
		roll = std::clamp(roll, -RollRate * control * effort, RollRate * control * effort);
		pitch = std::clamp(pitch, -PitchRate, PitchRate) * std::min(1., .3 + control);
		const double dr = (roll - a.roll) * std::min(1., dt / RollLag);
		const double dp = (pitch - a.pitch) * std::min(1., dt / PitchLag);
		a.roll += dr;
		a.pitch += dp;

		// Powered fixed-wing flight: release the brake and request recovery power
		// below the 1 g corner of this lift model. Still integrate forces normally.
		const double levelSpeed = CornerSpeed * std::sqrt(FlightModel::Gravity / MaxLoad);
		const double recovery = std::clamp((levelSpeed - speed) / 20., 0., 1.);
		push += recovery * std::max(0., Thrust - push);
		// Negative throttle requests an axial speed brake, never reverse thrust.
		// Scale braking with forward dynamic pressure below the same 1 g reference.
		const double brakeFlow = std::clamp(ahead / levelSpeed, 0., 1.);
		const double airBrake = std::max(0., -push) * brakeFlow * brakeFlow;
		push = std::max(0., push);
		// Sideslip dies out: the body pushes back and the fins swing the nose into the wind.
		const double slip = std::atan2(across, std::max(ahead, 1.));
		if (env)
		{
			const Vec force = a.nose * (push * env->thrust - airBrake * env->drag) - path * (drag * env->drag) + lift - side * std::clamp(across * .8, -15., 15.);
			velocity = velocity + (force * (1 / env->mass) - up) * dt + env->wind;
		}
		else { velocity = velocity + (a.nose * (push-airBrake) - path * drag + lift - side * std::clamp(across * .8, -15., 15.) - up) * dt; }

		if (trace) { trace->reward(length(velocity - desired), std::abs(dr) + std::abs(dp)); }
		const Vec nose = a.nose * std::cos(a.pitch * dt) + a.wing * std::sin(a.pitch * dt);
		a.wing = a.wing * std::cos(a.pitch * dt) - a.nose * std::sin(a.pitch * dt);
		a.nose = unit(nose + side * (std::clamp(slip * 2.5, -.6, .6) * dt));
		a.wing = a.wing * std::cos(a.roll * dt) + cross(a.nose, a.wing) * std::sin(a.roll * dt);
		if (policy.audit) { policy.audit->sample(previousAir,velocity,a.nose,env ? env->wind : Vec{}); }
	}
	return lift;
}
}
