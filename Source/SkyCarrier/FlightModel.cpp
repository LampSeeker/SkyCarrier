#include "FlightModel.h"

#include <algorithm>
#include <cmath>

namespace flight
{
namespace
{
constexpr double Pi = 3.14159265358979323846;
constexpr double Degree = Pi / 180;
constexpr double Step = 1.0 / 120;

double limit(double v, double bound) { return std::clamp(v, -bound, bound); }

// Planform of Art/build_models.py: half span, leading edge X, trailing edge X, Z.
struct Station { double y, lead, trail, z; };
constexpr Station Wing[] = {
	{ 0, 77.5, -38.5, 0 }, { 24, 66.5, -38.5, 0 }, { 47.25, 59.5, -39.5, 0 }, { 184.5, 34.5, -58, 10.5 },
	{ 332, 7.5, -69, 29 }, { 480.5, -20, -75.5, 54.5 }, { 549.5, -72.5, -81.5, 107 },
};
constexpr double HalfSpan = 549.5;
constexpr int PanelsPerSide = 14;

// Rotor hubs, left to right.
constexpr Vec Hubs[FlightModel::Engines] = {
	{ -86, -480.5, 65 }, { -78.5, -332, 40 }, { -70.5, -184.5, 25 }, { -58, -47.25, 23 },
	{ -58, 47.25, 23 }, { -70.5, 184.5, 25 }, { -78.5, 332, 40 }, { -86, 480.5, 65 },
};
constexpr double EnginePower = 6.5e8;  // W, shaft
constexpr double PropEfficiency = 0.82;
constexpr double StaticThrust = 5.5e6; // N per engine

// Section aerodynamics, invented but typical: there is no wind tunnel data for a fictional aircraft.
constexpr double LiftSlope = 5.0; // per rad, reduced for finite span and sweep
constexpr double ZeroLiftDrag = 0.011;
constexpr double InducedDrag = 1 / (Pi * 0.85 * 14.2);
constexpr double StallAngle = 15 * Degree;
constexpr double StallWidth = 1.5 * Degree;
constexpr double FlapLift = 0.45;    // share of flap angle that acts as angle of attack
constexpr double FlapMoment = 0.55;  // pitching moment per rad of flap
constexpr double CamberMoment = 0.012; // reflexed section, nose up
constexpr double Washout = 3 * Degree;
constexpr double MaxFlap = 25 * Degree;
constexpr double FlapRate = 20 * Degree;

Station sample(double y)
{
	int i = 0;
	while (y > Wing[i + 1].y && i < int(std::size(Wing)) - 2)
	{
		++i;
	}
	const Station &a = Wing[i], &b = Wing[i + 1];
	const double t = (y - a.y) / (b.y - a.y);
	return { y, a.lead + (b.lead - a.lead) * t, a.trail + (b.trail - a.trail) * t, a.z + (b.z - a.z) * t };
}

double towards(double from, double to, double step) { return from + limit(to - from, step); }
}

// Attitude after turning at the given body rates.
Quat turned(const Quat& q, const Vec& rates, double seconds)
{
	const Vec h = rates * (seconds / 2);
	const Quat r{ q.x + q.w * h.x + q.y * h.z - q.z * h.y, q.y + q.w * h.y + q.z * h.x - q.x * h.z,
		q.z + q.w * h.z + q.x * h.y - q.y * h.x, q.w - q.x * h.x - q.y * h.y - q.z * h.z };
	const double norm = 1 / std::sqrt(r.x * r.x + r.y * r.y + r.z * r.z + r.w * r.w);
	return { r.x * norm, r.y * norm, r.z * norm, r.w * norm };
}

Vec Quat::rotate(const Vec& v) const
{
	const Vec q{ x, y, z }, t = cross(q, v) * 2;
	return v + t * w + cross(q, t);
}

Vec Quat::unrotate(const Vec& v) const { return Quat{ -x, -y, -z, w }.rotate(v); }

double FlightModel::airDensity(double altitude)
{
	// ISA troposphere.
	return 1.225 * std::pow(1 - 2.25577e-5 * std::clamp(altitude, 0.0, 11000.0), 4.2559);
}

FlightModel::FlightModel(const Vec& start, double heading, double speed)
	: position(start)
	, velocity{ speed * std::cos(heading), speed * std::sin(heading), 0 }
	, attitude{ 0, 0, std::sin(heading / 2), std::cos(heading / 2) }
	, alphaLimit(11 * Degree)
{
	// Mass sits in the wing in proportion to its volume, plus a centre body.
	lumps = { { { 5, 0, -12 }, 0, 0 } };
	double volume = 0, neutral = 0, chordSquared = 0;
	for (const int side : { -1, 1 })
	{
		for (int i = 0; i < PanelsPerSide; ++i)
		{
			const Station a = sample(HalfSpan * i / PanelsPerSide), b = sample(HalfSpan * (i + 1) / PanelsPerSide), m = sample(HalfSpan * (i + 0.5) / PanelsPerSide);
			const double width = b.y - a.y, rise = b.z - a.z, slant = std::hypot(width, rise), chord = m.lead - m.trail;
			const double twist = -Washout * m.y / HalfSpan;
			const Vec flat{ 0, -side * rise / slant, width / slant };
			Panel p;
			p.at = { m.lead - chord / 4, side * m.y, m.z };
			p.chordAxis = Vec{ std::cos(twist), 0, 0 } + flat * std::sin(twist);
			p.normal = flat * std::cos(twist) - Vec{ std::sin(twist), 0, 0 };
			p.chord = chord;
			p.area = chord * slant;
			p.span = side * m.y / HalfSpan;
			panels.push_back(p);
			const double projected = panels.back().projected = chord * width;
			area += projected;
			neutral += projected * p.at.x;
			chordSquared += projected * chord;
			lumps.push_back({ { m.lead - chord * 0.42, side * m.y, m.z }, chord * chord * width, chord });
			volume += lumps.back().mass;
		}
	}
	double total = 0;
	for (Lump& l : lumps)
	{
		l.mass = l.chord > 0 ? mass * 0.85 * l.mass / volume : mass * 0.15;
		gravityCentre = gravityCentre + l.at * l.mass;
		total += l.mass;
	}
	loading = mass / area;
	gravityCentre = gravityCentre * (1 / total);
	// Ballast fore and aft puts the balance point 4% of the mean chord ahead of the neutral point.
	gravityCentre.x = neutral / area + 0.04 * chordSquared / area;
	setInertia();
	for (Panel& p : panels)
	{
		p.at = p.at - gravityCentre;
	}
	position = position + attitude.rotate(gravityCentre);
	std::fill(std::begin(power), std::end(power), Command().throttle);

	// Start near trim: pitch to the angle of attack that carries the weight.
	const double angle = std::min(alphaLimit, mass * Gravity / (0.5 * airDensity(position.z) * speed * speed * area * LiftSlope));
	const double s = std::sin(-angle / 2), c = std::cos(angle / 2);
	attitude = { -attitude.z * s, attitude.w * s, attitude.z * c, attitude.w * c };
}

void FlightModel::setInertia()
{
	inertia = {};
	for (const Lump& l : lumps)
	{
		const Vec r = l.at - gravityCentre;
		const double own = l.chord * l.chord / 18;
		inertia = inertia + Vec{ r.y * r.y + r.z * r.z, r.x * r.x + r.z * r.z + own, r.x * r.x + r.y * r.y + own } * l.mass;
	}
}

void FlightModel::tearOff(int side, double y)
{
	const auto gone = [&](const Vec& at) { return at.y * side > y; };
	double left = mass;
	Vec moment = gravityCentre * mass;
	for (const Lump& l : lumps)
	{
		if (gone(l.at))
		{
			left -= l.mass;
			moment = moment - l.at * l.mass;
		}
	}
	if (left == mass) { return; }
	const Vec shift = moment * (1 / left) - gravityCentre;
	std::erase_if(lumps, [&](const Lump& l) { return gone(l.at); });
	std::erase_if(panels, [&](const Panel& p) { return gone(p.at + gravityCentre); });
	area = 0;
	for (Panel& p : panels)
	{
		p.at = p.at - shift;
		area += p.projected;
	}
	for (int i = 0; i < Engines; ++i) { engineThere[i] &= !gone(Hubs[i]); }
	// The rest flies on as it was. Only the point its motion is measured at moves.
	position = position + attitude.rotate(shift);
	velocity = velocity + attitude.rotate(cross(rates, shift));
	gravityCentre = gravityCentre + shift;
	mass = left;
	if (knowsLoss) { loading = mass / area; }
	setInertia();
}

FlightModel::Pose FlightModel::pose() const
{
	const Quat now = turned(attitude, rates, pending);
	return { position + velocity * pending - now.rotate(gravityCentre), now };
}

double FlightModel::airspeed() const { return length(velocity - wind); }
double FlightModel::bank() const { return std::atan2(-attitude.rotate({ 0, 1, 0 }).z, attitude.rotate({ 0, 0, 1 }).z); }
double FlightModel::climb() const { return std::asin(velocity.z / std::max(length(velocity), 1.0)); }

double FlightModel::alpha() const
{
	const Vec v = attitude.unrotate(velocity - wind);
	return std::atan2(-v.z, v.x);
}

double FlightModel::sideslip() const
{
	const Vec v = attitude.unrotate(velocity - wind);
	return std::atan2(v.y, std::max(v.x, 1.0));
}

double FlightModel::heading() const
{
	const Vec nose = attitude.rotate({ 1, 0, 0 });
	return std::atan2(nose.y, nose.x);
}

void FlightModel::advance(double seconds, const Command& command)
{
	// A stalled frame must not trigger a burst of catching up.
	pending = std::min(pending + seconds, 0.25);
	for (; pending >= Step; pending -= Step)
	{
		step(command);
	}
}

void FlightModel::control(const Command& command)
{
	const double speed = std::max(airspeed() + errors.airspeed, 30.0);
	const double pressure = 0.5 * airDensity(position.z) * speed * speed;
	const double phi = bank() + errors.bank, gamma = climb() + errors.climb;
	const Vec turning = rates + errors.rates;
	// Gains shrink as dynamic pressure grows, because the surfaces bite harder.
	const double schedule = std::clamp(8300 / pressure, 0.3, 3.0);

	// Pitch: path angle -> load factor -> angle of attack -> elevator. The measured load factor trims out model error.
	const double turn = limit(0.35 * (command.climb - gamma), 0.03);
	const double wanted = (std::cos(gamma) + speed * turn / Gravity) / std::max(std::cos(phi), 0.5);
	const double feed = wanted * loading * Gravity / (pressure * LiftSlope);
	const double free = feed + alphaTrim;
	const double target = std::clamp(free, -5 * Degree, alphaLimit);
	if (free == target)
	{
		alphaTrim = limit(alphaTrim + 0.04 * (wanted - load - errors.load) * Step, 6 * Degree);
	}
	const double pitchError = target - alpha() - errors.alpha;
	const double pitchRate = -turning.y - Gravity / speed * std::sin(phi) * std::tan(limit(phi, 1.2));
	elevatorTrim = limit(elevatorTrim + 0.5 * schedule * pitchError * Step, MaxFlap);
	const double elevatorWanted = 1.8 * schedule * pitchError - 3.0 * schedule * pitchRate + elevatorTrim;

	// Roll: bank angle -> roll rate -> aileron.
	const double rollError = limit(0.35 * (command.bank - phi), 0.05) + turning.x;
	aileronTrim = limit(aileronTrim + 2.0 * schedule * rollError * Step, MaxFlap);
	const double aileronWanted = 10 * schedule * rollError + aileronTrim;

	// Yaw: hold sideslip at zero and turn at the rate the bank calls for.
	const double beta = sideslip() + errors.sideslip;
	const double yawError = Gravity / speed * std::sin(phi) - turning.z;
	rudderTrim = limit(rudderTrim + 0.1 * beta * Step, 1);
	const double rudderWanted = 6 * beta + 60 * yawError + rudderTrim;

	elevator = towards(elevator, limit(elevatorWanted, MaxFlap), FlapRate * Step);
	aileron = towards(aileron, limit(aileronWanted, MaxFlap), FlapRate * Step);
	rudder = towards(rudder, limit(rudderWanted, 1), 1.0 * Step);
}

void FlightModel::step(const Command& command)
{
	if (computer) { control(command); }
	const double density = airDensity(position.z);
	const Vec air = attitude.unrotate(velocity - wind);
	Vec force, torque;
	const auto push = [&](const Vec& at, const Vec& f)
	{
		force = force + f;
		torque = torque + cross(at, f);
	};

	for (const Panel& p : panels)
	{
		// Each strip sees its own wind: a rolling or yawing ship loads its two wings differently.
		const Vec local = air + cross(rates - windSpin, p.at);
		const double u = dot(local, p.chordAxis), w = dot(local, p.normal), speed = std::hypot(u, w);
		if (speed < 1)
		{
			continue;
		}
		const double angle = std::atan2(-w, u);
		const double reach = std::abs(p.span), side = p.span > 0 ? 1 : -1;
		// Split flaps: inner ones pitch, outer ones mostly roll. The tips beyond the last engine are fixed.
		const double flapUp = reach < 0.1 || reach > 0.875 ? 0 : limit(elevator + aileron * side * std::min(1.0, reach * 1.6), MaxFlap);
		const double attached = LiftSlope * (angle - FlapLift * flapUp);
		const double stall = 1 / (1 + std::exp(-(std::abs(angle) - StallAngle) / StallWidth));
		const double lift = (1 - stall) * attached + stall * std::sin(2 * angle);
		double drag = (1 - stall) * (ZeroLiftDrag + InducedDrag * attached * attached) + stall * 2 * std::sin(angle) * std::sin(angle) + 0.03 * flapUp * flapUp;
		if (reach > 0.6 && reach < 0.875)
		{
			drag += 0.6 * std::max(0.0, rudder * side); // split drag rudder on the inside of the turn
		}
		const double load_ = 0.5 * density * speed * speed * p.area;
		const Vec along = (p.chordAxis * u + p.normal * w) * (1 / speed);
		const Vec up = (p.normal * u - p.chordAxis * w) * (1 / speed);
		push(p.at, up * (lift * load_) - along * (drag * load_));
		torque.y -= (CamberMoment + FlapMoment * flapUp) * (1 - stall) * load_ * p.chord;
	}
	load = dot(force, { 0, 0, 1 }) / (mass * Gravity);

	for (int i = 0; i < Engines; ++i)
	{
		// Electric motors still have to spin 30 m blades up: a few seconds of lag.
		const double side = Hubs[i].y > 0 ? 1 : -1;
		const double wanted = engineRunning[i] && engineThere[i] ? std::clamp(command.throttle * (1 - 0.3 * rudder * side), 0.0, 1.0) : 0;
		power[i] = engineThere[i] ? power[i] + (wanted - power[i]) * Step / 3 : 0;
		const double thrust = std::min(StaticThrust * power[i], PropEfficiency * EnginePower * power[i] / std::max(air.x, 1.0));
		push(Hubs[i] - gravityCentre, { thrust, 0, 0 });
	}

	// Semi-implicit Euler, gyroscopic term included.
	velocity = velocity + (attitude.rotate(force) * (1 / mass) - Vec{ 0, 0, Gravity }) * Step;
	position = position + velocity * Step;
	const Vec momentum{ inertia.x * rates.x, inertia.y * rates.y, inertia.z * rates.z };
	const Vec net = torque - cross(rates, momentum);
	rates = rates + Vec{ net.x / inertia.x, net.y / inertia.y, net.z / inertia.z } * Step;

	attitude = turned(attitude, rates, Step);
}
}
