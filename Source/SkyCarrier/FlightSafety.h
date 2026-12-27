#pragma once
#include "Tactics.h"
#include <algorithm>
#include <array>
#include <functional>
#include <random>

namespace flight
{
// Fictional game airframe. SI units. Body basis is forward, right and up.
// The diagonal inertia, planform and force coefficients are simulation parameters.
struct Airframe
{
	double mass = 4200, area = 23, thrust = 76000, drag = .024, servo = .08;
	Vec inertia{13000, 21500, 28500};
	double liftSlope = 1.95, stall = .38;
};

struct FlightCosts
{
	// Integrated in aircraft-seconds. Subtract two snapshots before normalizing.
	double exposure = 0, proximity = 0, unstable = 0, intervention = 0, tracking = 0;
	double stalls = 0, reverse = 0, terrain = 0, overlap = 0, hullContact = 0;
	int plans = 0, infeasible = 0, corrections = 0, invalid = 0;
	int heldFire = 0;
	// A requested path may violate several constraints. Count each cause once per plan.
	int peerRisk = 0, floorRisk = 0, shipRisk = 0, invalidPath = 0;
	int heldState = 0, heldShip = 0, heldPeer = 0;
	using Values = std::array<float, 3>;
	Values rates(const FlightCosts& start) const
	{
		const double n = std::max(1.e-9, exposure - start.exposure);
		return {float((proximity - start.proximity) / n), float((unstable - start.unstable) / n),
			float((intervention - start.intervention) / n)};
	}
};

struct FlightSafety
{
	static constexpr double Margin = 100., HullWidth = 28.;
	FlightCosts costs;
	bool rigid = true;
	double variability = 0, gust = 0, phase = 0;
	Vec wind{};
	unsigned seed = 0;
	std::function<double(Vec)> ground;
	void weather(unsigned scenario, double variation)
	{
		seed = scenario;
		variability = variation;
		std::mt19937 rng(seed ^ 0x572b4a1u);
		const auto uniform = [&](double radius) { return std::uniform_real_distribution<>(-radius,radius)(rng); };
		phase = uniform(3.14);
		gust = variability * (4. + uniform(2.));
		wind = Vec{uniform(14),uniform(14),uniform(3)} * variability;
	}
	double floorAt(Vec at) const
	{
		const double elevation = ground ? ground(at) : 0.;
		return std::isfinite(elevation) ? std::max(1000., elevation + 180.) : 1000.;
	}
	Vec flow(Vec at, double time) const
	{
		if (gust == 0) { return wind; }
		const double t = time * .63 + at.x * .0009 + at.y * .0007 + phase;
		return wind + Vec{std::sin(t), .7 * std::cos(1.4*t), .3 * std::sin(2.3*t)} * gust;
	}
	Airframe make(int slot) const
	{
		Airframe a;
		if (!variability) { return a; }
		std::mt19937 rng(seed ^ (unsigned(slot) * 0x9e3779b9u));
		const auto vary = [&](double width) { return 1. + std::uniform_real_distribution<>(-width,width)(rng) * variability; };
		a.mass *= vary(.12);
		a.area *= vary(.06);
		a.inertia = {a.inertia.x * vary(.14), a.inertia.y * vary(.14), a.inertia.z * vary(.14)};
		a.thrust *= vary(.1);
		a.drag *= vary(.12);
		a.liftSlope *= vary(.1);
		a.servo *= vary(.25);
		a.stall *= vary(.06);
		return a;
	}
};

// Sampled discrete barrier. A feasible path must maintain h(next) >=
// (1-gamma) h(now). Inside the exclusion volume, prefer the fastest recovery.
struct PathRisk
{
	double breach = 0, barrier = 0, deviation = 0;
	enum Reason : unsigned { Peer = 1, Floor = 2, Carrier = 4, Invalid = 8 };
	unsigned reasons = 0;
	void constrain(double before, double after, double swept, double margin, Reason source)
	{
		const double h = std::min(1., before / margin - 1.);
		const double next = after / margin - 1.;
		if (swept < margin || next < .55*h) { reasons |= source; }
		breach = std::max(breach, 1. - swept / margin);
		barrier += std::max(0., .55 * h - next);
	}
	bool better(const PathRisk& other) const
	{
		if (breach != other.breach) { return breach < other.breach; }
		if (barrier != other.barrier) { return barrier < other.barrier; }
		return deviation < other.deviation;
	}
};

inline Vec normalizedAxis(Vec v, Vec fallback)
{
	const double n = length(v);
	return n > 1.e-8 ? v * (1. / n) : fallback;
}
inline double closestDuring(Vec from, Vec to)
{
	const Vec step = to - from;
	return length(from + step * std::clamp(-dot(from, step) / std::max(1.e-12, dot(step, step)), 0., 1.));
}

// Shared by the live game, headless rollouts and every candidate trajectory.
// Only a committed step is allowed to touch an audit or record a sampled action.
inline void flyRigid(Vec& at, Vec& v, Attitude& a, const Airframe& craft,
	const FlightSafety& sky, double time, Vec desired, double seconds, double effort,
	bool powered, const PilotPolicy& pilot, ControlTrace* trace, FlightCosts* costs)
{
	constexpr double g = FlightModel::Gravity, limit = 7 * g;
	const int steps = std::max(1, int(std::ceil(seconds * 60 - 1.e-7)));
	const double dt = seconds / steps;
	const Vec up{0,0,1};
	for (int i = 0; i < steps; ++i)
	{
		const Vec wind = sky.flow(at, time + i*dt);
		const Vec air = v - wind;
		const double speed = std::max(1., length(air));
		const Vec path = normalizedAxis(air, {1,0,0});
		a.nose = normalizedAxis(a.nose, path);
		const Vec right = normalizedAxis(cross(a.wing, a.nose), normalizedAxis(cross({0,1,0},a.nose), {0,1,0}));
		a.wing = cross(a.nose, right);
		const double forward = dot(air, a.nose), lateral = dot(air, right);
		const double alpha = std::atan2(-dot(air, a.wing), std::max(1.,forward));
		const double beta = std::atan2(lateral, std::max(1.,forward));
		const double density = FlightModel::airDensity(at.z);
		const double qS = .5 * density * speed * speed * craft.area;
		const double accel = qS / craft.mass;
		const double past = std::max(0., std::abs(alpha) - craft.stall);
		const double cl = craft.liftSlope * std::clamp(alpha, -craft.stall, craft.stall) * std::max(.24, 1. - 3. * past);
		const double lift = std::clamp(accel * cl, -limit, limit);
		const double drag = accel * (craft.drag + .085 * cl*cl + .13 * beta*beta + .24 * past);
		const Vec normal = normalizedAxis(a.wing - path * dot(a.wing, path), a.wing);
		const Vec gravity = up * g;
		const Vec want = desired - wind;
		Vec aside = want - path * dot(want, path);
		if (dot(want,path) < 0) { aside = normalizedAxis(aside, right) * length(want); }
		const Vec turn = aside * pilot.pathGain + gravity - path * dot(gravity,path);
		const double bank = std::atan2(dot(cross(a.wing,turn),a.nose), dot(a.wing,turn)) * std::min(1., length(turn)/5.);
		const double available = std::min(limit, accel * craft.liftSlope * craft.stall) * std::clamp(effort,.1,1.);
		const double targetAlpha = std::clamp(dot(turn,normal), -std::min(2*g,available), available) / std::max(1.,accel * craft.liftSlope);
		const double bend = (lift - dot(gravity,normal)) / speed;
		const double speedError = length(want) - speed;
		const double trim = drag + dot(gravity,path);
		double roll = pilot.rollGain * bank - pilot.rollDamping * a.roll;
		double pitch = bend + pilot.pitchGain * (targetAlpha-alpha) - pilot.pitchDamping*(a.pitch-bend);
		double push = trim + pilot.speedGain * speedError;
		if (powered && pilot.network)
		{
			const NeuralPilot::View obs{float(bank),float(a.roll/3.5),float((targetAlpha-alpha)/craft.stall),
				float(bend),float(a.pitch/1.2),float(std::clamp(speedError/10.,-1.,1.)),float(trim/24.),
				float(length(want)>DroneSpeed-1),float(length(want)>DroneSpeed+1),float(speed/DroneSpeed-1),float(alpha),float(effort)};
			NeuralPilot::Layer hidden;
			auto request = pilot.network->run(obs,hidden);
			if (trace) { request = trace->sample(obs,request); }
			roll = 3.5 * request[0];
			pitch = 1.2 * request[1];
			push = 24. * request[2];
		}
		const double speedFloor = std::sqrt(2.*craft.mass*g / (density*craft.area*craft.liftSlope*craft.stall));
		const double recover = std::clamp((1.2*speedFloor - speed) / (.3*speedFloor), 0., 1.);
		const double unload = std::clamp(past / .12, 0., 1.);
		const double correction = std::max(recover,unload);
		const double authority = std::clamp(speed / 180., .08, 1.);
		const double requestedRoll = std::clamp(roll,-3.5*effort,3.5*effort);
		const double requestedPitch = std::clamp(pitch,-1.2,1.2);
		const double saturation = std::min(1.,std::abs(roll-requestedRoll)/3.5 + std::abs(pitch-requestedPitch)/1.2);
		roll = requestedRoll * (1. - correction);
		pitch = requestedPitch * (1.-correction) + correction * std::clamp(-alpha*2.,-.65,.65);
		const double throttle = std::clamp(push * craft.mass / craft.thrust, 0., 1.);
		const auto servo = [dt](double value, double target, double lag, double slew)
		{
			return value + std::clamp((target-value)*(1.-std::exp(-dt/lag)), -slew*dt, slew*dt);
		};
		a.engine = servo(a.engine, powered ? std::max(throttle,correction) : 0., .3, 2.5);
		a.brake = servo(a.brake, powered ? std::clamp(-push/15.,0.,1.)*(1.-correction) : 0., .12, 5.);
		a.controls.x = servo(a.controls.x, powered ? roll/3.5 : 0.,craft.servo,8.);
		a.controls.y = servo(a.controls.y, powered ? pitch/1.2 : 0.,craft.servo,8.);
		a.controls.z = servo(a.controls.z, std::clamp(beta*2.5,-1.,1.),craft.servo,6.);
		// Euler's rigid body equations in the forward/right/up basis.
		const Vec omega{a.roll,-a.pitch,a.yaw}, inertia = craft.inertia;
		const Vec momentum{inertia.x*omega.x,inertia.y*omega.y,inertia.z*omega.z};
		const double pressure = std::clamp(accel / 90., .08, 1.5);
		const Vec moments{13000.*(3.5*a.controls.x*authority-omega.x)*9.*pressure,
			21500.*(-1.2*a.controls.y*authority-omega.y)*12.*pressure,
			28500.*(a.controls.z-omega.z)*7.*pressure};
		const Vec net = moments - cross(omega,momentum);
		const Vec rate = omega + Vec{net.x/inertia.x,net.y/inertia.y,net.z/inertia.z} * dt;
		a.roll = rate.x; a.pitch = -rate.y; a.yaw = rate.z;
		const Vec sideForce = (right - path * dot(right,path)) * (-.25*accel*beta);
		const Vec force = a.nose * (craft.thrust*a.engine) +
			(normal*lift + sideForce - path*(drag + accel*.06*a.brake)) * craft.mass;
		const Vec previous = v;
		v = v + (force * (1./craft.mass) - gravity) * dt;
		at = at + (previous+v)*(.5*dt);
		const Vec spin = a.nose*rate.x + right*rate.y + a.wing*rate.z;
		const double angle = length(spin)*dt;
		const Vec axis = normalizedAxis(spin,up);
		const double sn = std::sin(angle), cs = std::cos(angle);
		const auto rotate = [&](Vec x) { return x*cs + cross(axis,x)*sn + axis*(dot(axis,x)*(1.-cs)); };
		a.nose = normalizedAxis(rotate(a.nose),a.nose);
		a.wing = normalizedAxis(cross(a.nose, rotate(right)), a.wing);
		const double change = length(rate-omega);
		if (trace && powered && pilot.network) { trace->reward(length(v-desired),change); }
		if (costs && powered)
		{
			costs->stalls += (past > 0)*dt;
			costs->reverse += (forward < 0)*dt;
			const double strain = std::max({std::min(1., past/.12), recover, double(forward <= 0),
				std::clamp((std::abs(lift)/g-6.)/1.2,0.,1.), std::clamp(change/dt/35.-.5,0.,1.)});
			costs->unstable += strain*dt;
			// Routine actuator limiting carries less weight than active stall recovery.
			costs->intervention += std::max(correction,.10*saturation) * dt;
		}
		if (pilot.audit) { pilot.audit->sample(air,v,a.nose,wind); }
	}
}
}
