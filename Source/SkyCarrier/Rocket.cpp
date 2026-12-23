#include "Rocket.h"

#include <algorithm>

namespace flight
{
namespace
{
/** Thrust over mass. */
double motor(const RocketType& type, double age, double speed, double altitude)
{
	const double sound = 340.3 * std::sqrt(1 - 2.25577e-5 * std::clamp(altitude, 0., 11000.));
	if (age >= type.burnTime - 1e-6 || speed > Rocket::MachMax * sound) { return 0; }
	return type.force / (type.mass - (type.mass - type.massEnd) * age / type.burnTime);
}

double drag(const RocketType& type, double age, double speed, double density)
{
	return .5 * density * speed * speed * type.dragArea / (type.mass - (type.mass - type.massEnd) * std::min(age / type.burnTime, 1.));
}

Vec within(const Vec& v, double most)
{
	const double l = length(v);
	return l > most ? v * (most / l) : v;
}
}

void Rocket::fly(Vec& at, Vec& velocity, const Vec* target, const Vec& targetVelocity, double seconds, bool told)
{
	const int steps = std::max(1, int(std::ceil(seconds * 120 - 1e-6)));
	const double dt = seconds / steps;
	for (int i = 0; i < steps; ++i)
	{
		const double speed = std::max(length(velocity), 1.), density = FlightModel::airDensity(at.z);
		const Vec path = velocity * (1 / speed);
		// The fins need speed and air. A vectored nozzle does not, but only while the motor burns.
		const double indicated = speed * std::sqrt(density / 1.225);
		const double full = type->load * FlightModel::Gravity;
		const double most = type->vectored && burning() ? full : full * std::min(1., indicated * indicated / (FullControlSpeed * FullControlSpeed));

		Vec asked;
		bool seen = false;
		if (target)
		{
			const Vec to = *target + targetVelocity * (i * dt) - at, closing = targetVelocity - velocity;
			const double square = std::max(dot(to, to), 1.);
			const Vec rate = cross(to, closing) * (1 / square); // of the line of sight
			seen = told || (inSeeker(at, velocity, at + to, *type) && length(rate) < type->seekerRate);
			// Proportional navigation, and holding itself up.
			if ((seen || unseen < Prolongation) && age > GuidanceDelay) { asked = cross(rate, path) * (type->navigation * std::max(-dot(to, closing) / std::sqrt(square), 0.)); }
		}
		unseen = seen ? 0 : unseen + dt;
		const Vec up{ 0, 0, FlightModel::Gravity };
		if (age > GuidanceDelay) { asked = asked + up - path * dot(up, path); }
		asked = within(asked, most);

		// The autopilot sets the fins by what the acceleration still lacks. The differential part holds it back, like more weight would.
		const Vec error = asked - pull;
		held = held + error * (type->intg * dt);
		held = within(held - path * dot(held, path), 1);
		pull = pull + ((error * type->prop + held) * most - pull) * std::min(1., dt / (FinLag + type->diff * most));
		pull = within(pull - path * dot(pull, path), most);

		const double turning = most > 0 ? dot(pull, pull) * type->finAngle / most : 0; // lift leans back with the angle of attack
		const Vec before = velocity;
		velocity = velocity + (path * (motor(*type, age, speed, at.z) - drag(*type, age, speed, density) - turning) + pull - up) * dt;
		at = at + (before + velocity) * (dt / 2);
		age += dt;
	}
}

Reach::Reach(double altitude, double speed, const RocketType& type)
{
	// Straight and level, without the drag of turning.
	const double density = FlightModel::airDensity(altitude);
	way[0] = 0;
	for (int i = 0; i < Steps; ++i)
	{
		const double before = speed;
		speed += (motor(type, i * Step, speed, altitude) - drag(type, i * Step, speed, density)) * Step;
		way[i + 1] = way[i] + (before + speed) * (Step / 2);
	}
}

double Reach::meets(const Vec& from, const Vec& target, const Vec& targetVelocity, double limit) const
{
	for (int i = 1; i <= Steps && i * Step < limit; ++i)
	{
		if (length(target + targetVelocity * (i * Step) - from) <= way[i]) { return i * Step; }
	}
	return -1;
}

bool inSeeker(const Vec& at, const Vec& nose, const Vec& target, const RocketType& type)
{
	const Vec to = target - at;
	return dot(nose, to) >= std::cos(type.seekerAngle) * length(nose) * length(to);
}
}
