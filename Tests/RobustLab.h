#pragma once
#include "ScratchTraining.h"
#include <deque>
#include <filesystem>

namespace robust
{
using namespace scratch;
namespace fs = std::filesystem;

// Independent random streams keep paired runs on the same weather and sensor errors.
struct Environment final : Battle::ObservationFilter
{
	PilotPolicy::Conditions air;
	Vec wind;
	double strength, phase;
	std::mt19937 sensor;
	std::deque<std::vector<Contact>> pending;
	size_t lag;

	Environment(unsigned seed, double level) : strength(level), sensor(seed ^ 91871u)
	{
		std::mt19937 rng(seed ^ 1997u);
		std::uniform_real_distribution<double> draw(-1, 1);
		air.mass = 1 + .08 * level * draw(rng);
		air.drag = 1 + .12 * level * draw(rng);
		air.thrust = 1 + .08 * level * draw(rng);
		wind = Vec{ 8 * draw(rng), 8 * draw(rng), 1.5 * draw(rng) } * level;
		phase = 3.14 * draw(rng);
		lag = level > 1 ? 2 : 1;
		update(0);
	}
	void update(double t)
	{
		air.wind = wind + Vec{ std::sin(1.4*t + phase), 2 * std::sin(.7*t + phase), .7 * std::cos(2*t + phase) } * strength;
	}
	void apply(std::vector<Contact>& contacts) override
	{
		// Common position/velocity bias per scan, independent of the number of live contacts.
		std::normal_distribution<double> z;
		const Vec dp = Vec{z(sensor),z(sensor),z(sensor)} * (8 * strength);
		const Vec dv = Vec{z(sensor),z(sensor),z(sensor)} * (2 * strength);
		for (auto& c : contacts) { c.at = c.at + dp; c.velocity = c.velocity + dv; }
		pending.push_back(std::move(contacts));
		contacts.clear();
		if (pending.size() > lag) { contacts = std::move(pending.front()); pending.pop_front(); }
	}
};

struct Flight
{
	double error = 0, slew = 0, altitude = 0, recovery = 0, stalled = 0;
	double cost() const { return error / 200 + .018 * slew + altitude / 500 + .025 * recovery + .2 * stalled; }
};

// Each suite contains level flight, a turn, a speed step and recovery from high incidence.
inline Flight fly(PilotPolicy p, unsigned seed, int count, double level, std::ostream* replay = nullptr)
{
	std::mt19937 rng(seed);
	std::uniform_real_distribution<double> draw(-1, 1);
	Flight result;
	constexpr int ticks = 720;
	for (int i = 0; i < count; ++i)
	{
		Environment env(seed + i, level);
		p.conditions = level ? &env.air : nullptr;
		const int mode = i % 4;
		const double speed = mode == 3 ? 95 + 10 * draw(rng) : 225 + 65 * draw(rng);
		const double yaw = mode == 1 ? std::copysign(.6 + .95 * std::abs(draw(rng)), draw(rng)) : 0;
		const double asked = mode == 3 ? 245 : mode == 2 ? 245 + 90 * draw(rng) : speed;
		Vec v{speed, 0, 0}, pos;
		Attitude a;
		const double angle = mode == 3 ? .48 : .05 * level * draw(rng);
		a.nose = { std::cos(angle), 0, std::sin(angle) };
		a.wing = { -std::sin(angle), 0, std::cos(angle) };
		const double bank = .3 * draw(rng) * level;
		a.wing = a.wing * std::cos(bank) + cross(a.nose, a.wing) * std::sin(bank);
		int stable = 0;
		double recovery = 12;
		for (int t = 0; t < ticks; ++t)
		{
			env.update(t / 60.);
			const Vec goal{ asked * std::cos(yaw), asked * std::sin(yaw), 0 };
			const auto prev = a;
			flyDrone(v, a, goal, 1./60, true, 1, p);
			pos = pos + v * (1./60);
			const double change = std::abs(a.roll-prev.roll) + std::abs(a.pitch-prev.pitch);
			const Vec relative = v - env.air.wind;
			const double alpha = std::atan2(-dot(relative,a.wing), std::max(1.,dot(relative,a.nose)));
			const bool stall = std::abs(alpha) > .38;
			stable = !stall && length(relative) >= 140 ? stable + 1 : 0;
			if (stable == 30) { recovery = std::min(recovery, (t+1) / 60.); }
			result.error += length(v-goal) / (count*ticks);
			result.slew += 60 * change / (count*ticks);
			result.altitude += std::abs(pos.z) / (count*ticks);
			result.stalled += double(stall) / (count*ticks);
			if (replay && t % 6 == 0)
			{
				*replay << i << ',' << (t+1)/60. << ',' << pos.x << ',' << pos.y << ',' << pos.z << ','
					<< length(v) << ',' << asked << ',' << alpha << ',' << a.roll << ',' << a.pitch << '\n';
			}
		}
		if (mode == 3) { result.recovery += recovery / (count / 4); }
	}
	return result;
}

enum class Variant { Rules, NoCommander, NoTeam, MaskFriends, Full };
struct Trial
{
	double loss, won, hull, left, error, slew;
};

inline Trial simulate(const Stack& model, unsigned seed, int own, int foes, Plan plan, double level,
	Variant variant = Variant::Full, bool shortStart = false, std::array<int, Moves>* histogram = nullptr)
{
	struct Measurements final : ControlTrace
	{
		int n = 0;
		double error = 0, change = 0;
		NeuralPilot::Output sample(const NeuralPilot::View&, const NeuralPilot::Output& mu) override { return mu; }
		void reward(double e, double d) override { ++n; error += e; change += d; }
	} m;
	Environment env(seed, level);
	lab::Raid r(own, foes, plan, seed, shortStart);
	Battle& b = r.battle;
	if (variant != Variant::Rules)
	{
		if (variant != Variant::NoCommander) { b.commander.policy = model.command; }
		b.commander.adviceReach = 1;
		if (variant != Variant::NoTeam) { b.team.net = &model.team; }
		b.team.maskFriends = variant == Variant::MaskFriends;
		b.pilot = model.pilot();
	}
	b.team.histogram = histogram;
	b.controlTrace = &m;
	if (level)
	{
		b.pilot.conditions = &env.air;
		b.observationFilter = &env;
	}
	while (!r.over())
	{
		if (level) { env.update(r.now); }
		r.step(1./30);
	}
	const double hull = std::max(0., r.hull);
	const double error = m.error / m.n, slew = 60 * m.change / m.n;
	const double loss = .4 * !r.won() + .2 * (1 - hull/100) + .15 * (1 - double(r.left())/own)
		+ .1 * b.count(true)/foes + .15 * (error / 300 + .65 * slew / 60);
	return { loss, double(r.won()), hull, double(r.left()), error, slew };
}
}
