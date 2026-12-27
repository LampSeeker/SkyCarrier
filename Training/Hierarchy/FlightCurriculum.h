#pragma once
#include "../CarrierScenario.h"
#include <random>
#include <stdexcept>

namespace hierarchy_training
{
using namespace flight;
using Costs = FlightCosts::Values;
inline constexpr Costs budgets{.025f, .055f, .12f};
inline constexpr const char* lessons[]{"level", "recovery", "terrain", "crossing", "formation", "outage", "joint", "transfer"};

// Fixed seeds and an independent stream keep paired communication evaluations comparable.
struct Course final : Battle::Lesson
{
	int stage, count;
	double phase, blackout;
	bool muted;
	const FlightSafety& environment;
	explicit Course(lab::CarrierScenario& game, int level, unsigned seed, bool silent)
		: stage(level), count(level <= 3 ? 1 : level == 4 ? 4 : 8), muted(silent), environment(game.b.safety)
	{
		auto& b = game.b;
		auto& sky = b.safety;
		std::mt19937 rng(seed ^ 0xf8ae3u);
		auto uniform = [&](double radius) { return std::uniform_real_distribution<>(-radius,radius)(rng); };
		sky.weather(seed,level == 8 ? 1.4 : level == 1 ? .1 : std::min(1.,level * .15));
		phase = sky.phase;
		blackout = 13 + uniform(3);
		for (auto& ship : game.sails) { ship.wind = sky.wind; }
		if (level >= 3)
		{
			sky.ground = [offset = phase](Vec at)
			{
				const double ridge = .5 + .5 * std::cos(.0013*at.x + offset);
				return 440. + 805. * ridge + 80. * std::sin(at.y * .002);
			};
		}
		auto& link = b.team.link;
		link.channel.seed(seed ^ 0xb33fu);
		if (level >= 6)
		{
			link.delayTicks = level == 8 ? 3 : 1 + int(seed % 2);
			link.loss = level == 8 ? .3 : .1 + uniform(.05);
		}
		if (level >= 7)
		{
			if (!game.isDuel())
			{
				const int wave = level == 7 ? 1 : 3;
				int slot = 0;
				for (const auto& arrival : carrierWave(wave, rng))
				{
					b.attack(b.ship.at + arrival.at, arrival.at * -1, arrival.striker, slot++);
				}
			}
			return;
		}
		b.lesson = this;
		b.hierarchy->formationWorkers = level >= 5;
		game.stock[1] = 0;
		for (int slot = 0; slot < count; ++slot)
		{
			const double side = slot % 2 ? -1. : 1.;
			Vec at{400.,side*500.,2400. + uniform(60)}, velocity{195.,0.,0.};
			if (level == 2) { velocity = {82. + uniform(9.),0.,-12.}; }
			if (level == 3) { at.z = 1520.; }
			if (level == 4)
			{
				at = {600.+(slot/2)*550.,side*415.,2200.+uniform(20)};
				velocity = {160.,-side*95.,0.};
			}
			const int id = b.launch(slot,at,{0,side*150.,0});
			if (level >= 5)
			{
				at = b.post(*b.drone(id)) + Vec{uniform(90),uniform(55),uniform(40)};
				// Keep the seeded offsets for later slots. Only move an overlapping start.
				const auto overlaps = [&]
				{
					return b.ship.envelope(at) < 1. || std::any_of(game.ids.begin(),game.ids.end(),
						[&](int other) { return length(at-b.body(other)->at) < FlightSafety::HullWidth; });
				};
				for (int step = 0; overlaps(); ++step)
				{
					if (step == 40) { throw std::logic_error("no clear formation start"); }
					at.z += 5.;
				}
				velocity = b.ship.velocity;
			}
			const Vec nose = level == 2 ? Vec{1,0,.34} : velocity;
			b.placeForLesson(id,at,velocity,nose);
			game.ids.push_back(id);
			--game.stock[0]; ++game.sent[0];
		}
		b.order(0,Mission::Escort);
	}
	Vec target(int slot, double t, Vec at, Vec normal) const override
	{
		if (stage <= 2) { return {195,0,std::clamp((2400.-at.z)*.18,-25.,25.)}; }
		if (stage == 3)
		{
			// Tracking must not reward a descent into the terrain avoidance buffer.
			const Vec course{190.,65.*std::sin(.11*t+phase),0};
			const double floor = std::max({environment.floorAt(at),environment.floorAt(at+course),environment.floorAt(at+course*2.)});
			const double height = std::max(1420.+160.*std::sin(.14*t),floor+100.);
			return {course.x,course.y,std::clamp((height-at.z)*.3,-45.,45.)};
		}
		if (stage == 4) { return {160.,(slot%2 ? 95. : -95.) * std::cos(.19*t),0}; }
		return normal;
	}
	void tick(lab::CarrierScenario& game) const
	{
		auto& link = game.b.team.link;
		const double cycle = std::fmod(game.now,36.);
		link.silent = muted || ((stage == 6 || stage == 8) && cycle >= blackout && cycle < blackout+6.);
	}
	double error(const lab::CarrierScenario& game) const
	{
		double total = 0;
		for (const int id : game.ids)
		{
			const Drone* d = game.b.drone(id);
			const Body* p = game.b.body(id);
			if (!d || !p) { total += 500.; continue; }
			if (stage >= 5) { total += length(game.b.post(*d) - p->at); }
			else { total += length(target(d->slot,game.now,p->at,{}) - p->velocity); }
		}
		return total / count;
	}
};

struct Evaluation
{
	double reward = 0, error = 0, exposure = 0, impact = 0, reverse = 0;
	double overlap = 0, hull = 0, floor = 0;
	int invalid = 0, noFlight = 0;
	Costs cost{};
	const char* failure(int stage) const
	{
		constexpr double maxError[]{28,50,55,75,190,220,0,0};
		constexpr const char* constraints[]{"separation","stability","intervention"};
		if (!std::isfinite(exposure + impact + reverse + error + reward)) { return "invalid"; }
		if (invalid) { return "invalid_flight"; }
		if (noFlight || exposure <= 0) { return "no_flight"; }
		if (overlap > 0) { return "aircraft_overlap"; }
		if (hull > 0) { return "carrier_envelope"; }
		if (floor > 0) { return "altitude_floor"; }
		if (impact > 0) { return "contact"; }
		if (reverse > 0) { return "reverse"; }
		if (stage < 7 && error > maxError[stage-1]) { return "tracking"; }
		for (int i = 0; i < 3; ++i)
		{
			if (!std::isfinite(cost[i]) || cost[i] > budgets[i]) { return constraints[i]; }
		}
		return nullptr;
	}
	bool passes(int stage) const { return failure(stage) == nullptr; }
	double excess() const
	{
		double penalty = (exposure <= 0 || invalid || noFlight ? 100. : 0.) + impact + reverse;
		for (int i = 0; i < 3; ++i) { penalty += std::max(0.f,cost[i]/budgets[i]-1.f); }
		return penalty;
	}
	bool better(const Evaluation& old) const
	{
		return excess() == old.excess() ? reward > old.reward : excess() < old.excess();
	}
};
}
