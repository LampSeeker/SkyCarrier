// Checks the player's orders and the raid plans, then plays whole raids. Built and run by Tests/run.cmd.
#include "Lab.h"
#include "ControlPPO.h"
#include "RobustLab.h"
#include "Duel.h"
#include "../Training/Hierarchy/FlightCurriculum.h"

#include <cstdio>
#include <thread>

using namespace flight;

static int failures = 0;

static void check(const char* what, double value, double low, double high)
{
	const bool ok = value >= low && value <= high;
	failures += !ok;
	std::printf("%s %-58s %8.2f  [%g, %g]\n", ok ? "ok  " : "FAIL", what, value, low, high);
}

struct Score { double won = 0, hull = 0, left = 0, foes = 0, time = 0; };

static Score play(int own, int enemies, Plan plan, int games)
{
	std::vector<Score> each(games);
	std::vector<std::thread> pool;
	const int workers = std::max(1, int(std::thread::hardware_concurrency()) - 2);
	for (int w = 0; w < workers; ++w)
	{
		pool.emplace_back([&, w]
		{
			for (int g = w; g < games; g += workers)
			{
				lab::Raid r(own, enemies, plan, g + 1);
				r.play();
				each[g] = { double(r.won()), std::max(r.hull, 0.), double(r.left()), double(r.battle.count(true)), r.now };
			}
		});
	}
	for (auto& t : pool) { t.join(); }
	Score s;
	for (const Score& e : each)
	{
		s.won += e.won / games; s.hull += e.hull / games; s.left += e.left / games;
		s.foes += e.foes / games; s.time += e.time / games;
	}
	return s;
}

int main(int argc, char** argv)
{
	{
		Ship carrier;
		carrier.velocity = {150,0,0};
		carrier.rates = {.04,0,0};
		const Vec station{0,500,210};
		check("rising station speed includes carrier roll",carrier.velocityAt(station).z,19.999,20.001);
		const Vec future = carrier.velocity + turned(carrier.attitude,carrier.rates,1.).rotate(station);
		check("rotating envelope follows fixed station",length(carrier.envelopePoint(future,1.)-carrier.envelopePoint(station)),0,1.e-9);
		bool mirrored = true;
		for (int i = 0; i < Formation; i += 2)
		{
			const auto left = baySlot(i), right = baySlot(i+1);
			mirrored &= left.position.y < 0 && left.position.y == -right.position.y &&
				left.position.x == right.position.x && left.position.z == right.position.z && left.up.z > 0;
		}
		check("all launch bays are mirrored",mirrored,1,1);
		for (const unsigned seed : {92000007u, 92000009u, 92000011u})
		{
			lab::CarrierScenario game(lab::Scenario::Defense, seed, 0, true);
			game.b.useHierarchy();
			game.counting = false;
			game.b.safety.weather(seed, 1.05);
			game.sails[0].wind = game.b.safety.wind;
			for (int tick = 0; tick < 2250; ++tick) { game.step(1./30); }
			const auto& costs = game.b.safety.costs;
			check("deck clearance test has eight launches", game.sent[0], 8, 8);
			check("deck clearance test measures sustained flight", costs.exposure, 400, 600);
			check("formation clears carrier, peers and terrain",
				costs.hullContact + costs.overlap + costs.terrain, 0, 0);
		}
		for (int stage : {7,8})
		{
			lab::CarrierScenario game(lab::Scenario::Defense, 41, 0, true);
			game.b.useHierarchy();
			hierarchy_training::Course course(game,stage,41,false);
			const int expected = stage == 7 ? 8 : 12;
			check("defense starts with the game wave", game.b.count(true), expected, expected);
			check("no rival carrier in defense", !game.b.hierarchy->hasRival && !game.over(), 1, 1);
			for (int tick = 0; tick < 450; ++tick) { game.step(1./30); }
			check("defense launches from the player carrier", game.sent[0], 1, 40);
			check("no opponent bay releases in defense", game.sent[1], 0, 0);
			bool validTasks = true;
			for (int id : game.ids)
			{
				const auto* d = game.b.drone(id);
				if (d && game.b.commander.assigned(d->wing()) == Mission::Strike) { validTasks = false; }
			}
			check("no strike against a missing carrier", validTasks, 1, 1);
		}
		for (int stage : {5,6})
		{
			const unsigned seed = 82000000 + stage*10000;
			lab::Duel game(seed,0,true);
			game.b.useHierarchy();
			hierarchy_training::Course course(game,stage,seed,false);
			for (int i = 0; i < 450; ++i)
			{
				if (i%30 == 0) { course.tick(game); }
				game.step(1./30);
			}
			const auto& f = game.b.safety.costs;
			check("formation measured all eight drones",f.exposure,119.,121.);
			check("formation stays clear of hull and peers",f.hullContact+f.overlap,0,0);
		}
	}
	{
		Battle b(42);
		b.useFleet();
		check("fleet disabled outside duel dispatch", b.dispatch(10, 80, 0, 100), 0, 0);
		b.startDuel({});
		check("deck preparation", b.dispatch(5, 80, 0, 100), 0, 0);
		check("first learned launch", b.dispatch(1, 80, 0, 100), 8, 8);
		check("queue reserved", b.dispatch(15, 8, 8, 100), 0, 0);
		check("no depleted launches", b.dispatch(1, 0, 0, 100), 0, 0);
		check("no launches after loss", b.dispatch(1, 8, 0, 0), 0, 0);
		check("partial bay", b.dispatch(1, 3, 0, 100), 3, 3);
		auto& link = b.team.link;
		auto resting = link;
		auto busy = link;
		check("hold with a patrol in the air", resting.dispatch(20, 8, 72, 0, 0, 100), 0, 0);
		check("reinforce in an active game", busy.dispatch(20, 8, 72, 0, 24, 100), 8, 8);
		std::vector<Pilot> squad{ {1, {}, {150,0,0}}, {2, {}, {160,0,0}}, {3, {}, {160,0,0}} };
		std::map<int,Order> orders{ {1,{}}, {2,{}}, {3,{}} };
		const auto predict = [&](bool silent)
		{
			link.silent = silent;
			link.broadcast(squad,orders);
			std::array<float,Moves> logits{};
			link.condition(squad[0], {&squad[1], &squad[2]}, 2, (1<<Moves)-1, logits.data());
			return logits;
		};
		const auto before = predict(false);
		const auto muted = predict(true);
		squad[1].fuel = .1;
		check("peer state changes message", before != predict(false), 1, 1);
		check("blocked peer state does not leak", muted == predict(true) && link.packets.empty(), 1, 1);
		std::set<int> group{17};
		squad[0].targets = &group;
		check("assignment reaches actor even when peer channel is off", muted != predict(true), 1, 1);
		b.useJointStack();
		check("legacy stack clears link", !link.enabled, 1, 1);
	}
	std::puts("the player's orders");
	{
		// Two groups of six far out, ahead and to the right, against three wings.
		Battle b(1);
		b.cameras = false;
		b.ship.at = { 0, 0, 2500 };
		b.ship.velocity = { 150, 0, 0 };
		for (int i = 0; i < 12; ++i) { b.attack(i < 6 ? Vec{ 28000, i * 100., 2500 } : Vec{ i * 100., 28000, 2500 }, i < 6 ? Vec{ -1, 0, 0 } : Vec{ 0, -1, 0 }, true, i); }
		std::vector<int> own;
		for (int i = 0; i < 24; ++i) { own.push_back(b.launch(i, b.ship.at, { 0, 150, 0 })); }
		const auto run = [&](double seconds) { for (double t = 0; t < seconds; t += 1. / 30)
			{
				b.ship.at = b.ship.at + b.ship.velocity * (1. / 30);
				b.advance(1. / 30);
			}
		 };
		const auto on = [&](int wing, Role role)
		{
			double n = 0;
			for (const int id : own) { const Drone* d = b.drone(id); n += d && d->wing() == wing && d->order.role == role; }
			return n;
		};
		run(3);
		check("two groups are told apart", double(b.commander.threats.size()), 2, 2);
		check("too far out to go by itself", on(0, Role::Spread) + on(1, Role::Spread) + on(2, Role::Spread), 0, 0);
		b.order(0, Mission::Intercept, 9);
		b.order(1, Mission::Escort);
		b.advance(1. / 30);
		check("sent wing reacts within one frame, its two guards stay", on(0, Role::Spread), 6, 6);
		const Drone* first = b.drone(own[0]);
		check("it goes for the group pointed at", double(first->order.target), 7, 12);
		b.order(0, Mission::Intercept, 2);
		b.advance(1. / 30);
		check("and changes over at once", double(first->order.target), 1, 6);
		run(20);
		check("escort holds while the free wing goes", on(1, Role::Form), 8, 8);
		check("free wing went out", on(2, Role::Form), 0, 2);
		b.order(2, Mission::Return);
		run(90); // from up to 24 km away
		int landed = 0;
		for (int i = 16; i < 24; ++i) { landed += !b.drone(own[i]); }
		check("returning wing is in the bay", landed, 7, 8);
	}
	std::puts("gun rounds");
	{
		// Fired across the path of a target that keeps its course.
		const Vec me{ 0, 0, 3000 }, mine{ 0, 300, 0 }, there{ 500, 0, 3000 }, theirs{ 0, -250, 60 };
		const auto miss = [&](const Vec& aim)
		{
			Round r{ me, mine + aim * 1000 };
			double closest = 1e9;
			for (double t = .001; t < 1; t += .001)
			{
				flyRound(r, .001);
				closest = std::min(closest, length(r.at - (there + theirs * t)));
			}
			return closest;
		};
		check("led shot passes within m", miss(leadShot(me, mine, there, theirs)), 0, 1.5);
		check("aimed straight at it misses by m", miss({ 1, 0, 0 }), 100, 400);
		Round r{ me, mine + Vec{ 1000, 0, 0 } };
		for (int i = 0; i < 100; ++i) { flyRound(r, .01); }
		check("keeps the shooter's own motion, m sideways in a second", r.at.y, 200, 300);
		check("slows down m/s", r.velocity.x, 700, 900);
		check("falls m", 3000 - r.at.z, 3.5, 5.5);
	}
	std::puts("radar");
	{
		Radar radar;
		std::mt19937 random(3);
		Contact c{ 7, { 60000, 0, 2500 }, { -240, 0, 0 } };
		double now = 0, found = 0, wrong = 0, drift = 0;
		int looks = 0;
		for (; c.at.x > 5000; now += .2)
		{
			c.at = c.at + c.velocity * .2;
			radar.scan(now, { 0, 0, 2500 }, { c }, random);
			const auto t = radar.tracks.find(7);
			if (t != radar.tracks.end() && !found) { found = c.at.x; }
			if (c.at.x < 20000)
			{
				++looks;
				wrong += length(t->second.at - c.at);
				drift += length(t->second.velocity - c.velocity);
			}
		}
		check("first seen at m", found, 30000, 40000);
		check("position error within 20 km, m", wrong / looks, 1, 40);
		check("speed error within 20 km, m/s", drift / looks, 0, 40);
		radar.scan(now, { 0, 0, 2500 }, {}, random);
		check("a target shot down leaves the scope", double(radar.tracks.size()), 0, 0);
	}
	std::puts("raid plans");
	{
		std::mt19937 random(1);
		for (int p = 0; p < Plans; ++p)
		{
			const auto all = raid(Plan(p), 30, random);
			check("raid size", double(all.size()), 30, 30);
			check("half of them strikers", double(std::count_if(all.begin(), all.end(), [](const Raider& r) { return r.striker; })), 15, 15);
		}
	}

	std::puts("learned stack");
	{
		Battle b(13);
		check("default team uses rules", b.team.net == nullptr, 1, 1);
		check("default pilot", b.pilot.rollGain, 4, 4);
		b.useLearnedStack();
		check("automatic orders use normal range", b.commander.adviceReach, 1, 1);
		check("commander loaded", b.commander.policy == Commander::Learned, 1, 1);
		check("team loaded without exploration", b.team.net == &Battle::learnedTeam() && !b.team.explore, 1, 1);
		check("pilot loaded", b.pilot.rollGain == Battle::learnedPilot().rollGain, 1, 1);
		Vec v{ 220, 0, 0 };
		Attitude a;
		for (int i = 0; i < 1200; ++i)
		{
			flyDrone(v, a, { 0, 240, 0 }, 1. / 60, true, 1, b.pilot);
			if (i == 299)
			{
				check("velocity aligned with target after 5 s", v.y / length(v), .999, 1.000001);
			}
		}
		check("velocity error after 20 s including speed recovery, m/s", length(v - Vec{ 0, 240, 0 }), 0, 1);
	}

	std::puts("joint policy");
	{
		Battle b(42);
		b.useJointStack();
		check("joint commander changed", b.commander.policy != Commander::Learned, 1, 1);
		check("joint team changed", b.team.net && b.team.net->weights != Battle::learnedTeam().weights, 1, 1);
		check("joint pilot loaded", b.pilot.network != nullptr, 1, 1);
		if (!b.pilot.network) { return 1; }
		check("pilot differs from warm start", b.pilot.network->weights != control::warmStart(b.pilot).weights, 1, 1);
		Vec v{ 220, 0, 0 };
		Attitude a;
		for (int i = 0; i < 1200; ++i) { flyDrone(v, a, { 0, 240, 0 }, 1. / 60, true, 1, b.pilot); }
		check("joint pilot turn and speed recovery, m/s", length(v - Vec{ 0, 240, 0 }), 0, 1);
		// A zero actor must command zero rates even with a large heading error.
		NeuralPilot zero;
		b.pilot.network = &zero;
		a = {};
		v = { 220, 0, 0 };
		flyDrone(v, a, { 0, 300, 0 }, 1. / 60, true, 1, b.pilot);
		check("no hidden teacher steering", std::abs(a.roll) + std::abs(a.pitch), 0, 0);
		check("zero thrust coasts", v.x, 219, 220);
		b.useLearnedStack();
		check("CEM restores non-neural pilot", !b.pilot.network, 1, 1);
	}
	{
		// Check the complete Gaussian policy loss derivative, including hidden weights.
		auto actor = control::warmStart(Battle::learnedPilot());
		control::Step s{};
		s.x.fill(.1f);
		NeuralPilot::Layer h;
		const auto mean = actor.run(s.x, h);
		for (int j = 0; j < 3; ++j) { s.raw[j] = mean[j] + .5f * control::Sigma[j]; }
		s.logp = control::logDensity(s.raw, mean);
		NeuralPilot::Weights grad{};
		control::backward(actor, s.x, h, control::lossGradient(s, mean, 1), grad);
		const auto loss = [&] { return -std::exp(control::logDensity(s.raw, actor.run(s.x, h)) - s.logp); };
		double worst = 0;
		for (size_t i = 0; i < grad.size(); ++i)
		{
			float& w = actor.weights[i];
			const float old = w, eps = .0003f;
			w = old + eps;
			const double up = loss();
			w = old - eps;
			const double down = loss();
			w = old;
			worst = std::max(worst, std::abs((up - down) / (2 * eps) - grad[i]) / (1 + std::abs(grad[i])));
		}
		check("PPO gradient error", worst, 0, .01);
		s.logp -= 1;
		check("PPO positive advantage upper clip", control::lossGradient(s, mean, 1) == control::Action{}, 1, 1);
		s.logp += 2;
		check("PPO negative advantage lower clip", control::lossGradient(s, mean, -1) == control::Action{}, 1, 1);
	}

	std::puts("random initialization and single-loss optimization");
	{
		Battle b(72);
		b.useJointStack();
		const auto* previous = b.pilot.network;
		b.useScratchStack();
		check("scratch policies installed", b.team.net && b.pilot.network && previous != b.pilot.network, 1, 1);
		if (!b.pilot.network || !b.team.net) { return 1; }
		check("scratch path uses default geometry", b.pilot.pathGain == PilotPolicy{}.pathGain, 1, 1);
		const auto initial = scratch::initialPilot();
		check("initialization reproducible", initial == scratch::initialPilot(), 1, 1);
		const scratch::Stack random(scratch::assemble(initial));
		check("scratch command updated", random.command != b.commander.policy, 1, 1);
		check("scratch team updated", random.team.weights != b.team.net->weights, 1, 1);
		const auto base = evaluate(random.pilot(), 2710000, 64);
		const auto trained = evaluate(b.pilot, 2710000, 64);
		check("held-out tracking error vs random", trained.error / base.error, 0, .9);
		for (double sign : { -1., 1. })
		{
			Vec v{ 220, 0, 0 }, desired{ 0, sign * 240, 0 };
			Attitude a;
			for (int t = 0; t < 1200; ++t) { flyDrone(v, a, desired, 1. / 60, true, 1, b.pilot); }
			check("scratch turn after 20 s, m/s", length(v - desired), 0, 12);
		}
		// One optimizer step must propagate a single scalar to all three blocks.
		scratch::Vector w(scratch::Count, 0), scale(w.size(), 1);
		scratch::Search optimizer(35);
		optimizer.step(w, scale, 64, .1f, .01f, [](const auto& x, unsigned)
		{
			return x.front() - x[scratch::Commands] + x[scratch::Motor];
		});
		check("one scalar, three gradient signs", w.front() < 0 && w[scratch::Commands] > 0 && w[scratch::Motor] < 0, 1, 1);
	}

	std::puts("robust flight and ablation");
	{
		Battle b(41);
		b.useScratchStack();
		const auto original = robust::fly(b.pilot, 5501000, 64, 1.5);
		b.useRobustStack();
		const auto tuned = robust::fly(b.pilot, 5501000, 64, 1.5);
		check("stress mean altitude deviation vs scratch", tuned.altitude / original.altitude, 0, 1);
		check("stress turn rate variation vs scratch", tuned.slew / original.slew, 0, 1);
		check("stress recovery within horizon", tuned.recovery, .5, 11.99);
		const auto observe = [&](bool mask)
		{
			Team t;
			t.net = b.team.net;
			t.maskFriends = mask;
			t.explore = true;
			std::mt19937 rng(9);
			std::map<int, Order> orders{ {1, {Role::Engage, 10}}, {2, {Role::Engage, 10}} };
			t.direct(1, {}, {{1, {}, {220,0,0}, 3, true}, {2, {0,120,0}, {210,0,0}, 3, true}},
				{{10, {750,0,0}, {-180,0,0}}}, orders, rng);
			return t.log.at(0);
		};
		const auto full = observe(false), masked = observe(true);
		double seen = 0, hidden = 0, changed = 0;
		for (int i = 0; i < Team::Seen; ++i)
		{
			if (24 <= i && i < 24 + 8 * Team::Friends)
			{
				seen += std::abs(full.view[i]);
				hidden += std::abs(masked.view[i]);
			}
			else { changed += std::abs(full.view[i] - masked.view[i]); }
		}
		check("neighbour slots populated", seen, .01, 24);
		check("masked neighbours hidden", hidden, 0, 0);
		check("other inputs intact", changed, 0, 0);
		check("same legal moves", full.allowed == masked.allowed, 1, 1);
		robust::Environment env(8, 1.5);
		for (int n = 1; n <= 3; ++n)
		{
			std::vector<Contact> contacts{ {n, {}, {}} };
			env.apply(contacts);
			check("delayed observation", contacts.empty() ? 0 : contacts.front().id, n == 3, n == 3);
		}
	}

	// The tank: used up faster at speed, and whoever runs low lands before it is empty.
	{
		Battle b(3);
		b.ship.at = { 0, 0, 2500 };
		b.ship.velocity = { 150, 0, 0 };
		int home = 0, drones = 8;
		double least = 1, at60 = 1, longest = 0;
		for (int i = 0; i < drones; ++i) { b.launch(i, b.ship.at, { 0, i % 2 ? 150. : -150., 0 }); }
		for (double t = 0; t < 1800 && home < drones; t += 1. / 30)
		{
			b.ship.at = b.ship.at + b.ship.velocity * (1. / 30);
			b.advance(1. / 30);
			for (const Event& e : b.events) { home += e.kind == Event::Landed; }
			for (int id = 1; id <= drones; ++id)
			{
				if (const Drone* d = b.drone(id)) { least = std::min(least, d->fuel); }
			}
			if (std::abs(t - 60) < .02) { at60 = least; }
			longest = t;
		}
		check("fuel after a minute in formation", at60, .85, .97);
		check("drones home for fuel", home, drones, drones);
		check("after s", longest, 500, 1500);
		check("with some left", least, .01, .2);
	}

	// One missile coming head on at 600 m/s, fired at by a drone that points `off` degrees away from it.
	const auto miss = [](const RocketType& type, double off)
	{
		constexpr double Step = 1. / 60;
		const double a = off * 3.14159265358979 / 180;
		Rocket r{ &type };
		Vec at{ 0, 0, 2500 }, velocity{ 300 * std::cos(a), 300 * std::sin(a), 0 }, target{ 5000, 0, 2500 };
		const Vec moving{ -600, 0, 0 };
		double least = 1e9;
		for (double t = 0; t < 12 && !r.spent(); t += Step)
		{
			const Vec apart = target - at;
			r.fly(at, velocity, &target, moving, Step, length(apart) > 1000);
			target = target + moving * Step;
			const Vec change = target - at - apart;
			if (r.armed()) { least = std::min(least, length(apart + change * std::clamp(-dot(apart, change) / dot(change, change), 0., 1.))); }
		}
		return least;
	};
	check("9G straight ahead, miss m", miss(Sidewinder9G, 0), 0, Rocket::Fuse);
	check("9G can not turn 60 degrees in time, miss m", miss(Sidewinder9G, 60), 100, 1e9);
	check("9X fired sideways on the data link, miss m", miss(Sidewinder9X, 90), 0, Rocket::Fuse);

	const int games = argc > 1 ? std::atoi(argv[1]) : 60;
	const char* names[] = { "mass", "feint", "pincer", "flank" };
	std::printf("raids of 30, %d games each: won %%, hull, drones left, enemies left, seconds\n", games);
	for (const int own : { 32, 64 })
	{
		double won = 0;
		for (int p = 0; p < Plans; ++p)
		{
			const Score s = play(own, 30, Plan(p), games);
			won += s.won / Plans;
			std::printf("     %d drones, %-7s %4.0f%% %5.0f %5.1f %5.1f %5.0f\n", own, names[p], s.won * 100, s.hull, s.left, s.foes, s.time);
		}
		check(own == 32 ? "32 drones are too few, share won" : "64 drones hold, share won", won, own == 32 ? .05 : .85, own == 32 ? .8 : 1.001);
	}
	std::printf("%s\n", failures ? "FAILED" : "ALL PASSED");
	return failures != 0;
}
