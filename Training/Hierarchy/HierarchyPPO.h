#pragma once
#include "../../Tests/Backprop.h"
#include "../../Tests/ControlPPO.h"
#include "FlightCurriculum.h"
#include <chrono>
#include <stdexcept>

namespace hierarchy_training
{
using namespace flight;
using Scores = Hierarchy::Scores;

// Replay the senders' observations with the CURRENT parameters on every PPO epoch.
// Saving only the old context would prevent gradients reaching query/key/value.
struct Attention
{
	const FleetPolicy::Exchange& x;
	FleetPolicy::Packet self{}, peer[Team::Friends]{};
	FleetPolicy::Message context{};
	double share[Team::Friends]{};

	void forward(const FleetPolicy& net, Scores& logits)
	{
		for (int i = 0; i < Moves; ++i) { logits[i] += float(net.goal[i][x.mission]); }
		if (!x.count) { return; }
		self = net.encode(x.own);
		double sum = 0;
		for (int n = 0; n < x.count; ++n)
		{
			peer[n] = net.encode(x.peers[n]);
			sum += share[n] = std::exp(FleetPolicy::product(self.query, peer[n].key) / 2.);
			for (int k = 0; k < FleetPolicy::Channels; ++k) { context[k] += share[n] * peer[n].value[k]; }
		}
		for (int i = 0; i < Moves; ++i) { logits[i] += float(FleetPolicy::product(net.receive[i], context) / sum); }
		for (double& v : context) { v /= sum; }
		for (double& v : share) { v /= sum; }
	}

	void backward(const FleetPolicy& net, const Scores& dy, FleetPolicy& g) const
	{
		FleetPolicy::Message dc{};
		for (int i = 0; i < Moves; ++i)
		{
			g.goal[i][x.mission] += dy[i];
			for (int k = 0; k < FleetPolicy::Channels; ++k)
			{
				g.receive[i][k] += dy[i] * context[k];
				dc[k] += dy[i] * net.receive[i][k];
			}
		}
		for (int n = 0; n < x.count; ++n)
		{
			const auto& msg = peer[n];
			const double ds = .5 * share[n] * (FleetPolicy::product(dc, msg.value) - FleetPolicy::product(dc, context));
			for (int k = 0; k < FleetPolicy::Channels; ++k)
			{
				const double q = self.query[k], key = msg.key[k], value = msg.value[k];
				for (int j = 0; j < FleetPolicy::Features; ++j)
				{
					g.queries[k][j] += ds * key * (1 - q*q) * x.own[j];
					g.keys[k][j] += ds * q * (1 - key*key) * x.peers[n][j];
					g.values[k][j] += dc[k] * share[n] * (1 - value*value) * x.peers[n][j];
				}
			}
		}
	}
};

// One centralized value per simulated second, measured BEFORE any action in that interval.
// It can see both teams' private reserves and hulls. No actor receives this object.
using Global = std::array<float, 32>;
using Values = std::array<float, 4>; // reward, separation, stability, intervention
struct Window
{
	Global state{};
	Values value{}, advantage{}, target{}, signal{};
	double exposure = 0;
	std::vector<Hierarchy::Choice> command;
	std::vector<Team::Step> tactics;
	std::vector<FleetPolicy::Exchange> radio;
	std::vector<control::Step> motor;
};

inline Global observe(const lab::CarrierScenario& game, int stage)
{
	const auto& b = game.b;
	Global state{float(game.now / 300), float(game.hull[0] / 100), float(game.hull[1] / 100),
		game.stock[0] / 80.f, game.stock[1] / 80.f, game.pending[0] / 16.f, game.pending[1] / 16.f,
		b.count(false) / 40.f, b.count(true) / 40.f, b.inbound() / 12.f, b.kills / 80.f,
		game.isDuel() ? float(length(b.rival.at - b.ship.at) / 20000) : 0.f, float(b.ship.at.z / 5000),
		float(length(b.ship.velocity) / 200), float(b.radar.tracks.size() / 40.),
		float(b.team.link.cooldown / 20.), float(b.hierarchy->groupSize / 8.)};
	for (int id : game.ids)
	{
		const Drone* d = b.drone(id);
		if (d && !d->hostile) { state[17 + int(b.commander.assigned(d->wing()))] += 1.f / 40; }
	}
	const auto& sky = b.safety;
	const auto rates = sky.costs.rates({});
	for (int i = 0; i < 3; ++i) { state[24+i] = rates[i]; }
	state[27] = float(length(sky.wind)/20.);
	state[28] = float(sky.gust/10.);
	state[29] = float(b.team.link.silent);
	state[30] = stage / 8.f;
	state[31] = float(sky.variability);
	return state;
}

inline double score(const lab::CarrierScenario& game)
{
	const auto& b = game.b;
	const double lost = 80 - game.stock[0] - b.count(false);
	const double lead = (std::max(0., game.hull[0]) - std::max(0., game.hull[1])) / 100.;
	return lead + .35 * (b.kills - lost) / 80. - .025 * game.sent[0] / 80.
		+ .1 * b.downed / 80. + double(game.isDuel() && game.hull[1] <= 0) - double(game.hull[0] <= 0);
}

struct Rollout
{
	std::vector<Window> steps;
	std::vector<double> tickMs;
	int peak = 0;
	double total = 0, error = 0;
	FlightCosts flight;
	int launches = 0, packets = 0, changed = 0;
};

enum class Probe { Off, Full, Silent, RuleAssignment, RuleWorker };

inline Rollout play(lab::Scenario scenario, const FleetModel& model, const Net* critic, unsigned seed, int seconds, bool silent, int stage,
	Probe probe = Probe::Off)
{
	if (critic && probe != Probe::Off) { throw std::logic_error("benchmark cannot sample training actions"); }
	if (probe == Probe::Silent) { silent = true; }
	lab::CarrierScenario game(scenario, seed, 0, true);
	game.counting = false;
	Battle& b = game.b;
	b.useHierarchy(&model, silent);
	if (probe == Probe::RuleAssignment)
	{
		b.commander.detachPlanner();
		b.commander.policy = {};
	}
	if (probe == Probe::RuleWorker) { b.team.net = nullptr; }
	Course course(game,stage,seed,silent);
	std::mt19937 random(seed ^ 0xf1ee7u);
	control::Trace trace(seed ^ 0x33221u);
	// One airframe per episode samples the shared motor; every other aircraft uses its mean.
	trace.slot = int(seed % (stage < 7 ? unsigned(course.count) : 2u));
	if (critic)
	{
		b.hierarchy->sampler = &random;
		b.team.explore = true;
		b.controlTrace = &trace;
	}
	Rollout r;
	int windows = 0;
	double before = score(game);
	for (int t = 0; t < seconds && !game.over(); ++t)
	{
		Window w;
		course.tick(game);
		const auto prior = b.safety.costs;
		if (critic)
		{
			w.state = observe(game,stage);
			Net::Pass p;
			critic->run(w.state.data(), p);
			std::copy_n(p.y.begin(),w.value.size(),w.value.begin());
		}
		for (int i = 0; i < 30 && !game.over(); ++i)
		{
			if (probe == Probe::Off) { game.step(1. / 30); continue; }
			using Clock = std::chrono::steady_clock;
			const auto start = Clock::now();
			game.step(1. / 30);
			r.tickMs.push_back(std::chrono::duration<double,std::milli>(Clock::now()-start).count());
			r.peak = std::max(r.peak,b.count(false)+b.count(true));
		}
		const double after = score(game);
		const double wanted = std::min(40., 8. + b.radar.tracks.size());
		const double patrol = game.now >= 8 ? .002 * std::abs(b.count(false) - wanted) / 40. : 0;
		const auto costs = b.safety.costs.rates(prior);
		w.exposure = b.safety.costs.exposure - prior.exposure;
		const double error = stage < 7 ? course.error(game) : 0.;
		r.error += error;
		++windows;
		const double reward = stage < 7 ? -.01 * std::min(5.,error / (stage < 5 ? 60. : 200.)) : after - before - patrol;
		w.signal = {float(reward),costs[0],costs[1],costs[2]};
		before = after;
		r.total += reward;
		if (!critic) { continue; }
		w.command.swap(b.hierarchy->decisions);
		w.tactics.swap(b.team.log);
		w.radio.swap(b.team.exchanges);
		w.motor.swap(trace.path);
		if (w.tactics.size() != w.radio.size()) { throw std::logic_error("unaligned radio trace"); }
		r.steps.push_back(std::move(w));
	}
	r.flight = b.safety.costs;
	r.error /= std::max(1,windows);
	r.launches = game.sent[0];
	r.packets = b.team.link.deliveries;
	r.changed = b.team.link.changed;
	if (!critic) { return r; }
	Values next{}, gae{};
	float tracking = 0;
	if (!game.over())
	{
		Net::Pass p;
		const auto state = observe(game,stage);
		critic->run(state.data(), p);
		std::copy_n(p.y.begin(),next.size(),next.begin()); // bootstrap time limits
	}
	for (auto it = r.steps.rbegin(); it != r.steps.rend(); ++it)
	{
		auto& w = *it;
		for (int i = 0; i < 4; ++i)
		{
			const float delta = w.signal[i] + .995f * next[i] - w.value[i];
			gae[i] = delta + .995f * .97f * gae[i];
			w.target[i] = w.value[i] + gae[i];
		}
		w.advantage = gae;
		next = w.value;
		for (auto s = w.motor.rbegin(); s != w.motor.rend(); ++s)
		{
			tracking = s->reward + .97f * tracking;
			s->advantage = tracking;
		}
	}
	return r;
}

// The move and speed form one joint categorical action. Other decisions have one head.
inline Scores policyGradient(const Scores& y, int mask, int first, int second, float old,
	float advantage, float scale)
{
	Scores prob{}, dy{};
	float logp = 0, entropy[2]{};
	const int heads = second < 0 ? 1 : 2;
	for (int h = 0; h < heads; ++h)
	{
		const int lo = h ? Moves : 0, hi = heads == 2 && !h ? Moves : 10;
		float peak = -1e30f, sum = 0;
		for (int j = lo; j < hi; ++j) { if (mask & (1 << j)) { peak = std::max(peak, y[j]); } }
		for (int j = lo; j < hi; ++j) { if (mask & (1 << j)) { sum += prob[j] = std::exp(y[j] - peak); } }
		for (int j = lo; j < hi; ++j)
		{
			prob[j] /= sum;
			if (prob[j] > 0) { entropy[h] -= prob[j] * std::log(prob[j]); }
		}
		logp += y[h ? second : first] - peak - std::log(sum);
	}
	const float ratio = std::exp(std::clamp(logp - old, -20.f, 20.f));
	const bool clipped = (advantage > 0 && ratio > 1.2f) || (advantage < 0 && ratio < .8f);
	for (int j = 0; j < 10; ++j)
	{
		if (!(mask & (1 << j))) { continue; }
		const int head = heads == 2 && j >= Moves;
		if (!clipped) { dy[j] = -advantage * ratio * (float(j == first || j == second) - prob[j]); }
		if (prob[j] > 0) { dy[j] += .002f * prob[j] * (std::log(prob[j]) + entropy[head]); }
		dy[j] *= scale;
	}
	return dy;
}

struct Normalizer
{
	double sum = 0, squares = 0;
	size_t n = 0;
	void add(float x) { sum += x; squares += double(x) * x; ++n; }
	float operator()(float x) const
	{
		const double mean = sum / n;
		return float((x - mean) / std::sqrt(std::max(0., squares / n - mean * mean) + 1e-8));
	}
};

inline std::vector<float> pack(FleetPolicy& policy)
{
	std::vector<float> flat;
	policy.visitCommunication([&](auto& row) { for (double x : row) { flat.push_back(float(x)); } });
	return flat;
}

struct Optimizer
{
	Net critic{int(Global{}.size()), 4};
	Costs multiplier{.25f,.25f,.25f}, observed{};
	float constrained(const Window& w) const
	{
		float result = w.advantage[0];
		for (int i = 0; i < 3; ++i) { result -= multiplier[i] * w.advantage[i+1]; }
		return result;
	}
	Adam director, worker, motor, attention, value;
	explicit Optimizer(std::mt19937& rng)
	{
		std::normal_distribution<float> normal(0, .05f);
		for (float& v : critic.weights) { v = normal(rng); }
	}

	// One objective per minibatch: clipped command + tactical + motor losses,
	// entropy regularization and centralized value regression. No optimizer step
	// occurs until all gradients have been computed against the same snapshot.
	void update(FleetModel& model, std::vector<Rollout>& batch, std::mt19937& rng, bool rewardOnly)
	{
		std::vector<Window*> order;
		Normalizer team, track;
		double duration = 0;
		observed = {};
		for (auto& episode : batch)
			for (auto& w : episode.steps)
			{
				order.push_back(&w);
				duration += w.exposure;
				for (int k = 0; k < 3; ++k) { observed[k] += float(w.exposure * w.signal[k+1]); }
				for (const auto& s : w.motor) { track.add(s.advantage); }
			}
		if (order.empty()) { throw std::runtime_error("empty rollout"); }
		// Projected dual ascent once per rollout, never once per replay epoch.
		if (duration > 0)
		{
			for (int k = 0; k < 3; ++k)
			{
				observed[k] /= float(duration);
				multiplier[k] = rewardOnly ? 0.f : std::clamp(multiplier[k] + .1f * (observed[k] / budgets[k] - 1.f),0.f,20.f);
			}
		}
		for (const auto* w : order) { team.add(constrained(*w)); }
		constexpr size_t batchSize = 96;
		for (int epoch = 0; epoch < 4; ++epoch)
		{
			std::shuffle(order.begin(), order.end(), rng);
			for (size_t begin = 0; begin < order.size(); begin += batchSize)
			{
				const size_t end = std::min(order.size(), begin + batchSize);
				FleetModel g;
				std::vector<float> gv(critic.size());
				size_t commands = 0, actions = 0, motors = 0, consents = 0;
				for (size_t i = begin; i < end; ++i)
				{
					for (const auto& c : order[i]->command)
					{
						if (c.view[34 + Hierarchy::Consent]) { ++consents; } else { ++commands; }
					}
					actions += order[i]->tactics.size();
					motors += order[i]->motor.size();
				}
				for (size_t i = begin; i < end; ++i)
				{
					const Window& w = *order[i];
					const float advantage = team(constrained(w));
					Net::Pass pass;
					critic.run(w.state.data(), pass);
					Values error{};
					for (int k = 0; k < 4; ++k) { error[k] = (pass.y[k] - w.target[k]) / float(end-begin); }
					back(critic, w.state.data(), pass, error.data(), gv);
					for (const auto& c : w.command)
					{
						model.director.run(c.view.data(), pass);
						for (int j = 0; j < 10; ++j) { pass.y[j] += c.prior[j]; }
						const float weight = c.view[34 + Hierarchy::Consent] ? .5f / consents : 1.f / commands;
						const auto dy = policyGradient(pass.y, c.mask, c.action, -1, c.logp, advantage, weight);
						back(model.director, c.view.data(), pass, dy.data(), g.director.weights);
					}
					for (size_t j = 0; j < w.tactics.size(); ++j)
					{
						const auto& s = w.tactics[j];
						const auto input = s.inputs();
						model.worker.run(input.data(), pass);
						Attention radio{w.radio[j]};
						radio.forward(model.messages, pass.y);
						const auto dy = policyGradient(pass.y, s.allowed, s.move, Moves + s.pace, s.chance, advantage, 1.f / actions);
						back(model.worker, input.data(), pass, dy.data(), g.worker.weights);
						radio.backward(model.messages, dy, g.messages);
					}
					for (const auto& s : w.motor)
					{
						NeuralPilot::Layer hidden;
						const auto mu = model.motor.run(s.x, hidden);
						const float gain = (.5f * advantage + .5f * track(s.advantage)) / motors;
						control::backward(model.motor, s.x, hidden, control::lossGradient(s, mu, gain), g.motor.weights);
					}
				}
				if (commands + consents) { director.step(model.director.weights, g.director.weights, 3e-4f); }
				if (actions)
				{
					worker.step(model.worker.weights, g.worker.weights, 6e-5f);
					auto weights = pack(model.messages);
					attention.step(weights, pack(g.messages), 3e-4f);
					size_t offset = 0;
					model.messages.visitCommunication([&](auto& row) { for (auto& x : row) { x = weights.at(offset++); } });
				}
				if (motors) { motor.step(model.motor.weights, g.motor.weights, 2e-5f); }
				value.step(critic.weights, gv, 5e-4f);
			}
		}
	}
};
}
