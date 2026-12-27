#pragma once

#include "Team.h"
#include <algorithm>
#include <istream>
#include <ostream>
#include <iomanip>
#include <string>

namespace flight
{
// Inference owns a snapshot. The centralized value network only exists in the trainer.
struct FleetModel
{
	static constexpr int Inputs = 40;
	bool scratch = false;
	unsigned rounds = 0;
	Net director{Inputs, 10};
	Net worker{Team::Aware, Moves + Paces};
	NeuralPilot motor;
	FleetPolicy messages;

	// Extend the trained six-action actor without changing its initial move logits.
	void warm(const Team& team, const NeuralPilot& pilot)
	{
		messages = team.link.weights;
		motor = pilot;
		const Net& old = *team.net;
		auto dst = worker.weights.begin();
		auto src = old.weights.begin();
		for (int i = 0; i < Net::Hidden; ++i)
		{
			dst = std::copy_n(src, old.in, dst);
			src += old.in;
			dst = std::fill_n(dst,worker.in-old.in,0.f);
			*dst++ = *src++;
		}
		std::copy(src, old.weights.end(), dst);
		if (old.out == Moves) { worker.weights[worker.size() - (Paces - 1) * (Net::Hidden + 1) - 1] = 1; }
	}

	template<class F>
	void visit(F fn)
	{
		fn(director.weights);
		fn(worker.weights);
		fn(motor.weights);
		messages.visitCommunication(fn);
	}

	bool write(std::ostream& out) const
	{
		out << "SKY_FLEET_3 " << int(scratch) << ' ' << rounds << '\n' << std::setprecision(17);
		bool valid = true;
		auto copy = *this;
		copy.visit([&](const auto& row)
		{
			for (auto x : row) { valid &= std::isfinite(x) && std::abs(x) <= 100; out << x << '\n'; }
		});
		return valid && bool(out.flush());
	}

	bool read(std::istream& in)
	{
		std::string tag;
		if (!(in >> tag) || (tag != "SKY_FLEET_3" && tag != "SKY_FLEET_2")) { return false; }
		const bool legacy = tag == "SKY_FLEET_2";
		FleetModel next;
		if (legacy) { next.worker = Net(Team::Full, Moves + Paces); }
		if (!(in >> next.scratch >> next.rounds)) { return false; }
		bool valid = true;
		next.visit([&](auto& row)
		{
			for (auto& x : row)
			{
				if (!(in >> x) || !std::isfinite(x) || std::abs(x) > 100) { valid = false; return; }
			}
		});
		if (!valid || (in >> tag) || !in.eof()) { return false; }
		if (legacy)
		{
			Net old = std::move(next.worker);
			next.worker = Net(Team::Aware,Moves + Paces);
			Team prior;
			prior.net = &old;
			prior.link.weights = next.messages;
			next.warm(prior,next.motor);
		}
		*this = std::move(next);
		return true;
	}
};

struct Hierarchy final : Commander::Planner
{
	enum Head { Launch, Helm, Task, GroupSize, Consent, Tempo };
	using View = std::array<float, FleetModel::Inputs>;
	using Scores = std::array<float, 10>;
	struct Choice
	{
		View view;
		Scores prior;
		int mask, action;
		float logp;
	};
	FleetModel model;
	std::mt19937* sampler = nullptr;
	std::vector<Choice> decisions;
	View common{};
	double bank = 0, climb = 0, power = .7, steerTimer = 0;
	int groupSize = 8, lastCount = 0, revisions = 0;
	bool regroup = false;
	bool formationWorkers = true;
	bool hasRival = false;
	double formationTimer = 0;
	std::map<int, Mission> previous;

	// The same masked distribution drives game argmax and on-policy sampling.
	int pick(Head head, View view, int mask, Scores prior)
	{
		if (model.scratch) { prior = {}; }
		view[34 + int(head)] = 1;
		Net::Pass pass;
		model.director.run(view.data(), pass);
		int best = -1;
		for (int i = 0; i < 10; ++i)
		{
			if (!(mask & (1 << i))) { continue; }
			pass.y[i] += prior[i];
			if (best < 0 || pass.y[i] > pass.y[best]) { best = i; }
		}
		if (!sampler) { return best; }
		Scores odds{};
		float total = 0;
		for (int i = 0; i < 10; ++i)
			if (mask & (1 << i)) { total += odds[i] = std::exp(pass.y[i] - pass.y[best]); }
		const int action = std::discrete_distribution<int>(odds.begin(), odds.end())(*sampler);
		decisions.push_back({view, prior, mask, action, std::log(odds[action] / total)});
		return action;
	}

	void observe(double dt, int flying, int stock, int pending, int contacts, int incoming,
		double hull, const Vec& velocity, const Vec& relative, double altitude, double helm)
	{
		const double scale = std::max(1., length(relative) * length(velocity));
		common = {float(flying / 40.), float(stock / 80.), float(pending / 16.), float(contacts / 40.),
			float(incoming / 12.), float(hull / 100.), float(length(relative) / 20000.),
			float(dot(velocity, relative) / scale), float(cross(velocity, relative).z / scale),
			float(altitude / 5000.), float(length(velocity) / 200.), model.scratch ? 0.f : float(helm)};
		formationTimer -= dt;
		if (formationTimer <= 0 && flying >= 2 && !pending)
		{
			formationTimer = 12;
			View formation = common;
			formation[13] = groupSize / 8.f;
			const int size = 2 << pick(GroupSize, formation, 7, {0,.2f,.8f});
			if (size != groupSize) { groupSize = size; regroup = true; }
		}
		steerTimer -= dt;
		if (steerTimer > 0) { return; }
		steerTimer = 2;
		const int turn = pick(Helm, common, 0x7f, {1,0,0,0,0,0,0});
		constexpr double turns[] = {0,-.35,.35,0,0,0,0};
		bank = std::clamp((model.scratch ? 0. : helm) + turns[turn], -.65, .65);
		climb = turn == 3 ? .4 : turn == 4 ? -.4 : 0.;
		power = turn == 5 ? .56 : turn == 6 ? .84 : .7;
	}

	int launch(FleetLink& link, double dt, int flying, int stock, int pending, int contacts, double hull)
	{
		link.cooldown -= dt;
		const int room = std::min(stock, 40 - flying);
		if (link.cooldown > 0 || pending || room <= 0 || hull <= 0) { return 0; }
		const FleetPolicy::Input v{1., flying / 40., stock / 80., contacts / 40., hull / 100.,
			double(flying == 0), double(contacts == 0), double(contacts > flying)};
		link.launchScore = FleetPolicy::product(link.weights.launch, v);
		constexpr int sizes[] = {0,1,2,4,8,12,16};
		int mask = 1;
		Scores prior{};
		for (int i = 1; i < 7; ++i)
		{
			if (sizes[i] > room) { break; }
			mask |= 1 << i;
			prior[i] = float(2 * link.launchScore - .18 * std::abs(sizes[i] - std::min(room, 8)));
		}
		const int count = sizes[pick(Launch, common, mask, prior)];
		if (count == 0) { ++link.holds; link.cooldown = 2; return 0; }
		lastCount = count;
		++link.sorties;
		View after = common;
		after[12] = lastCount / 16.f;
		const int size = pick(GroupSize, after, 7, {0,.2f,.8f});
		groupSize = 2 << size;
		formationTimer = 12;
		regroup = true;
		constexpr double waits[] = {8,14,20};
		link.cooldown = waits[pick(Tempo, after, 7, {0,.8f,0})];
		return lastCount;
	}

	void plan(Commander& commander, const std::vector<Pilot>& pilots) override
	{
		struct Status { int n = 0, ready = 0; double fuel = 0, health = 0; Vec at{}; };
		std::map<int, Status> wings;
		for (const auto& p : pilots)
		{
			if (commander.mission(p.wing) != Mission::Auto) { continue; }
			auto& w = wings[p.wing];
			++w.n;
			w.ready += p.free;
			w.fuel += p.fuel;
			w.health += p.health;
			w.at = w.at + p.at;
		}
		int escort = 0, defense = 0, reserve = 0, strike = 0;
		std::array<int, 4> sent{};
		std::map<int, Mission> next;
		for (const auto& [wing, w] : wings)
		{
			const auto old = previous.find(wing);
			const Mission last = old == previous.end() ? Mission::Auto : old->second;
			if (last == Mission::Return)
			{
				// Finish the trip before this lane can be used for another sortie.
				next[wing] = last;
				commander.recommend(wing, last);
				continue;
			}
			if (!w.ready) { continue; }
			View x = common;
			x[12] = w.n / 8.f;
			x[13] = float(w.fuel / w.n);
			x[14] = float(w.health / (3 * w.n));
			x[15] = float(wing) / 10;
			x[16] = float(escort) / 40;
			x[17] = float(defense) / 40;
			x[18] = float(reserve) / 40;
			x[19] = float(strike) / 40;
			x[20] = int(last) / 6.f;
			// Actions 6..9 refer to the current radar groups, never persistent entity IDs.
			constexpr Mission tasks[] = {Mission::Auto, Mission::Escort, Mission::Defense,
				Mission::Reserve, Mission::Return, Mission::Strike};
			Scores prior{0, escort ? -.1f : .65f, common[4] > 0 && !defense ? 1.3f : -.3f,
				!reserve && common[0] > .7f ? .75f : -.4f, x[13] < .22f ? 2.f : -2.f,
				!strike && common[0] >= .5f ? .8f : -.3f};
			// The last non-group action requires a second carrier.
			int mask = hasRival ? 63 : 31;
			for (int i = 0; i < 4 && i < int(commander.threats.size()); ++i)
			{
				const auto& group = commander.threats[i];
				x[21 + 3*i] = float(length(group.at - w.at * (1. / w.n)) / 20000.);
				x[22 + 3*i] = float(group.contacts.size() / 40.);
				x[23 + 3*i] = sent[i] / 40.f;
				prior[i+6] = 1.f - .065f * sent[i] - .12f * i;
				mask |= 1 << (i+6);
			}
			const int a = pick(Task, x, mask, prior);
			const Mission mission = a < 6 ? tasks[a] : Mission::Intercept;
			if (a >= 6) { sent[a-6] += w.n; }
			escort += (mission == Mission::Escort) * w.n;
			defense += (mission == Mission::Defense) * w.n;
			reserve += (mission == Mission::Reserve) * w.n;
			strike += (mission == Mission::Strike) * w.n;
			revisions += mission != last;
			next[wing] = mission;
			commander.recommend(wing, mission, a - 6);
		}
		previous = std::move(next);
	}

	// A worker can withhold a game action. Physics and cooldown checks remain authoritative.
	int consent(Mission task, const Pilot& p, const Order& order, int ammo, bool primary, bool secondary)
	{
		if (task == Mission::Return || task == Mission::Reserve || task == Mission::Defense) { return 0; }
		if (order.target < 0 && task != Mission::Strike && order.role == Role::Form) { return 0; }
		const int mask = 1 | (primary ? 2 : 0) | (secondary ? 4 : 0) | (primary && secondary ? 8 : 0);
		if (mask == 1) { return 0; }
		View local{};
		local[0] = float(p.fuel);
		local[1] = p.health / 3.f;
		local[2] = float(length(p.velocity) / 300.);
		local[3] = ammo / 2.f;
		local[4] = int(task) / 6.f;
		local[5] = int(order.role) / 9.f;
		local[6] = float(order.target >= 0);
		local[7] = float(primary);
		local[8] = float(secondary);
		return pick(Consent, local, mask, {0,.4f,.2f,1});
	}
};
}
