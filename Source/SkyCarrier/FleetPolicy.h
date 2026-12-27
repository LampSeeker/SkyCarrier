#pragma once

#include "Commander.h"
#include <algorithm>
#include <cmath>
#include <deque>

namespace flight
{
// A residual policy for the six-action JointStack actor. The fleet trainer and
// the game share this layout. No online gradients or mutable global state.
struct FleetPolicy
{
	static constexpr int Features = 8, Channels = 4, Actions = 6;
	static constexpr size_t Size = std::tuple_size_v<Commander::Policy> + Features +
		3 * Features * Channels + Actions * (Channels + 3);
	using Input = std::array<double, Features>;
	using Message = std::array<double, Channels>;
	using Projection = std::array<Input, Channels>;
	struct Packet { Message key, value, query; Input local; };
	struct Exchange
	{
		Input own{};
		std::array<Input, 3> peers{};
		int count = 0, mission = 0;
	};
	Commander::Policy command{};
	Input launch{};
	Projection keys{}, values{}, queries{};
	std::array<Message, Actions> receive{};
	std::array<std::array<double, 3>, Actions> goal{};

	template<class Visit>
	void visit(Visit f)
	{
		f(command);
		f(launch);
		visitCommunication(f);
	}

	template<class Visit>
	void visitCommunication(Visit f)
	{
		for (auto& row : keys) { f(row); }
		for (auto& row : values) { f(row); }
		for (auto& row : queries) { f(row); }
		for (auto& row : receive) { f(row); }
		for (auto& row : goal) { f(row); }
	}

	template<size_t N>
	static double product(const std::array<double,N>& a, const std::array<double,N>& b)
	{
		double sum = 0;
		for (size_t i = 0; i < N; ++i) { sum += a[i] * b[i]; }
		return sum;
	}

	Packet encode(const Pilot& p, const Order& order) const
	{
		const Input local{ 1., p.fuel, p.health / 3., length(p.velocity) / 300.,
			p.velocity.z / 200., double(order.role == Role::Defend),
			double(order.role == Role::Cover), double(p.targets && !p.targets->empty()) };
		return encode(local);
	}

	Packet encode(const Input& local) const
	{
		Packet packet;
		packet.local = local;
		for (int i = 0; i < Channels; ++i)
		{
			packet.key[i] = std::tanh(product(keys[i], local));
			packet.query[i] = std::tanh(product(queries[i], local));
			packet.value[i] = std::tanh(product(values[i], local));
		}
		return packet;
	}
};

struct FleetLink
{
	FleetPolicy weights;
	bool enabled = false, silent = false;
	double cooldown = 6, launchScore = 0;
	int sorties = 0, holds = 0, decisions = 0, deliveries = 0, changed = 0;
	std::map<int, FleetPolicy::Packet> packets;
	int delayTicks = 0, dropped = 0;
	double loss = 0;
	std::mt19937 channel{41};
	std::map<int, FleetPolicy::Packet> local;
	std::deque<std::map<int, FleetPolicy::Packet>> queue;

	// Policy chooses hold or launch. Check bay capacity and the game limit
	// independently of the policy. Manual calls still use the normal queue.
	int dispatch(double dt, int flying, int stock, int pending, int contacts, double hull)
	{
		cooldown -= dt;
		if (cooldown > 0 || pending || stock <= 0 || flying >= 40 || hull <= 0) { return 0; }
		const FleetPolicy::Input state{ 1., flying / 40., stock / 80., contacts / 40.,
			hull / 100., double(flying == 0), double(contacts == 0), double(contacts > flying) };
		launchScore = FleetPolicy::product(weights.launch, state);
		if (launchScore <= 0) { cooldown = 2; ++holds; return 0; }
		cooldown = 14;
		++sorties;
		return std::min({8, stock, 40 - flying});
	}

	void broadcast(const std::vector<Pilot>& pilots, const std::map<int, Order>& orders)
	{
		packets.clear();
		local.clear();
		if (silent) { queue.clear(); return; }
		// Take one snapshot before any agent replaces its provisional order.
		for (const Pilot& p : pilots)
		{
			const auto i = orders.find(p.id);
			if (i != orders.end()) { packets.emplace(p.id, weights.encode(p, i->second)); }
		}
		if (delayTicks || loss > 0)
		{
			local = packets;
			if (loss > 0)
			{
				std::erase_if(packets, [&](const auto&)
				{
					const bool lost = std::uniform_real_distribution<>(0,1)(channel) < loss;
					dropped += lost;
					return lost;
				});
			}
			queue.push_back(std::move(packets));
			packets.clear();
			if (queue.size() > size_t(delayTicks)) { packets = std::move(queue.front()); queue.pop_front(); }
		}
		else { queue.clear(); }
	}

	void condition(const Pilot& p, const std::vector<const Pilot*>& peers, int limit,
		int mask, float* logits, FleetPolicy::Exchange* record = nullptr)
	{
		++decisions;
		const int mission = !p.targets ? 0 : p.targets->empty() ? 1 : 2;
		if (record) { *record = {}; record->mission = mission; }
		for (int i = 0; i < FleetPolicy::Actions; ++i) { logits[i] += float(weights.goal[i][mission]); }
		// Only remote keys and values traverse the channel. Queries are current.
		const auto& own = delayTicks || loss > 0 ? local : packets;
		const auto self = own.find(p.id);
		if (silent || self == own.end()) { return; }
		if (record) { record->own = self->second.local; }
		FleetPolicy::Message context{};
		double total = 0;
		for (const Pilot* peer : peers)
		{
			if (limit <= 0) { break; }
			const auto source = packets.find(peer->id);
			if (peer->id == p.id || source == packets.end()) { continue; }
			const auto& msg = source->second;
			if (record && record->count < int(record->peers.size())) { record->peers[record->count++] = msg.local; }
			const double weight = std::exp(FleetPolicy::product(self->second.query, msg.key) / 2.);
			for (int j = 0; j < FleetPolicy::Channels; ++j) { context[j] += weight * msg.value[j]; }
			total += weight;
			--limit;
			++deliveries;
		}
		if (total == 0) { return; }
		const auto choice = [&]()
		{
			int best = 0; // Rules is always legal
			for (int i = 1; i < FleetPolicy::Actions; ++i)
				if ((mask & (1 << i)) && logits[i] > logits[best]) { best = i; }
			return best;
		};
		const int isolated = choice();
		for (int i = 0; i < FleetPolicy::Actions; ++i)
			logits[i] += float(FleetPolicy::product(weights.receive[i], context) / total);
		changed += choice() != isolated;
	}
};
}
