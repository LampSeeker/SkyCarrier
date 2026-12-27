#include "Team.h"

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

double facing(const Vec& at, const Vec& velocity, const Vec& point) { return dot(unit(velocity), unit(point - at)); }
}

void Net::run(const float* x, Pass& pass) const
{
	const float* w = weights.data();
	const auto layer = [&w](const float* from, int n, float* to, int m, bool bend)
	{
		for (int j = 0; j < m; ++j)
		{
			float sum = w[n];
			for (int i = 0; i < n; ++i) { sum += w[i] * from[i]; }
			to[j] = bend ? std::tanh(sum) : sum;
			w += n + 1;
		}
	};
	layer(x, in, pass.a.data(), Hidden, true);
	layer(pass.a.data(), Hidden, pass.b.data(), Hidden, true);
	layer(pass.b.data(), Hidden, pass.y.data(), out, false);
}

void Team::direct(double now, const Vec& home, const std::vector<Pilot>& pilots, const std::vector<Contact>& contacts, std::map<int, Order>& orders, std::mt19937& random)
{
	if (!net) { return; }
	if (link.enabled) { link.broadcast(pilots, orders); }
	std::map<int, const Contact*> known;
	std::map<int, const Pilot*> flying;
	for (const Contact& c : contacts) { known[c.id] = &c; }
	for (const Pilot& p : pilots) { flying[p.id] = &p; }
	std::erase_if(memory, [&](const auto& m) { return !flying.count(m.first); });

	// Who has somebody on the tail, and how many are on each enemy.
	std::map<int, const Contact*> chased;
	for (const Pilot& p : pilots)
	{
		double nearest = Tactics::ThreatRange;
		for (const Contact& c : contacts)
		{
			const double range = length(c.at - p.at);
			if (range < nearest && facing(c.at, c.velocity, p.at) > .85 && facing(p.at, p.velocity, c.at) < .3)
			{
				nearest = range;
				chased[p.id] = &c;
			}
		}
	}
	std::map<int, int> on;
	for (const Pilot& p : pilots)
	{
		const auto m = memory.find(p.id);
		const int target = m != memory.end() && m->second.move != Move::Rules && now < m->second.until + .3 ? m->second.target : orders[p.id].target;
		orders[p.id].role == Role::Form ? 0 : ++on[target];
	}

	for (const Pilot& p : pilots)
	{
		Order& order = orders[p.id];
		const bool fighting = order.role == Role::Engage || order.role == Role::Bracket || order.role == Role::Cover || order.role == Role::Defend || order.role == Role::Spread;
		const auto told = known.find(order.target);
		const bool joining = p.joining && order.role == Role::Form && link.enabled && net->out > Moves;
		if (!p.free || p.health <= 1 || (!joining && (!fighting || told == known.end() || length(told->second->at - p.at) > Range)))
		{
			memory.erase(p.id);
			continue;
		}
		Memory& m = memory[p.id];
		if (joining != m.joining) { m = {}; m.joining = joining; }
		if (link.enabled && net->out > Moves && p.targets && !p.targets->empty() && !p.targets->count(m.target) &&
			m.move != Move::Evade && m.move != Move::Support && p.targets->count(order.target))
		{
			m.until = now;
		}
		const auto allowed = [&](const Contact& c) { return !p.targets || p.targets->count(c.id); }; // the commander's choice stands
		const Contact station{-1, p.station, {}};
		const Contact* main = joining ? &station : told->second;
		const Contact* free = nullptr;
		for (const Contact& c : contacts)
		{
			const double range = length(c.at - p.at);
			if (&c != main && allowed(c) && !on[c.id] && range < Range && (!free || range < length(free->at - p.at))) { free = &c; }
		}
		std::vector<const Pilot*> friends;
		for (const Pilot& q : pilots) { if (q.id != p.id && length(q.at - p.at) < Range) { friends.push_back(&q); } }
		std::sort(friends.begin(), friends.end(), [&](const Pilot* a, const Pilot* b) { return length(a->at - p.at) < length(b->at - p.at); });
		const Pilot* needy = nullptr;
		for (const Pilot* q : friends) { if (chased.count(q->id) && length(q->at - p.at) < 2500) { needy = q; break; } }
		const auto threat = chased.find(p.id);

		if (m.saving >= 0 && !chased.count(m.saving))
		{
			if (flying.count(m.saving)) { merit[p.id] += 1; }
			m.saving = -1;
		}
		if (now >= m.until)
		{
			// Everything as seen from the drone: ahead, right, up.
			const Vec ahead = unit(p.velocity), right = unit(cross({ 0, 0, 1 }, ahead)) * -1, up = cross(ahead, right) * -1;
			Step s{ p.id, {}, 0, 0, 0 };
			size_t n = 0;
			const auto put = [&](double v) { s.view[n++] = float(std::clamp(v, -3., 3.)); };
			const auto place = [&](const Vec& v, double scale) { put(std::tanh(dot(v, ahead) / scale)); put(std::tanh(dot(v, right) / scale)); put(std::tanh(dot(v, up) / scale)); };
			put(length(p.velocity) / 300 - 1);
			put(p.velocity.z / 200);
			put(p.health / 3.);
			put(threat != chased.end());
			put(length(p.at - home) / 10000);
			for (const Role r : { Role::Spread, Role::Bracket, Role::Engage, Role::Cover, Role::Defend }) { put(order.role == r); }
			place(main->at - p.at, 1500);
			place(main->velocity - p.velocity, 300);
			put(length(main->at - p.at) / 2000);
			put(on[main->id] / 4.);
			put(facing(main->at, main->velocity, p.at));
			put(free != nullptr);
			place(free ? free->at - p.at : Vec{}, 1500);
			put(contacts.size() / double(pilots.size()));
			for (int i = 0; i < Friends; ++i)
			{
				const Pilot* q = !maskFriends && i < int(friends.size()) ? friends[i] : nullptr;
				place(q ? q->at - p.at : Vec{}, 1000);
				place(q ? q->velocity - p.velocity : Vec{}, 300);
				put(q && chased.count(q->id));
				put(q && orders[q->id].target == main->id);
				if (q)
				{
					const auto mate = memory.find(q->id);
					s.beside[i * 2] = float((mate == memory.end() ? 0 : PaceSpeed[mate->second.pace]) / DroneSpeed);
					s.beside[i * 2 + 1] = float(q->fuel);
				}
			}
			put(needy != nullptr);
			place(needy ? chased[needy->id]->at - p.at : Vec{}, 1500);

			s.allowed = 1 << int(Move::Rules) | 1 << int(Move::Press) | 1 << int(Move::Flank) | (free ? 1 << int(Move::Free) : 0) | (needy ? 1 << int(Move::Support) : 0) | (threat != chased.end() ? 1 << int(Move::Evade) : 0);
			s.view[Seen] = float(p.fuel);
			s.flightState = p.flightState;
			if (joining)
			{
				// Stay on the normal approach, close up or rejoin from the side.
				s.allowed = 1 | (length(main->at-p.at) > 80 ? (1 << int(Move::Press)) | (1 << int(Move::Flank)) : 0);
			}
			const int paceMask = p.joining && p.fuel < .2 ? 7 : (1 << Paces) - 1;
			s.allowed |= paceMask << Moves;
			Net::Pass pass;
			const auto input = s.inputs();
			net->run(input.data(), pass);
			if (link.enabled)
			{
				static_assert(Friends == std::tuple_size_v<decltype(FleetPolicy::Exchange::peers)>);
				link.condition(p, friends, maskFriends ? 0 : Friends, s.allowed, pass.y.data(),
					explore ? &exchanges.emplace_back() : nullptr);
			}
			// The likeliest of the outputs `from` to `to`, or while exploring any, as likely as the network makes it.
			const auto choose = [&](int from, int to)
			{
				int best = from;
				for (int i = from; i < to; ++i) { if (s.allowed >> i & 1 && pass.y[i] > pass.y[best]) { best = i; } } // the first is always allowed
				if (!explore) { return best; }
				const float most = pass.y[best];
				float sum = 0;
				for (int i = from; i < to; ++i) { sum += s.allowed >> i & 1 ? std::exp(pass.y[i] - most) : 0; }
				float left = std::uniform_real_distribution<float>(0, sum)(random);
				for (int i = from; i < to; ++i)
				{
					if (!(s.allowed >> i & 1)) { continue; }
					best = i;
					left -= std::exp(pass.y[i] - most);
					if (left <= 0) { break; }
				}
				s.chance += pass.y[best] - most - std::log(sum);
				return best;
			};
			s.move = choose(0, Moves);
			if (net->out > Moves) { s.pace = choose(Moves, Moves + Paces) - Moves; }
			if (explore) { log.push_back(s); }
			if (histogram) { ++(*histogram)[s.move]; }
			m.move = Move(s.move);
			m.pace = s.pace;
			m.until = now + Period;
			m.saving = m.move == Move::Support ? needy->id : -1;
			m.target = m.move == Move::Free ? free->id : m.move == Move::Support ? chased[needy->id]->id : m.move == Move::Evade ? threat->second->id : main->id;
			if (watch)
			{
				Thought t{ p.id, s.move, m.target, {}, s.pace };
				float all = 0, most = -1e9f;
				for (int i = 0; i < Moves; ++i) { if (s.allowed >> i & 1) { most = std::max(most, pass.y[i]); } }
				for (int i = 0; i < Moves; ++i) { all += t.odds[i] = s.allowed >> i & 1 ? std::exp(pass.y[i] - most) : 0; }
				for (float& o : t.odds) { o /= all; }
				thoughts.push_back(t);
			}
		}

		if (joining)
		{
			const Vec gap = p.station - p.at;
			order.joinGain = m.move == Move::Press ? 1.25 : m.move == Move::Flank ? .85 : 1.;
			if (m.move == Move::Flank && length(gap) > 80)
			{
				order.stationOffset = unit(cross({0,0,1},gap)) * std::min(65.,length(gap)*.18) * (p.id%2 ? 1. : -1.);
			}
			order.speed = PaceSpeed[m.pace];
			continue;
		}
		const auto target = known.find(m.target);
		if (target == known.end())
		{
			m.until = 0; // it is gone, think again next time
			continue;
		}
		const Contact& t = *target->second;
		const Pilot* other = nullptr;
		int crowd = 0;
		for (const Pilot* q : friends)
		{
			if (orders[q->id].target != t.id) { continue; }
			++crowd;
			other = other ? other : q;
		}
		if (m.move != Move::Rules)
		{
			// Two on one target from different sides is what flanking is for, five on one or a near miss is not.
			if (other && crowd < 4 && std::max(length(p.at - t.at), length(other->at - t.at)) < 1500 && dot(unit(p.at - t.at), unit(other->at - t.at)) < .5) { merit[p.id] += .05; }
		}
		if (crowd >= 4 || (!friends.empty() && length(friends[0]->at - p.at) < 40)) { merit[p.id] -= .05; }

		switch (m.move)
		{
		case Move::Rules: break;
		case Move::Press: case Move::Free: case Move::Support:
			order = { Role::Engage, t.id, t.at, t.velocity };
			break;
		case Move::Flank:
		{
			const double range = length(t.at - p.at);
			const Vec side = unit(cross({ 0, 0, 1 }, t.at - p.at));
			const double way = other ? (dot(other->at - p.at, side) > 0 ? -1 : 1) : dot(p.velocity, side) > 0 ? 1 : -1;
			if (range < 600) { order = { Role::Engage, t.id, t.at, t.velocity }; } // round it, now shoot
			else { order = { Role::Bracket, t.id, t.at + t.velocity * std::min(range / (2 * DroneSpeed), 3.) + side * (way * .5 * range), t.velocity }; }
			break;
		}
		case Move::Evade:
			order = { Role::Defend, t.id, p.at + unit(t.at - p.at) * 1000 + Vec{ 0, 0, -250 }, {} };
			break;
		}
		order.speed = PaceSpeed[m.pace];
	}
}
}
