#include "Commander.h"

#include <algorithm>

namespace flight
{
std::vector<Threat> groups(const Vec& home, const std::vector<Contact>& contacts)
{
	std::vector<Threat> all;
	std::vector<const Contact*> left;
	for (const Contact& c : contacts) { left.push_back(&c); }
	while (!left.empty())
	{
		// Everyone within GroupGap of a member belongs to the group.
		std::vector<const Contact*> group{ left.back() };
		left.pop_back();
		for (size_t i = 0; i < group.size(); ++i)
		{
			const Vec at = group[i]->at;
			const auto near = std::partition(left.begin(), left.end(), [&](const Contact* c) { return length(c->at - at) > Commander::GroupGap; });
			group.insert(group.end(), near, left.end());
			left.erase(near, left.end());
		}
		Threat t;
		for (const Contact* c : group)
		{
			const double range = length(c->at - home);
			t.contacts.insert(c->id);
			t.at = t.at + c->at * (1. / double(group.size()));
			t.range = std::min(t.range, range);
			t.eta = std::min(t.eta, range / std::max(dot(c->velocity, home - c->at) / std::max(range, 1.), 50.));
		}
		all.push_back(t);
	}
	std::sort(all.begin(), all.end(), [](const Threat& a, const Threat& b) { return a.eta < b.eta; });
	return all;
}

std::vector<Raider> carrierWave(int wave, std::mt19937& random)
{
	const Plan plan = wave < 3 ? Plan::Mass : Plan(random() % Plans);
	auto arrivals = raid(plan, std::min(6 + wave * 2, 30), random);
	for (auto& arrival : arrivals)
	{
		const Vec horizontal{arrival.at.x, arrival.at.y, 0};
		arrival.at = arrival.at + horizontal * (Tactics::Forward / length(horizontal));
	}
	return arrivals;
}

void Commander::order(int wing, Mission mission, int focus)
{
	wishes.erase(wing);
	if (mission == Mission::Auto) { return; }
	Wish wish{ mission, {} };
	if (mission == Mission::Intercept)
	{
		for (const Threat& t : threats)
		{
			if (wish.group.empty() || t.contacts.count(focus)) { wish.group = t.contacts; }
		}
	}
	wishes[wing] = wish;
}

Mission Commander::mission(int wing) const
{
	const auto wish = wishes.find(wing);
	return wish == wishes.end() ? Mission::Auto : wish->second.mission;
}

void Commander::think(const std::vector<Pilot>& pilots)
{
	advice.clear();
	if (planner) { planner->plan(*this, pilots); return; }
	if (threats.empty() || policy == Policy{}) { return; }
	struct Wing { Vec at; int count = 0; };
	std::map<int, Wing> wings;
	double own = 0, foes = 0, held = 0;
	for (const Pilot& p : pilots)
	{
		if (!p.free || wishes.count(p.wing)) { continue; }
		Wing& w = wings[p.wing];
		w.at = w.at + p.at;
		++w.count;
		++own;
	}
	for (const Threat& t : threats) { foes += double(t.contacts.size()); }
	std::vector<double> sent(threats.size());
	const auto score = [&](int from, const std::array<double, Facts>& facts)
	{
		double sum = 0;
		for (int i = 0; i < Facts; ++i) { sum += policy[from * Facts + i] * facts[i]; }
		return sum;
	};
	for (auto& [wing, w] : wings)
	{
		const Vec at = w.at * (1. / w.count);
		const std::array<double, Facts> battle{ 1, std::log(own / foes), std::min(threats[0].eta / 100, 2.), double(threats.size() - 1) / 3, held / own };
		double best = 0; // choosing for itself
		int choice = -2;
		if (const double s = score(0, battle); s > best) { best = s; choice = -1; }
		for (size_t i = 0; i < threats.size(); ++i)
		{
			const Threat& t = threats[i];
			const double size = double(t.contacts.size());
			const double s = score(1, battle) + score(2, { t.range / 20000, length(t.at - at) / 20000, size / foes, std::min(sent[i] / size, 3.), i == 0 ? 1. : 0. });
			if (s > best) { best = s; choice = int(i); }
		}
		if (choice == -1)
		{
			advice[wing] = { Mission::Escort, {} };
			held += w.count;
		}
		else if (choice >= 0)
		{
			advice[wing] = { Mission::Intercept, threats[choice].contacts };
			sent[choice] += w.count;
		}
	}
}

void Commander::direct(double now, const Vec& home, std::vector<Pilot>& pilots, const std::vector<Contact>& contacts)
{
	threats = groups(home, contacts);
	std::set<int> flying;
	for (const Contact& c : contacts) { flying.insert(c.id); }
	for (auto wish = wishes.begin(); wish != wishes.end();)
	{
		std::erase_if(wish->second.group, [&](int id) { return !flying.count(id); });
		if (wish->second.mission == Mission::Intercept && wish->second.group.empty()) { wish = wishes.erase(wish); }
		else { ++wish; }
	}
	if (planner)
	{
		for (auto& [wing, wish] : advice)
		{
			if (wish.mission != Mission::Intercept) { continue; }
			std::erase_if(wish.group, [&](int id) { return !flying.count(id); });
			if (wish.group.empty()) { thought = -100; }
		}
	}
	if (now - thought >= ThinkPeriod)
	{
		thought = now;
		think(pilots);
	}
	for (Pilot& p : pilots)
	{
		auto wish = wishes.find(p.wing);
		const bool automatic = wish == wishes.end();
		if (automatic)
		{
			wish = advice.find(p.wing);
			if (wish == advice.end()) { continue; }
		}
		const bool out = wish->second.mission == Mission::Intercept;
		p.targets = out ? &wish->second.group : &nobody;
		p.reach = out ? (automatic ? adviceReach : Reach) : 1;
		p.free = p.free && (out || wish->second.mission == Mission::Escort);
	}
}

std::vector<Raider> raid(Plan plan, int count, std::mt19937& random)
{
	std::uniform_real_distribution<> height(50, 500);
	std::vector<Raider> all;
	// A loose line, `bearing` degrees to the right of the bow.
	const auto line = [&](int from, int to, double range, double bearing, auto striker)
	{
		const double a = bearing * 3.14159265358979 / 180;
		for (int i = from; i < to; ++i)
		{
			const double x = range + (i - from) % 3 * 150, y = ((i - from) - (to - from) / 2.) * 90;
			all.push_back({ { x * std::cos(a) - y * std::sin(a), x * std::sin(a) + y * std::cos(a), height(random) }, striker(i) });
		}
	};
	const double side = random() % 2 ? 1 : -1;
	const int third = count / 3, half = count / 2;
	const auto alternate = [](int i) { return i % 2 == 1; };
	switch (plan)
	{
	case Plan::Mass: // all at once from ahead
		line(0, count, 34000, 0, alternate);
		break;
	case Plan::Feint: // escorts draw the defenders out, the strikers follow from the side
		line(0, third, 34000, 0, [](int) { return false; });
		line(third, count, 42000, side * 50, [=](int i) { return i >= count - half; });
		break;
	case Plan::Pincer: // from both sides
		line(0, half, 34000, -50, alternate);
		line(half, count, 34000, 50, alternate);
		break;
	case Plan::Flank: // a fight ahead, strikers slip in from abeam
		line(0, count - third, 34000, 0, [=](int i) { return i < half - third; });
		line(count - third, count, 36000, side * 100, [](int) { return true; });
		break;
	}
	return all;
}

std::vector<Vec> salvo(int count, double range, std::mt19937& random)
{
	std::uniform_real_distribution<> any(-1, 1);
	const double turn = any(random) * 3.14159265358979;
	std::vector<Vec> all;
	for (int i = 0; i < count; ++i)
	{
		const double a = turn + i % 3 * 2.0943951023932, x = range + i / 3 * 200 + 50 * any(random), y = 250 * any(random);
		all.push_back({ x * std::cos(a) - y * std::sin(a), x * std::sin(a) + y * std::cos(a), 275 + 225 * any(random) });
	}
	return all;
}
}
