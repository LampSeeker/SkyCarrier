#pragma once
#include "FormationPolicy.h"
#include <vector>

// Non-combat survey exercise. The same low-level pilot flies every comparison arm.
namespace formation::survey
{
constexpr int Leg = 13*Hz, Finish = 3*Leg, Transition = 6*Hz;
static_assert(Finish < Exit);
using Weights = std::array<double,8>;
struct Zone { double width, span; int ready; };
struct Option
{
	int shape;
	std::array<int, Count> order;
	Slots points;
	Weights features;
	double score(const Weights& w) const
	{
		double s = 0;
		for (size_t i=0; i<w.size(); ++i) { s += w[i]*features[i]; }
		return s;
	}
};
inline Slots geometry(int shape)
{
	if (shape==1) { return {{{120,0,0},{40,0,0},{-40,0,0},{-120,0,0}}}; }
	if (shape==2) { return {{{0,-150,0},{0,-50,0},{0,50,0},{0,150,0}}}; }
	return {{{90,-32.5,0},{0,-97.5,0},{0,32.5,0},{-90,97.5,0}}};
}
inline double clearance(Vec a, Vec b)
{
	const Vec d = b-a;
	return length(a+d*std::clamp(-dot(a,d)/std::max(1e-8,dot(d,d)),0.,1.));
}

struct Exercise
{
	Zone zones[3]{};
	Slots from = geometry(0), target = from;
	int shape = 0, leg = 0, changedAt = -Transition, switches = 0;
	int requests = 0, valid = 0, counts[3]{};
	double spanError = 0, boundary = 0, tracking = 0, worst = 0;
	double legError = 0, legExcess = 0;
	bool done(const Course& c) const { return c.tick >= Finish; }
	bool ready(const Course& c) const
	{
		return requests < 3 && c.tick == requests*Leg + zones[requests].ready;
	}
	void reset(Course& c, unsigned seed, bool challenge)
	{
		*this = Exercise{};
		std::mt19937 rng(seed ^ 0x4af15u);
		std::array<int,3> types{0,1,2};
		std::shuffle(types.begin(),types.end(),rng);
		for (int i=0; i<3; ++i)
		{
			const int kind = types[i];
			const double jitter = (double(rng()%1001)/1000.-.5)*(challenge ? 80 : 40);
			const double width = (kind==0 ? 94 : kind==1 ? 264 : 396) + jitter;
			const double span = std::clamp((kind==0 ? 24 : kind==1 ? 180 : 295) + jitter,0.,320.);
			// The last of four simulated acknowledgements releases this change.
			int ack = 0;
			for (int j=0; j<Count; ++j) { ack = std::max(ack, int(rng()%(challenge ? 17 : 6))); }
			zones[i] = {width,span,3*ack};
		}
		for (int i=0; i<Count; ++i)
		{
			auto& p = c.craft[i];
			p.pos = p.pos-p.slot+target[i];
			p.slot = target[i];
		}
		// This course measures a moving survey window, with no tower avoidance.
		for (auto& o : c.towers) { o.pos = {0,100000,0}; }
	}
	std::vector<Option> options(const Course& c) const
	{
		const auto& z = zones[requests];
		std::vector<Option> list;
		for (int k=0;k<3;++k)
		{
			const auto slots = geometry(k);
			std::array<int, Count> order{0,1,2,3};
			do
			{
				Option o{k,order,{},{}};
				double mean=0, longest=0, closest=1e6;
				for (int i=0;i<Count;++i)
				{
					o.points[i]=slots[order[i]];
					const auto delta = c.craft[i].pos-c.centre;
					const Vec current{dot(delta,c.forward),dot(delta,c.right),0};
					const double move = length(current-o.points[i]);
					mean += move/Count;
					longest = std::max(longest,move);
					for (int j=0;j<i;++j)
					{
						closest = std::min(closest,clearance(target[i]-target[j],o.points[i]-o.points[j]));
					}
				}
				if (closest < 36) { continue; }
				const double width = k==0 ? 195 : k==1 ? 0 : 300;
				o.features = {std::abs(width-z.span)/150, std::max(0.,width+12-z.width)/100,
					mean/150,longest/250,36/closest,double(k!=shape),double(k==1),double(k==2)};
				list.push_back(o);
			} while (std::next_permutation(order.begin(),order.end()));
		}
		return list;
	}
	// The reference prefers the closest useful swath that fits, then shorter travel.
	static size_t choose(const std::vector<Option>& list, const Weights* w)
	{
		constexpr Weights rules{-4,-16,-.6,-.25,-.2,-.15,0,0};
		const auto& scores = w ? *w : rules;
		size_t best=0;
		for (size_t i=1;i<list.size();++i)
			if (list[i].score(scores) > list[best].score(scores)) { best=i; }
		return best;
	}
	void accept(const Course& c, const Option& o)
	{
		if (!ready(c)) { return; }
		from = target; target = o.points;
		switches += shape!=o.shape; shape=o.shape; ++counts[shape];
		changedAt=c.tick; ++requests;
	}
	void advance(Course& c)
	{
		if (done(c)) { return; }
		leg=c.tick/Leg;
		const double t=std::clamp(double(c.tick+1-changedAt)/Transition,0.,1.);
		const double blend=t*t*(3-2*t);
		Slots slots;
		for (int i=0;i<Count;++i) { slots[i]=from[i]+(target[i]-from[i])*blend; }
		c.step(trained(Mode::Outage),Mode::Shared,&slots);
		tracking += c.error/Finish;
		// Score measured positions over the final three seconds of each survey leg.
		if (c.tick-leg*Leg <= Leg-3*Hz) { return; }
		double lo=1e6,hi=-1e6;
		for (const auto& p:c.craft)
		{
			const double y=dot(p.pos-c.centre,c.right);
			lo=std::min(lo,y); hi=std::max(hi,y);
		}
		const double miss=std::abs(hi-lo-zones[leg].span);
		const double excess=std::max(0.,std::max(hi,-lo)+Radius-zones[leg].width*.5);
		spanError+=miss/(9*Hz); boundary+=excess/(9*Hz);
		legError+=miss/(3*Hz); legExcess=std::max(legExcess,excess);
		worst=std::max(worst,excess);
		if (c.tick%Leg==0)
		{
			valid += legError<65 && legExcess==0;
			legError=legExcess=0;
		}
	}
	bool pass(const Course& c) const { return done(c) && valid==3 && c.stats.gap>2*Radius; }
	double loss(const Course& c) const
	{
		return spanError/70 + boundary/15 + tracking/80 + c.stats.effort*.01
			+ .03*switches + .25*(3-valid) + std::max(0.,40-c.stats.gap)/10 + (c.stats.gap<=2*Radius ? 5 : 0);
	}
};
}
