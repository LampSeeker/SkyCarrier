#pragma once
#include "FormationLab.h"

// Civil survey task. Only the training program has a centralized value function.
namespace formation::team
{
constexpr int Lanes=3, Markers=10, Total=Lanes*Markers*3, Finish=124*Hz;
constexpr double LinkRange=425, Pi=3.141592653589793;
using Actor=std::array<double,6>;
enum class Protocol { LocalBids, Frozen, Silent };
struct Bid { int id=-1, lane=-1; double priority=0; };
struct Agent
{
	int role=-1, previous=-1;
	bool camera=true, taken[Lanes]{};
	double battery=1, quality[Lanes]{}, startY=0, goalY=0;
	Actor view(int lane, double y, double target) const
	{
		const double travel=std::abs(y-target)/250;
		return {travel,quality[lane],double(previous==lane),travel*(1-battery),
			std::abs(target)/150,travel*travel};
	}
	// No global state or other agents' sensor readings enter the actor.
	Bid propose(int id, double y, const std::array<double,Lanes>& lanes, const Actor& w,
		std::mt19937* rng, Actor* grad) const
	{
		if (!camera || role>=0) { return {}; }
		double logits[Lanes]{}, peak=-1e30;
		int pick=-1;
		for (int j=0;j<Lanes;++j) if (!taken[j])
		{
			const auto f=view(j,y,lanes[j]);
			for (size_t k=0;k<w.size();++k) { logits[j]+=f[k]*w[k]; }
			if (logits[j]>peak) { peak=logits[j]; pick=j; }
		}
		if (pick<0) { return {}; }
		if (rng)
		{
			double total=0;
			for (int j=0;j<Lanes;++j)
			{
				logits[j]=taken[j]?0.:std::exp(logits[j]-peak);
				total+=logits[j];
			}
			pick=std::discrete_distribution<int>(logits,logits+Lanes)(*rng);
			if (grad) for (int j=0;j<Lanes;++j)
			{
				const auto f=view(j,y,lanes[j]);
				for (size_t k=0;k<w.size();++k) { (*grad)[k]+=f[k]*((j==pick)-logits[j]/total); }
			}
		}
		return {id,pick,quality[pick]+.25*battery-.002*std::abs(y-lanes[pick])};
	}
	void hear(int id,const std::array<Bid,Count>& inbox)
	{
		for (int lane=0;lane<Lanes;++lane)
		{
			Bid best;
			for (const auto& b:inbox)
				if (b.lane==lane && (best.id<0 || b.priority>best.priority ||
					(b.priority==best.priority && b.id<best.id))) { best=b; }
			if (best.id<0) { continue; }
			taken[lane]=true;
			if (best.id==id) { role=lane; }
		}
	}
};

struct Mission
{
	std::array<Agent,Count> agents{};
	std::array<std::array<double,Lanes>,3> lanes{};
	std::array<double,Total> quality{};
	std::array<Vec,Count> home{};
	int failed=-1, lostLane=-1, replacement=-1, failureLane=0, observed=0, duplicates=0, returned=0;
	int forcedFailure=-1; // Match the same physical sensor in paired evaluation runs.
	int sent=0, leg=0;
	double effort=0, data=0, homeError=0, minCharge=1;
	bool blackout(int tick) const { return tick>=23*Hz && tick<35*Hz; }
	bool done(const Course& c) const { return c.tick>=Finish; }
	bool success(const Course& c) const
	{
		return done(c) && returned==Count && observed>=Total*.95 && c.stats.gap>2*Radius &&
			c.stats.clear>0 && minCharge>0;
	}
	double cost(const Course& c) const
	{
		return 5*(1.-observed/double(Total))+2*(1.-data/Total)+duplicates*.02+
			effort*.15 + std::max(0.,12-c.stats.clear)*.1 + std::max(0.,40-c.stats.gap)*.05 +
			(Count-returned) + (minCharge<=0 ? 3 : 0);
	}
	void reset(Course& c,unsigned seed,bool hard)
	{
		*this=Mission{};
		std::mt19937 rng(seed^0x317au);
		std::uniform_real_distribution<double> u(-1,1);
		failureLane=int(rng()%Lanes);
		for (auto& strip:lanes)
			for (int j=0;j<Lanes;++j) { strip[j]=(j-1)*120+u(rng)*(hard?18:9); }
		for (int i=0;i<Count;++i)
		{
			auto& a=agents[i];
			a.battery=.86+.13*u(rng);
			for (auto& q:a.quality) { q=.78+.22*u(rng); }
			a.startY=a.goalY=(i-1.5)*65;
			auto& p=c.craft[i];
			home[i]={(1.5-i)*70,a.goalY,0};
			p.slot=home[i];
			p.pos=home[i]+Vec{u(rng)*10,u(rng)*12,u(rng)*5}*(hard?1.6:1.);
		}
		for (int j=0;j<2;++j)
		{
			const int k=int(rng()%2);
			c.towers[j]={{(9.5+12*j)*c.speed,(lanes[j][k]+lanes[j][k+1])*.5,0},hard?19.:16.};
		}
	}
	void negotiate(const Course& c,const Actor& w,Protocol protocol,std::mt19937* rng,Actor* grad)
	{
		for (auto& a:agents)
		{
			a.previous=a.role;
			a.startY=a.goalY;
			if (leg==0 || (protocol!=Protocol::Frozen && !blackout(c.tick)))
			{
				a.role=-1;
				for (bool& claimed:a.taken) { claimed=false; }
			}
		}
		if (!blackout(c.tick) && (leg==0 || protocol!=Protocol::Frozen))
		{
			for (int round=0;round<Lanes;++round)
			{
				std::array<Bid,Count> bids;
				for (int i=0;i<Count;++i)
					bids[i]=agents[i].propose(i,c.craft[i].pos.y,lanes[leg],w,rng,grad);
				// Fan out immutable messages. No global assignment or central tie breaker.
				for (int i=0;i<Count;++i)
				{
					std::array<Bid,Count> inbox{};
					for (int j=0;j<Count;++j)
						if (i==j || (protocol!=Protocol::Silent &&
							length(c.craft[i].pos-c.craft[j].pos)<=LinkRange))
						{
							inbox[j]=bids[j];
							sent+=i!=j && bids[j].lane>=0;
						}
					agents[i].hear(i,inbox);
				}
			}
		}
		for (int i=0;i<Count;++i)
		{
			auto& a=agents[i];
			a.goalY=a.role>=0 && a.camera ? lanes[leg][a.role] : 0.;
			if (leg==1 && a.camera && a.role==lostLane) { replacement=i; }
		}
	}
	// End the second turn 8 seconds before the gate so the formation can roll out.
	static Vec route(double t,double speed,Vec& forward)
	{
		const double omega=Pi/18, r=speed/omega;
		if (t<36) { forward={1,0,0}; return {speed*t,0,0}; }
		if (t>=54 && t<98) { forward={-1,0,0}; return {speed*(90-t),2*r,0}; }
		if (t>=116) { forward={1,0,0}; return {speed*(t-124),0,0}; }
		const double a=t<54 ? (t-36)*omega : Pi+(t-98)*omega;
		forward={std::cos(a),std::sin(a),0};
		return {(t<54?36*speed:-8*speed)+r*forward.y,r*(1-forward.x),0};
	}
	void scan(int i,Vec prev,Vec now,double speed)
	{
		const auto& a=agents[i];
		if (leg>=3 || !a.camera || a.role<0 || prev.x>=now.x) { return; }
		for (int n=0;n<Markers;++n)
		{
			const double x=speed*(12*leg+8.5+.23*n);
			if (prev.x>=x || now.x<x) { continue; }
			const double y=prev.y+(now.y-prev.y)*(x-prev.x)/(now.x-prev.x);
			if (std::abs(y-lanes[leg][a.role])>25) { continue; }
			auto& q=quality[(leg*Lanes+a.role)*Markers+n];
			if (q==0) { ++observed; } else { ++duplicates; }
			data+=std::max(0.,a.quality[a.role]-q);
			q=std::max(q,a.quality[a.role]);
		}
	}
	void advance(Course& c,const Actor& w,Protocol protocol=Protocol::LocalBids,std::mt19937* rng=nullptr,Actor* grad=nullptr)
	{
		if (done(c)) { return; }
		if (c.tick%(12*Hz)==0 && c.tick<=36*Hz)
		{
			leg=c.tick/(12*Hz);
			if (leg==1)
			{
				for (int i=0;i<Count;++i) if (agents[i].role==failureLane) { failed=i; break; }
				if (forcedFailure>=0) { failed=forcedFailure; }
				if (failed<0) { failed=0; }
				lostLane=agents[failed].role;
				agents[failed].camera=false;
			}
			if (leg<3) { negotiate(c,w,protocol,rng,grad); }
			else for (int i=0;i<Count;++i)
			{
				agents[i].startY=agents[i].goalY;
				agents[i].goalY=home[i].y;
			}
		}
		++c.tick;
		const Vec previous=c.forward;
		c.centre=route(c.time(),c.speed,c.forward);
		c.right={-c.forward.y,c.forward.x,0};
		const double t=std::clamp((c.time()-12*leg)/6.,0.,1.);
		const double blend=t*t*(3-2*t);
		c.error=0;
		for (int i=0;i<Count;++i)
		{
			auto& p=c.craft[i];
			auto& a=agents[i];
			const double y=a.startY+(a.goalY-a.startY)*blend;
			const Vec oldSlot=p.slot;
			p.slot=c.centre+c.forward*home[i].x+c.right*y;
			const Vec feed=(p.slot-oldSlot)*Hz;
			const Vec error=oldSlot-p.pos;
			const auto limit=[](double v){ return std::clamp(v,-42.,42.); };
			p.desired=feed+previous*limit(dot(error,previous)*.65)+c.right*limit(dot(error,c.right)*.65)+Vec{0,0,limit(error.z*.6)};
			const Vec before=p.pos;
			const Vec v=p.velocity;
			flight::flyDrone(p.velocity,p.attitude,p.desired,Dt,true,1,c.pilot);
			p.pos=p.pos+p.velocity*Dt;
			scan(i,before,p.pos,c.speed);
			const double work=Dt*(.002 + .00003*length(p.velocity-v)*Hz + (leg<3 && a.role>=0 && a.camera ? .001 : 0));
			a.battery-=work;
			minCharge=std::min(minCharge,a.battery);
			effort+=work;
			c.error+=length(p.pos-p.slot)/Count;
			for (int j=0;j<i;++j) { c.stats.gap=std::min(c.stats.gap,length(p.pos-c.craft[j].pos)); }
			for (const auto& tower:c.towers)
				c.stats.clear=std::min(c.stats.clear,std::hypot(p.pos.x-tower.pos.x,p.pos.y-tower.pos.y)-tower.radius-Radius);
			if (done(c))
			{
				const double miss=length(p.pos-home[i]);
				homeError=std::max(homeError,miss);
				returned+=miss<35;
			}
		}
	}
};
}
