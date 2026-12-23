#include "../Source/SkyCarrier/SurveyTeam.h"
#include "EvolutionSearch.h"
#include <fstream>
#include <filesystem>
#include <iomanip>
#include <stdexcept>

using namespace formation;
using namespace formation::team;
namespace fs=std::filesystem;
using State=std::array<double,8>;
struct Trial
{
	Actor grad{};
	State state{1};
	flight::MotionAudit audit;
	double cost=0, portion=0, quality=0, gap=0, clear=0, home=0, consumption=0;
	int passed=0,reassigned=0,duplicates=0,returned=0,failed=-1;
};
static Trial fly(unsigned seed,bool hard,const Actor& actor,Protocol protocol,unsigned noise=0,
	std::ostream* trace=nullptr,int failed=-1)
{
	Course c(seed,hard);
	Mission m;
	m.reset(c,seed,hard);
	Trial out;
	c.pilot.audit=&out.audit;
	// Privileged team features are available only to the training-time baseline.
	out.state[1]=(c.speed-170)/20;
	out.state[2]=hard;
	for (const auto& a:m.agents)
	{
		out.state[3]+=(a.battery-.86)*2;
		for (int j=0;j<Lanes;++j) { out.state[4+j]+=(a.quality[j]-.78); }
	}
	out.state[7]=m.failureLane-1;
	std::mt19937 random(noise);
	while (!m.done(c))
	{
		if (failed>=0 && c.tick==12*Hz) { m.forcedFailure=failed; }
		m.advance(c,actor,protocol,noise ? &random : nullptr,noise ? &out.grad : nullptr);
		if (trace && c.tick%3==0)
		{
			for (int i=0;i<Count;++i)
			{
				const auto& a=m.agents[i];
				const auto& p=c.craft[i];
				*trace<<c.time()<<','<<i<<','<<a.role<<','<<a.camera<<','<<m.blackout(c.tick)<<','<<p.pos.x<<','<<p.pos.y<<','
					<<p.pos.z<<','<<p.slot.x<<','<<p.slot.y<<','<<a.battery<<','<<m.observed<<','<<m.duplicates<<','<<m.sent<<','
					<<dot(p.velocity,p.attitude.nose)<<','<<std::atan2(p.attitude.nose.y,p.attitude.nose.x)<<'\n';
			}
		}
	}
	out.failed=m.failed;
	out.cost=m.cost(c); out.portion=m.observed/double(Total); out.quality=m.data/Total; out.duplicates=m.duplicates;
	out.consumption=m.effort/Count; out.home=m.homeError; out.gap=c.stats.gap; out.clear=c.stats.clear;
	out.returned=m.returned==Count; out.reassigned=m.replacement>=0 && m.lostLane>=0;
	out.passed=m.success(c);
	return out;
}
template<class W>
static void update(W& w,Adam& adam,const W& g,float lr)
{
	scratch::Vector grad(w.size()),delta(w.size());
	for (size_t i=0;i<w.size();++i) { grad[i]=float(g[i]); }
	adam.step(delta,grad,lr);
	for (size_t i=0;i<w.size();++i) { w[i]+=delta[i]; }
}
static Actor train(std::ostream& log)
{
	Actor w{},best{};
	State critic{1.5};
	Adam policyOpt,criticOpt;
	double low=1e9;
	log<<"epoch,value_mse,validation_cost,passed_of_48\n";
	for (int epoch=0;epoch<=100;++epoch)
	{
		double mse=0;
		if (epoch)
		{
			std::array<Trial,32> batch;
			scratch::parallel(32,[&](int i){ batch[i]=fly(110000+epoch*32+i,i%2,w,Protocol::LocalBids,epoch*32+i); });
			State vg{};
			Actor pg{};
			for (const auto& x:batch)
			{
				double baseline=0;
				for (size_t j=0;j<critic.size();++j) { baseline+=critic[j]*x.state[j]; }
				const double advantage=x.cost-baseline;
				mse+=advantage*advantage/batch.size();
				for (size_t j=0;j<vg.size();++j) { vg[j]-=advantage*x.state[j]/batch.size(); }
				for (size_t j=0;j<pg.size();++j) { pg[j]+=advantage*x.grad[j]/batch.size(); }
			}
			update(critic,criticOpt,vg,.035f);
			update(w,policyOpt,pg,.095f);
		}
		if (epoch%10) { continue; }
		std::array<Trial,48> val;
		scratch::parallel(48,[&](int i){val[i]=fly(150000+i,i%2,w,Protocol::LocalBids);});
		double avg=0; int ok=0;
		for (const auto& x:val) { avg+=x.cost/val.size(); ok+=x.passed; }
		if (!std::isfinite(avg+mse)) { throw std::runtime_error("invalid training result"); }
		if (avg<low) { low=avg; best=w; }
		log<<epoch<<','<<mse<<','<<avg<<','<<ok<<std::endl;
		std::printf("epoch %d validation %.4f pass %d/48\n",epoch,avg,ok);
	}
	return best;
}
int main(int argc,char** argv)
{
	if (argc!=2) { return 2; }
	const fs::path path(argv[1]);
	fs::create_directories(path);
	std::ofstream log(path/"training.csv"),weights(path/"actor.txt"),table(path/"summary.csv"),cases(path/"episodes.csv");
	const auto actor=train(log);
	for (auto v:actor) { weights<<std::setprecision(17)<<v<<",\n"; }
	table<<"mode,stress,n,pass,coverage,quality,duplicates,handovers,all_home,mean_charge_used,max_home_error_m,min_gap_m,min_clearance_m,min_forward_mps,peak_step_deg,reversed,flips,invalid,samples\n";
	cases<<"mode,stress,seed,failure,pass,coverage,quality,duplicates,handover,home,gap_m,clearance_m,home_error_m,charge_used\n";
	constexpr int N=256;
	for (bool hard:{false,true})
	{
		std::vector<int> failed(N,-1);
		for (int arm=0;arm<4;++arm)
		{
			const auto p=arm==1 ? Protocol::Frozen : arm==2 ? Protocol::Silent : Protocol::LocalBids;
			const char* name=arm==3?"initial":arm==0?"team":arm==1?"frozen":"silent";
			const Actor policy=arm==3 ? Actor{} : actor;
			std::vector<Trial> batch(N);
			scratch::parallel(N,[&](int i){ batch[i]=fly(160000+i,hard,policy,p,0,nullptr,failed[i]); });
			double cover=0,quality=0,dups=0,charge=0,miss=0,gap=1e9,clear=1e9,forward=1e9,peak=0;
			int ok=0,hand=0,home=0;
			long long reversals=0,flips=0,invalid=0,samples=0;
			for (int i=0;i<N;++i)
			{
				const auto& t=batch[i];
				if (arm==0) { failed[i]=t.failed; }
				if (failed[i]!=t.failed || !std::isfinite(t.cost)) { return 1; }
				ok+=t.passed; cover+=t.portion/N; quality+=t.quality/N; dups+=double(t.duplicates)/N;
				hand+=t.reassigned; home+=t.returned; charge+=t.consumption/N;
				miss=std::max(miss,t.home); gap=std::min(gap,t.gap); clear=std::min(clear,t.clear);
				forward=std::min(forward,t.audit.minForward); peak=std::max(peak,t.audit.maxStepDegrees);
				reversals+=t.audit.reversing; flips+=t.audit.flipped; invalid+=t.audit.invalid; samples+=t.audit.samples;
				cases<<name<<','<<hard<<','<<160000+i<<','<<t.failed<<','<<t.passed<<','<<t.portion<<','<<t.quality<<','<<t.duplicates<<','
					<<t.reassigned<<','<<t.returned<<','<<t.gap<<','<<t.clear<<','<<t.home<<','<<t.consumption<<'\n';
			}
			table<<name<<','<<hard<<','<<N<<','<<ok<<','<<cover<<','<<quality<<','<<dups<<','<<hand<<','<<home<<','<<charge<<','<<miss
				<<','<<gap<<','<<clear<<','<<forward<<','<<peak<<','<<reversals<<','<<flips<<','<<invalid<<','<<samples<<'\n';
			std::ofstream trace(path/(std::string(name)+(hard?"-stress.csv":"-normal.csv")));
			trace<<"t,id,lane,camera,blackout,x,y,z,tx,ty,charge,observed,duplicates,messages,forward_mps,yaw\n";
			fly(160000,hard,policy,p,0,&trace,failed[0]);
			if (!trace.flush() || invalid || flips || reversals) { return 1; }
		}
	}
	return table.flush() && cases.flush() && weights.flush() && log.flush() ? 0 : 1;
}
