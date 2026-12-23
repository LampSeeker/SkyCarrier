#include "../Source/SkyCarrier/FormationLab.h"
#include "EvolutionSearch.h"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <numeric>
#include <string_view>

namespace fs = std::filesystem;
using namespace formation;

static Policy decode(const scratch::Vector& v)
{
	Policy w{};
	std::copy(v.begin(),v.end(),w.begin());
	return w;
}

static Summary episode(const Policy& w, Mode mode, unsigned seed, bool stress, std::ostream* trace = nullptr)
{
	Course course(seed, stress);
	if (trace)
	{
		*trace << "t,id,x,y,z,tx,ty,tz,heading,signal,shape,clearance,gap,offline,rejoined\n";
		for (int j = 0; j < 2; ++j)
		{
			const auto& o = course.towers[j];
			*trace << "0," << (-1-j) << ',' << o.pos.x << ',' << o.pos.y << ',' << o.radius << ",0,0,0,0,0,0,0,0,0,0\n";
		}
	}
	for (;;)
	{
		if (trace && course.tick % 3 == 0)
		{
			for (int i = 0; i < Count; ++i)
			{
				const auto& c = course.craft[i];
				if (!c.active) { continue; }
				*trace << course.time() << ',' << i << ',' << c.pos.x << ',' << c.pos.y << ',' << c.pos.z << ','
					<< c.slot.x << ',' << c.slot.y << ',' << c.slot.z << ',' << std::atan2(c.velocity.y,c.velocity.x) << ','
					<< c.signal << ',' << course.error << ',' << course.stats.clear << ',' << course.stats.gap << ','
					<< (mode == Mode::Outage && course.offline()) << ',' << course.stats.rejoined << '\n';
			}
		}
		if (course.done()) { break; }
		course.step(w,mode);
	}
	return course.stats;
}

static Mode scenario(Mode mode, unsigned index)
{
	if (mode != Mode::Outage) { return mode; }
	const Mode mix[] = {Mode::Shared, Mode::Shared, Mode::Solo, Mode::NoBroadcast,
		Mode::Outage, Mode::Outage, Mode::Outage, Mode::Outage};
	return mix[index%8];
}

static double objective(const Summary& r, Mode mode)
{
	if (mode != Mode::Outage) { return r.loss(); }
	return r.loss() + r.rejoin/12 + (r.rejoined ? 0 : 3);
}

static Policy train(Mode mode, int rounds, const fs::path& path, const char* name, const Policy* start = nullptr)
{
	scratch::Search search(7431);
	scratch::Vector v{ .6f,.1f,0,0,.4f,.1f,0,0,0,0,.5f,.1f,.2f };
	if (start) { v.assign(start->begin(),start->end()); }
	scratch::Vector scale{ .6f,.5f,.5f,.4f,.5f,.3f,.4f,.3f,1.5f,1.5f,.5f,.4f,.3f };
	if (start)
	{
		for (auto& x : scale) { x *= .18f; }
		scale.push_back(.8f);
		scale.push_back(.25f);
	}
	std::ofstream log(path/(std::string(name)+"-train.csv"));
	log << "round,train,validation,success\n";
	Policy best{};
	double lowest = 1e20;
	for (int t=0; t<=rounds; ++t)
	{
		const float frac = float(t)/rounds;
		double avg = 0;
		if (t)
		{
			avg = search.step(v, scale, 24, .22f*(1-.91f*frac), .085f*(1-.94f*frac),
				[&](const auto& weights, unsigned seed)
				{
					const Mode m = scenario(mode,seed/4);
					return objective(episode(decode(weights),m,seed,seed%4==0),m);
				});
		}
		if (t%10==0 || t==rounds)
		{
			std::vector<Summary> val(start ? 128 : 32);
			scratch::parallel(int(val.size()),[&](int i){ val[i]=episode(decode(v),scenario(mode,i/2),800000+i,i%2!=0); });
			double loss=0; int ok=0;
			for (unsigned i=0;i<val.size();++i)
			{
				const Mode m = scenario(mode,i/2);
				loss+=objective(val[i],m)/val.size();
				ok+=val[i].passed(m);
			}
			if (!std::isfinite(loss)) { std::exit(1); }
			if (loss<lowest) { lowest=loss; best=decode(v); }
			std::printf("%s %3d validation %.3f pass %d/%zu\n", name,t,loss,ok,val.size());
			std::fflush(stdout);
			log << t << ',' << avg << ',' << loss << ',' << ok << std::endl;
		}
	}
	std::ofstream out(path/(std::string(name)+".txt"));
	for (size_t i=0; i<v.size(); ++i) { out << std::setprecision(9) << best[i] << ",\n"; }
	if (!out.flush() || !log) { std::exit(1); }
	return best;
}

int main(int argc, char** argv)
{
	if (argc < 2) { return 2; }
	const fs::path path(argv[1]);
	fs::create_directories(path);
	const int rounds = argc>2 ? std::atoi(argv[2]) : 160;
	if (rounds<1 || rounds>10000) { return 2; }
	const auto shared = train(Mode::Shared,rounds,path,"shared");
	const auto independent = train(Mode::Solo,rounds,path,"independent");
	// Warm start from both baselines, then optimise all coefficients including the cached warning.
	Policy initial = shared;
	initial[13] = independent[8] - shared[8];
	initial[14] = shared[9];
	const auto resilient = train(Mode::Outage,rounds,path,"resilient",&initial);
	struct Arm { const char* name; Policy w; Mode mode; };
	const Arm arms[] = {{"reference",{},Mode::Reference},{"independent",independent,Mode::Solo},
		{"masked",shared,Mode::Solo},{"no_broadcast",shared,Mode::NoBroadcast},{"shared",shared,Mode::Shared},
		{"outage_init",initial,Mode::Outage},{"outage_old",shared,Mode::Outage},{"outage",resilient,Mode::Outage},{"resilient",resilient,Mode::Shared},
		{"resilient_masked",resilient,Mode::Solo},{"resilient_no_broadcast",resilient,Mode::NoBroadcast}};
	const auto evaluate = [&](unsigned first, int n, bool holdout)
	{
		std::ofstream table(path/(holdout ? "holdout.csv" : "summary.csv")), trials(path/(holdout ? "holdout-episodes.csv" : "episodes.csv"));
		table << "group,mode,n,pass,obstacle_hits,near_pairs,reformed,shape_m,route_m,turn_m,recovery_s,min_clearance_m,min_spacing_m,rejoined,rejoin_s\n";
		trials << "group,mode,seed,pass,clearance_m,spacing_m,shape_m,route_m,turn_m,recovery_s,offline_s,online_s,rejoined,rejoin_s\n";
		for (bool stress: {false,true})
		{
			const std::string group=stress ? "stress" : "normal";
			for (auto& arm:arms)
			{
				std::vector<Summary> results(n);
				scratch::parallel(n,[&](int i){ results[i]=episode(arm.w,arm.mode,first+i,stress); });
				int ok=0,hits=0,pairs=0,reformed=0,rejoined=0;
				double rejoin=0;
				double shape=0,route=0,turn=0,rec=0,clear=1e6,gap=1e6;
				for (int i=0;i<n;++i)
				{
					const auto& r=results[i];
					if (!std::isfinite(r.loss())) { return 1; }
					const bool pass=r.passed(arm.mode);
					ok+=pass; hits+=r.clear<=0; pairs+=r.gap<=2*Radius; reformed+=r.reformed;
					if (r.rejoined) { ++rejoined; rejoin+=r.rejoin; }
					shape+=r.shape/n; route+=r.track/n; turn+=r.turn/n; rec+=r.recovery/n;
					clear=std::min(clear,r.clear); gap=std::min(gap,r.gap);
					trials << group << ',' << arm.name << ',' << first+i << ',' << pass << ',' << r.clear << ',' << r.gap << ','
						<< r.shape << ',' << r.track << ',' << r.turn << ',' << r.recovery;
					if (arm.mode==Mode::Outage)
					{
						const Course course(first+i,stress);
						trials << ',' << course.offlineAt*Dt << ',' << course.onlineAt*Dt << ',' << r.rejoined << ',';
						if (r.rejoined) { trials << r.rejoin; }
					}
					else { trials << ",,,,"; }
					trials << '\n';
				}
				table << group << ',' << arm.name << ',' << n << ',' << ok << ',' << hits << ',' << pairs << ',' << reformed << ','
					<< shape << ',' << route << ',' << turn << ',' << rec << ',' << clear << ',' << gap << ',';
				if (arm.mode==Mode::Outage) { table << rejoined; }
				table << ',';
				if (rejoined) { table << rejoin/rejoined; }
				table << '\n';
				if (holdout) { continue; }
				std::ofstream trace(path/(group+"-"+arm.name+".csv"));
				episode(arm.w,arm.mode,first,stress,&trace);
				if (!trace.flush()) { return 1; }
			}
		}
		return table.flush() && trials.flush() ? 0 : 1;
	};
	return evaluate(900000,128,false) || evaluate(910000,512,true);
}
