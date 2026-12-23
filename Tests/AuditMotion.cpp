#include "../Source/SkyCarrier/FormationChoice.h"
#include <cstdio>
using namespace formation;
using flight::MotionAudit;
static int failed=0;
static void report(const char* name,int n,int hz,const MotionAudit& a)
{
	std::printf("%s,%d,%d,%lld,%.5f,%.5f,%.5f,%lld,%lld,%lld\n",name,n,hz,a.samples,a.minForward,
		a.minGround,a.maxStepDegrees,a.reversing,a.flipped,a.invalid);
	if (!a.samples || a.reversing || a.invalid || a.flipped || a.minForward<=0 || a.minGround<=0 || a.maxStepDegrees>5) { ++failed; }
}
// StackSnapshot stores the flight controller at the end of each game snapshot.
template<size_t N>
static flight::NeuralPilot motor(const double (&snapshot)[N])
{
	flight::NeuralPilot net;
	static_assert(N>=std::tuple_size_v<flight::NeuralPilot::Weights>);
	for (size_t i=0;i<net.weights.size();++i) { net.weights[i]=float(snapshot[N-net.weights.size()+i]); }
	return net;
}
static void checkWind(const char* name,const flight::NeuralPilot* net)
{
	MotionAudit audit;
	std::mt19937 rng(28410);
	std::uniform_real_distribution<double> u(-1,1);
	for (int i=0;i<128;++i)
	{
		flight::PilotPolicy::Conditions air;
		air.mass+=.08*u(rng);
		air.drag+=.12*u(rng);
		air.thrust+=.08*u(rng);
		const Vec wind{8*u(rng),8*u(rng),1.5*u(rng)};
		flight::PilotPolicy p;
		p.conditions=&air; p.network=net; p.audit=&audit;
		flight::Attitude attitude;
		Vec v{215+85*u(rng),0,0};
		const Vec target{-180,80*u(rng),50*u(rng)};
		for (int j=0;j<60*40;++j)
		{
			const double t=j/60.;
			air.wind=wind+Vec{std::sin(1.4*t),2*std::sin(.7*t),.7*std::cos(2*t)};
			const Vec desired=t<16 ? target : t<26 ? Vec{} : Vec{180,0,0};
			flight::flyDrone(v,attitude,desired,1./60,true,1,p);
		}
	}
	report(name,128,60,audit);
}
int main()
{
	std::puts("scenario,runs,hz,samples,min_forward_air_mps,min_forward_ground_mps,max_velocity_step_deg,reversed_samples,flip_steps,invalid");
	constexpr survey::Weights random = {
#include "policies/choice/B.txt"
	}, cloned = {
#include "policies/choice/C.txt"
	};
	for (int arm=0;arm<4;++arm)
	{
		MotionAudit a;
		for (int i=0;i<512;++i)
		{
			const unsigned seed=(arm==3 ? 910000 : 90000)+i/2;
			Course c(seed,i%2!=0);
			c.pilot.audit=&a;
			if (arm==3)
			{
				while (!c.done()) { c.step(trained(Mode::Outage),Mode::Outage); }
				continue;
			}
			survey::Exercise x; x.reset(c,seed,i%2!=0);
			while (!x.done(c))
			{
				if (x.ready(c))
				{
					const auto list=x.options(c);
					x.accept(c,list[x.choose(list,arm==0 ? nullptr : arm==1 ? &random : &cloned)]);
				}
				x.advance(c);
			}
		}
		report(arm==0 ? "A" : arm==1 ? "B" : arm==2 ? "C" : "outage",512,60,a);
	}
	for (int k=0;k<3;++k)
	{
		MotionAudit a;
		for (double speed:{110.,170.,240.,300.})
		{
			flight::PilotPolicy p; p.audit=&a;
			flight::Attitude attitude;
			Vec v{speed,0,0};
			const Vec request=k==0 ? Vec{-speed,0,0} : k==1 ? Vec{} : Vec{50,0,0};
			for (int i=0;i<30*60;++i) { flight::flyDrone(v,attitude,request,1./60,true,1,p); }
			if (k==0 && v.x>=0) { ++failed; }
		}
		report(k==0 ? "turn180" : k==1 ? "zero_command" : "slow_command",4,60,a);
	}
	// Diagnostic envelope probes, outside the survey controllers' commands.
	for (bool extreme:{false,true})
	{
		MotionAudit a;
		int n=0;
		for (int pitch=-4;pitch<=4;++pitch) for (double speed:{30.,70.,150.,220.})
		{
			const double theta=pitch*.3;
			flight::PilotPolicy p; p.audit=&a;
			flight::Attitude attitude;
			Vec v{speed*std::cos(theta),0,speed*std::sin(theta)};
			attitude.nose=v*(1/speed);
			attitude.wing={-std::sin(theta),0,std::cos(theta)};
			for (int i=0;i<60*60;++i)
			{
				const Vec desired=extreme ? Vec{0,0,180} : Vec{};
				const auto count=a.reversing;
				flight::flyDrone(v,attitude,desired,1./60,true,1,p);
				if (a.reversing>count && a.reversing==1)
					std::fprintf(stderr,"First reversal: pitch %.2f initial speed %.1f t=%.2f airspeed %.2f vertical %.2f nose.z %.2f\n",
						theta,speed,i/60.,length(v),v.z,attitude.nose.z);
			}
			++n;
		}
		report(extreme?"vertical_probe":"brake_probe",n,60,a);
	}
	MotionAudit carrier;
	for (int sign:{-1,1})
	{
		flight::FlightModel m({0,0,5200},0,152);
		for (int i=0;i<120*120;++i)
		{
			const Vec before=m.velocity-m.wind;
			m.advance(1./120,{i<2400 ? 0. : .44*sign,0,.45});
			carrier.sample(before,m.velocity,m.attitude.rotate({1,0,0}),m.wind);
		}
	}
	report("carrier_turn",2,120,carrier);
	static constexpr double joint[] = {
#include "policies/joint-2026-12-23.txt"
	}, scratch[] = {
#include "policies/scratch-2026-12-23.txt"
	}, robust[] = {
#include "policies/robust-2026-12-23.txt"
	};
	const auto j=motor(joint), s=motor(scratch), r=motor(robust);
	checkWind("wind_rules",nullptr);
	checkWind("wind_joint",&j);
	checkWind("wind_scratch",&s);
	checkWind("wind_robust",&r);
	return failed ? 1 : 0;
}
