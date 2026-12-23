#include "../Source/SkyCarrier/FormationChoice.h"
#include "EvolutionSearch.h"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>
using namespace formation;
using namespace formation::survey;
namespace fs = std::filesystem;

struct Result
{
	double cost, span, tracking, gap, excess;
	int passed, collisions, v, trail, line;
	Weights gradient{};
};

// Log-softmax gradient for both behaviour cloning and sampled policy gradients.
static size_t action(const std::vector<Option>& options, const Weights& w, Weights& grad, std::mt19937* rng)
{
	std::vector<double> probs;
	const double high=options[Exercise::choose(options,&w)].score(w);
	double sum=0;
	for (auto& o:options) { probs.push_back(std::exp(o.score(w)-high)); sum+=probs.back(); }
	const size_t pick=rng ? std::discrete_distribution<size_t>(probs.begin(),probs.end())(*rng) : Exercise::choose(options,nullptr);
	for (size_t j=0;j<w.size();++j)
	{
		grad[j]+=options[pick].features[j];
		for (size_t i=0;i<options.size();++i) { grad[j]-=probs[i]/sum*options[i].features[j]; }
	}
	return pick;
}
static Result fly(unsigned seed,bool stress,const Weights* w, unsigned noise=0, std::ostream* log=nullptr,
	bool repeat=false, std::ostream* trace=nullptr)
{
	Course c(seed,stress);
	Exercise x; x.reset(c,seed,stress);
	if (repeat)
	{
		// Never used for training or checkpoint selection. One adjacent pair now
		// has the same swath, so blindly changing formation is no longer useful.
		const int i=1+int(seed%2);
		x.zones[i].width=x.zones[i-1].width;
		x.zones[i].span=x.zones[i-1].span;
	}
	Weights g{};
	std::mt19937 rng(noise);
	while (!x.done(c))
	{
		if (x.ready(c))
		{
			const auto options=x.options(c);
			const size_t pick=noise ? action(options,*w,g,&rng) : Exercise::choose(options,w);
			if (log)
			{
				const auto& z=x.zones[x.requests];
				*log<<seed<<','<<stress<<','<<x.requests<<','<<c.time()<<','<<z.width<<','<<z.span<<','<<options[pick].shape;
				for (int i:options[pick].order) { *log<<','<<i; }
				*log<<'\n';
			}
			x.accept(c,options[pick]);
		}
		x.advance(c);
		if (trace && c.tick%3==0)
		{
			const auto& z=x.zones[x.leg];
			*trace<<c.time()<<','<<x.leg<<','<<x.shape<<','<<z.width<<','<<z.span<<','<<x.valid<<','<<x.requests<<','<<c.error;
			for (const auto& p:c.craft)
			{
				const auto pos=p.pos-c.centre,goal=p.slot-c.centre;
				*trace<<','<<dot(pos,c.right)<<','<<dot(pos,c.forward)<<','<<dot(goal,c.right)<<','<<dot(goal,c.forward);
			}
			*trace<<'\n';
		}
	}
	return {x.loss(c),x.spanError,x.tracking,c.stats.gap,x.worst,x.pass(c),c.stats.gap<=2*Radius,x.counts[0],x.counts[1],x.counts[2],g};
}
static double evaluate(const Weights* w, unsigned start, int n, bool stress, const char* name,int epoch,std::ostream& out,bool repeat=false)
{
	std::vector<Result> scores(n);
	scratch::parallel(n,[&](int i){scores[i]=fly(start+i,stress,w,0,nullptr,repeat);});
	Result total{};
	total.gap=1e6;
	for (const auto& s:scores)
	{
		total.cost+=s.cost/n; total.span+=s.span/n; total.tracking+=s.tracking/n;
		total.gap=std::min(total.gap,s.gap); total.excess=std::max(total.excess,s.excess);
		total.passed+=s.passed; total.collisions+=s.collisions;
		total.v+=s.v; total.trail+=s.trail; total.line+=s.line;
	}
	out<<name<<','<<epoch<<','<<stress<<','<<n<<','<<total.passed<<','<<total.collisions<<','<<total.cost<<','<<total.span<<','<<total.tracking<<','<<total.gap<<','<<total.excess<<','<<total.v<<','<<total.trail<<','<<total.line<<'\n';
	if (!std::isfinite(total.cost)) { throw std::runtime_error("nonfinite validation loss"); }
	return total.cost;
}
static void update(Weights& w, Adam& optimizer, const Weights& grad, float rate)
{
	scratch::Vector delta(w.size()), g(w.size());
	for (size_t j=0;j<w.size();++j) { g[j]=float(grad[j]); }
	optimizer.step(delta,g,rate);
	for (size_t j=0;j<w.size();++j) { w[j]+=delta[j]; }
}
static Weights imitate(Weights w,const fs::path& path)
{
	std::ofstream log(path/"demonstrations.csv");
	log<<"seed,stress,leg,time_s,width_m,span_m,shape,A,B,C,D\n";
	// Reconstruct the labelled choices online from teacher trajectories.
	Adam opt;
	for (unsigned i=0;i<512;++i)
	{
		const auto seed=10000+i;
		const bool stress=i%2!=0;
		Course c(seed,stress);
		Exercise x; x.reset(c,seed,stress);
		Weights grad{};
		while (!x.done(c))
		{
			if (x.ready(c))
			{
				const auto options=x.options(c);
				const auto& o=options[action(options,w,grad,nullptr)];
				const auto& z=x.zones[x.requests];
				log<<seed<<','<<stress<<','<<x.requests<<','<<c.time()<<','<<z.width<<','<<z.span<<','<<o.shape;
				for (int slot:o.order) { log<<','<<slot; }
				log<<'\n';
				x.accept(c,o);
			}
			x.advance(c);
		}
		for (double& v:grad) { v/=-3; }
		update(w,opt,grad,.045f);
	}
	if (!log.flush()) { throw std::runtime_error("demo write failed"); }
	return w;
}
static Weights train(Weights w,const char* name,std::ostream& log,int& selected)
{
	Adam opt;
	Weights best=w;
	double low=1e6;
	for (int epoch=0;epoch<=100;++epoch)
	{
		if (epoch)
		{
			// Two independent samples on each of 16 common scenarios. Each serves
			// as an action-independent cost baseline for the other sample.
			std::array<Result,32> batch;
			scratch::parallel(32,[&](int i){
				batch[i]=fly(20000+16*epoch+i/2,(i/2)%2!=0,&w,1+epoch*32+i);
			});
			Weights grad{};
			for (size_t i=0;i<batch.size();++i)
				for (size_t j=0;j<w.size();++j)
					grad[j]+=(batch[i].cost-batch[i^1].cost)*batch[i].gradient[j]/batch.size();
			update(w,opt,grad,.085f);
		}
		if (epoch%10) { continue; }
		double loss=0;
		for (bool hard:{false,true}) { loss+=evaluate(&w,70000,48,hard,name,epoch,log); }
		if (loss<low) { best=w; selected=epoch; low=loss; }
	}
	return best;
}
int main(int argc,char** argv)
{
	if (argc!=2 && argc!=3) { return 2; }
	const fs::path path(argv[1]);
	fs::create_directories(path);
	std::ofstream validation(path/"learning.csv"), test(path/"summary.csv");
	const auto header="arm,epoch,stress,n,pass,collisions,loss,span_mae_m,tracking_m,min_gap_m,max_excess_m,V,trail,abreast\n";
	std::ofstream transfer(path/"repeat.csv");
	validation<<header; test<<header; transfer<<header;
	std::mt19937 rng(argc==3 ? static_cast<unsigned>(std::stoul(argv[2])) : 875u);
	Weights start{};
	for (auto& v:start) { v=std::normal_distribution<double>(0,.25)(rng); }
	const auto bc=imitate(start,path);
	int b=0,c=0;
	const auto random=train(start,"B",validation,b);
	const auto warm=train(bc,"C",validation,c);
	struct Arm {const char* name; const Weights* w; int epoch;};
	for (auto a:{Arm{"A",nullptr,0},Arm{"B",&random,b},Arm{"C",&warm,c},Arm{"BC",&bc,0}})
	{
		for (bool hard:{false,true}) { evaluate(a.w,90000,256,hard,a.name,a.epoch,test); }
		for (bool hard:{false,true}) { evaluate(a.w,95000,256,hard,a.name,a.epoch,transfer,true); }
		if (a.w)
		{
			std::ofstream f(path/(std::string(a.name)+".txt"));
			for (double v:*a.w) { f<<std::setprecision(17)<<v<<",\n"; }
			if (!f.flush()) { return 1; }
		}
		std::ofstream replay(path/(std::string(a.name)+"-choices.csv"));
		replay<<"seed,stress,leg,time_s,width_m,span_m,shape,A,B,C,D\n";
		for (bool hard:{false,true})
		{
			std::ofstream trace(path/(std::string(a.name)+(hard ? "-stress.csv" : "-normal.csv")));
			trace<<"time_s,leg,shape,width,span,passed,ack_count,error,Ax,Ay,Atx,Aty,Bx,By,Btx,Bty,Cx,Cy,Ctx,Cty,Dx,Dy,Dtx,Dty\n";
			fly(90000,hard,a.w,0,&replay,false,&trace);
			if (!trace.flush()) { return 1; }
		}
		if (!replay.flush()) { return 1; }
	}
	return validation.flush() && test.flush() && transfer.flush() ? 0 : 1;
}
