// Train the game-only carrier policy and attention residual on paired duels.
// The original JointStack actor and motor remain frozen for this experiment.
#include "Duel.h"
#include "EvolutionSearch.h"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>

using namespace flight;
using scratch::Vector;
namespace fs = std::filesystem;

static Vector pack(FleetPolicy policy)
{
	Vector flat;
	policy.visit([&](const auto& row) { for (double x : row) { flat.push_back(float(x)); } });
	return flat;
}

static FleetPolicy decode(const Vector& flat)
{
	FleetPolicy policy;
	size_t i = 0;
	policy.visit([&](auto& row) { for (auto& v : row) { v = flat.at(i++); } });
	if (i != flat.size()) { throw std::runtime_error("invalid fleet checkpoint"); }
	return policy;
}

struct Result
{
	double loss = 0, hull = 0;
	int launched = 0, held = 0, received = 0, changed = 0, decisions = 0, split = 0, eligible = 0;
};

enum class Mode { Fleet, Silent, Original };
static Result play(const Vector& flat, unsigned seed, Mode mode, bool full = false)
{
	lab::Duel game(seed, 0, full);
	game.counting = false;
	if (mode == Mode::Original) { game.b.useJointStack(); }
	else { game.b.useFleet(decode(flat), mode == Mode::Silent); }
	// Include quiet and small matches as well as the default 80-bay opponent.
	if (!full)
	{
		constexpr int loads[] = {0, 8, 16, 24, 80, 80, 80, 80};
		game.stock[1] = loads[seed % 8];
		game.captains[1].timer += double(seed % 7);
	}
	double cost = 0;
	int samples = 0;
	Result r;
	for (int frame = 0; frame < 30 * 105 && !game.over(); ++frame)
	{
		game.step(1./30);
		if (frame % 30 || game.now < 8) { continue; }
		// Keep one group airborne even in quiet matches. Pay for surplus,
		// missing coverage, and consuming the reserves.
		const double wanted = std::clamp(8. + game.b.radar.tracks.size(), 8., 40.);
		const double gap = game.b.count(false) - wanted;
		cost += (gap < 0 ? -gap : .55 * gap) / 40.;
		// Score different assignments only when the player actually has
		// multiple wings in play. Ignore old advice for wings back in the bays.
		if (!game.b.commander.threats.empty())
		{
			std::set<int> active;
			for (int id : game.ids)
			{
				const Drone* d = game.b.drone(id);
				if (d && !d->hostile && !d->guard() && !game.b.returning(*d) && d->age > LaunchTime)
					active.insert(d->wing());
			}
			if (active.size() >= 2)
			{
				int escort = 0, intercept = 0;
				for (int wing : active)
				{
					const auto task = game.b.commander.assigned(wing);
					escort += task == Mission::Escort;
					intercept += task == Mission::Intercept;
				}
				++r.eligible;
				r.split += escort && intercept;
				cost += .18 * (!escort || !intercept);
			}
		}
		++samples;
	}
	const auto& link = game.b.team.link;
	r.hull = std::max(0., game.hull[0]);
	r.loss = cost / std::max(1, samples) + (100 - r.hull) / 100.
		+ .4 * (80 - game.stock[0] - game.b.count(false)) / 80. + .08 * game.sent[0] / 80.;
	r.launched = game.sent[0];
	r.held = link.holds;
	r.received = link.deliveries;
	r.changed = link.changed;
	r.decisions = link.decisions;
	if (!std::isfinite(r.loss)) { throw std::runtime_error("invalid episode"); }
	return r;
}

static double evaluate(const Vector& flat, unsigned seed, int n, Mode mode, bool full, std::ostream* log = nullptr)
{
	std::vector<Result> results(n);
	scratch::parallel(n, [&](int i) { results[i] = play(flat, seed+i, mode, full); });
	double avg = 0;
	int received = 0, changed = 0, decisions = 0, launched = 0;
	for (int i = 0; i < n; ++i)
	{
		const auto& r = results[i];
		avg += r.loss / n;
		received += r.received; changed += r.changed; decisions += r.decisions; launched += r.launched;
		if (log) { *log << (mode==Mode::Fleet?"fleet":mode==Mode::Silent?"silent":"original") << ',' << full << ','
			<< seed+i << ',' << r.loss << ',' << r.hull << ',' << r.launched << ',' << r.held << ','
			<< r.received << ',' << r.changed << ',' << r.decisions << ',' << r.split << ',' << r.eligible << '\n'; }
	}
	if (log)
	{
		std::printf("mode %d full %d cost %.5f launches %.1f packets %d changed %d/%d\n",
			int(mode),full,avg,double(launched)/n,received,changed,decisions);
		if (mode == Mode::Silent && received != 0) { throw std::runtime_error("message leak"); }
		if (mode == Mode::Fleet && (!changed || !received || !launched)) { throw std::runtime_error("inactive learned policy"); }
	}
	return avg;
}

int main(int argc, char** argv)
{
	if (argc != 3) { return 2; }
	const fs::path path(argv[1]);
	const int rounds = std::stoi(argv[2]);
	fs::create_directories(path);
	std::ofstream train(path/"training.csv"), report(path/"episodes.csv");
	train << "round,train_cost,validation_cost\n";
	report << "mode,full,seed,cost,hull,launched,holds,deliveries,changed,decisions,split_samples,eligible_samples\n";
	FleetPolicy initial;
	std::mt19937 rng(394);
	std::normal_distribution<double> noise(0,.32);
	initial.visit([&](auto& row) { for (auto& v : row) { v = noise(rng); } });
	// Warm start with different scores for escort and group assignment.
	// All 15 coefficients, including occupancy and reserve, are trainable.
	initial.command = {.65,.12,0,0,-2., .5,0,0,0,.4, -.1,-.1,.2,-1.,.4};
	initial.launch = {.26,-1.,0.,1.,0.,.7,-.2,.1};
	initial.goal = {};
	Vector current = pack(initial), best = current;
	Vector scale(current.size(), 1.f);
	scratch::Search search(4873);
	const auto validate = [&](const Vector& v)
	{
		return .5 * evaluate(v, 800000, 16, Mode::Fleet, false)
			+ .5 * evaluate(v, 820000, 6, Mode::Fleet, true);
	};
	train << "0,," << validate(current) << std::endl;
	double low = 1e9;
	int selected = 0;
	for (int t = 1; t <= rounds; ++t)
	{
		const double avg = search.step(current, scale, 8, .09f, .024f,
			[](const Vector& v, unsigned seed) { return play(v, seed, Mode::Fleet, seed % 4 == 3).loss; });
		train << t << ',' << avg << ',';
		if (t % 4 == 0 || t == 1 || t == rounds)
		{
			const double val = validate(current);
			train << val;
			if (val < low) { best = current; low = val; selected = t; }
			std::printf("round %d train %.5f validation %.5f best %d\n", t, avg, val, selected);
			std::fflush(stdout);
		}
		train << std::endl;
	}
	if (!selected) { return 1; }
	std::ofstream weights(path/"fleet.txt");
	for (float v : best) { weights << std::setprecision(17) << v << ",\n"; }
	if (!weights.flush()) { return 1; }
	for (bool full : {false, true})
		for (Mode m : {Mode::Fleet,Mode::Silent,Mode::Original})
			evaluate(best, full?960000:950000, full?16:24, m, full, &report);
	return train.flush() && report.flush() ? 0 : 1;
}
