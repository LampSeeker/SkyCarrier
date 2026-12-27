// Standalone trainer for -JointStack -Hierarchy. A second carrier is opt-in.
#include "HierarchyCheckpoint.h"
#include "../../Tests/EvolutionSearch.h"
#include "../RolloutWorkers.h"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

using namespace hierarchy_training;

static Evaluation evaluate(lab::Scenario scenario, const FleetModel& model, int games, int seconds, unsigned seed,
	int stage, bool silent = false, std::ostream* report = nullptr, int selectedRound = 0)
{
	std::vector<Rollout> runs(games);
	scratch::parallel(games, [&](int i) { runs[i] = play(scenario, model, nullptr, seed + i, seconds, silent, stage); }, rolloutWorkers());
	Evaluation mean;
	for (int i = 0; i < games; ++i)
	{
		const auto& r = runs[i];
		const auto& f = r.flight;
		const auto cost = f.rates({});
		if (report)
		{
			*report << stage << ',' << (silent ? "silent" : "fleet") << ',' << seed+i << ',' << r.total << ','
				<< r.launches << ',' << r.packets << ',' << r.changed << ',' << f.exposure << ',' << cost[0]
				<< ',' << cost[1] << ',' << cost[2] << ',' << f.overlap << ',' << f.terrain << ',' << f.reverse
				<< ',' << f.stalls << ',' << f.plans << ',' << f.corrections << ',' << f.infeasible << ',' << r.error
				<< ',' << f.hullContact << ',' << f.invalid << ',' << f.heldFire
				<< ',' << f.peerRisk << ',' << f.floorRisk << ',' << f.shipRisk << ',' << f.invalidPath
				<< ',' << f.heldState << ',' << f.heldPeer << ',' << f.heldShip << ',' << model.rounds << ','
				<< (selectedRound ? "selected" : "latest_unselected") << ',' << selectedRound << '\n';
		}
		mean.reward += r.total / games;
		mean.error += r.error / games;
		mean.overlap += f.overlap;
		mean.hull += f.hullContact;
		mean.floor += f.terrain;
		mean.invalid += f.invalid + f.invalidPath;
		mean.noFlight += f.exposure <= 0;
		mean.reverse += f.reverse;
		mean.exposure += f.exposure;
		for (int j = 0; j < 3; ++j) { mean.cost[j] += cost[j] / games; }
	}
	mean.impact = mean.overlap + mean.hull + mean.floor;
	return mean;
}

// Keep probes serial so that parallel rollouts do not compete for a core during timing.
static void benchmark(lab::Scenario scenario, const fs::path& output, int games, int seconds)
{
	if (games < 1 || games > 10000 || seconds < 1 || seconds > 900) { throw std::runtime_error("invalid benchmark limits"); }
	FleetModel model;
	std::ifstream in(output / "latest.txt");
	if (!model.read(in)) { throw std::runtime_error("benchmark needs a valid latest.txt"); }
	std::ostringstream csv;
	csv << std::setprecision(12) << "stage,seed,mode,rounds,return,launched,received,changed,aircraft_seconds,separation,"
		"stability,intervention,overlap_s,terrain_s,hull_contact_s,reverse_s,stall_s,invalid,peak_aircraft,ticks,p50_ms,p95_ms,p99_ms\n";
	constexpr Probe modes[]{Probe::Full,Probe::Silent,Probe::RuleAssignment,Probe::RuleWorker};
	constexpr const char* names[]{"full","silent","rule_assignment","rule_worker"};
	for (int stage : {7,8})
	for (int i = 0; i < games; ++i)
	for (int j = 0; j < 4; ++j)
	{
		const unsigned seed = 92000000u + i;
		const int k = (i+j)%4;
		auto r = play(scenario,model,nullptr,seed,seconds,false,stage,modes[k]);
		const auto& f = r.flight;
		if (r.tickMs.empty() || !std::isfinite(r.total) || (modes[k] == Probe::Silent && (r.packets || r.changed)))
			{ throw std::runtime_error("inconsistent benchmark rollout"); }
		std::sort(r.tickMs.begin(),r.tickMs.end());
		const auto percentile = [&](int p) { return r.tickMs[(r.tickMs.size()*p+99)/100-1]; };
		csv << stage << ',' << seed << ',' << names[k] << ',' << model.rounds << ',' << r.total << ',' << r.launches
			<< ',' << r.packets << ',' << r.changed << ',' << f.exposure;
		for (float x : f.rates({})) { csv << ',' << x; }
		csv << ',' << f.overlap << ',' << f.terrain << ',' << f.hullContact << ',' << f.reverse << ',' << f.stalls
			<< ',' << f.invalid+f.invalidPath << ',' << r.peak << ',' << r.tickMs.size() << ','
			<< percentile(50) << ',' << percentile(95) << ',' << percentile(99) << '\n';
	}
	publishFile(output/"benchmark.csv",csv.str());
}

int main(int argc, char** argv)
try
{
	if (argc < 2) { throw std::runtime_error("missing training output directory"); }
	const fs::path output(argv[1]);
	const bool duel = argc >= 3 && std::string(argv[2]) == "--duel";
	if (duel) { ++argv; --argc; }
	const auto scenario = duel ? lab::Scenario::Duel : lab::Scenario::Defense;
	std::cout << "Scenario " << (duel ? "duel" : "defense") << '\n';
	const bool resume = argc >= 3 && std::string(argv[2]) == "--resume";
	if (!resume && fs::exists(output/"checkpoint.txt"))
	{
		std::ifstream existing(output/"checkpoint.txt", std::ios::binary);
		TrainingRun::readHeader(existing, scenario);
	}
	if (argc == 5 && std::string(argv[2]) == "--benchmark")
	{
		benchmark(scenario,output,std::stoi(argv[3]),std::stoi(argv[4]));
		return 0;
	}
	if (argc > 9 || (resume && argc > 4) || (argc == 9 && std::string(argv[8]) != "--reward-only"))
	{
		std::cerr << "usage: train_hierarchy.cmd [--duel] [rounds] [episodes] [seconds] [initial-model|--scratch|--warm] [first-stage] [seed] [--reward-only]\n"
			<< "       train_hierarchy.cmd [--duel] --benchmark games seconds\n"
			<< "       train_hierarchy.cmd [--duel] --resume [additional-rounds]\n";
		return 2;
	}
	const int rounds = argc >= (resume ? 4 : 3) ? std::stoi(argv[resume ? 3 : 2]) : 40;
	TrainingRun run;
	run.scenario = scenario;
	if (!resume && argc >= 4) { run.episodes = std::stoi(argv[3]); }
	if (!resume && argc >= 5) { run.seconds = std::stoi(argv[4]); }
	if (argc >= 7) { run.stage = std::stoi(argv[6]); }
	if (argc >= 8) { run.trainingSeed = std::stoul(argv[7]); }
	run.rewardOnly = argc == 9;
	if (rounds < 1 || run.episodes < 1 || run.seconds < 1 || run.seconds > 900 || run.stage < 1 || run.stage > 8) { return 2; }
	fs::create_directories(output);
	std::mt19937 rng(run.trainingSeed);
	FleetModel model;
	if (argc >= 6 && std::string(argv[5]) == "--scratch")
	{
		std::normal_distribution<float> initial(0, .08f);
		model.scratch = true;
		model.visit([&](auto& row) { for (auto& x : row) { x = initial(rng); } });
	}
	else if (argc >= 6 && std::string(argv[5]) != "--warm")
	{
		std::ifstream in(argv[5]);
		if (!model.read(in)) { throw std::runtime_error("invalid initial checkpoint"); }
		// Inference exports contain actor weights only. Start a new rollout sequence,
		// critic and optimizer history when fine-tuning one of them.
		rng.seed(run.trainingSeed + model.rounds);
	}
	else if (!resume)
	{
		Battle built(0);
		built.useHierarchy();
		model = built.hierarchy->model;
		// Initialize hidden features, leaving the residual output exactly zero.
		// After the first output update, gradients also reach the hidden layers.
		std::normal_distribution<float> initial(0, .11f);
		const int end = model.director.size() - model.director.out * (Net::Hidden + 1);
		for (int i = 0; i < end; ++i) { model.director.weights[i] = initial(rng); }
	}
	Optimizer opt(rng);
	if (run.rewardOnly) { opt.multiplier = {}; }
	if (resume) { run.load(output,model,opt,rng); }
	const int episodes = run.episodes, seconds = run.seconds;
	const int workers = rolloutWorkers();
	int& stage = run.stage;
	int& streak = run.streak;
	int& selected = run.selected;
	auto& best = run.best;
	auto& high = run.high;
	const int checks = std::clamp(episodes, 4, 16);
	if (rounds >= std::numeric_limits<int>::max() - run.completed ||
		unsigned(rounds) > std::numeric_limits<unsigned>::max() - model.rounds) { return 2; }
	if (resume)
	{
		run.publish(output,model);
		std::cout << "Resuming after round " << run.completed << " at stage " << stage << std::endl;
	}
	else
	{
		best = model;
		high = evaluate(scenario,model,checks,seconds,81000000,7);
		publishFile(output/"initial.txt",actorFile(best));
		run.save(output,model,opt,rng);
	}
	const int last = run.completed + rounds;
	for (int t = run.completed + 1; t <= last; ++t)
	{
		std::ostringstream log;
		std::vector<Rollout> batch(episodes);
		std::vector<unsigned> seeds(episodes);
		for (auto& seed : seeds) { seed = rng() % 70000000; }
		const int duration = std::min(seconds,stage < 4 ? 40 : stage < 7 ? 75 : seconds);
		scratch::parallel(episodes, [&](int i) { batch[i] = play(scenario, model, &opt.critic, seeds[i], duration, false, stage); }, workers);
		size_t commands = 0, actions = 0, motors = 0, packets = 0;
		double total = 0;
		for (const auto& r : batch)
		{
			if (r.flight.invalid || r.flight.invalidPath || !std::isfinite(r.total + r.error))
			{
				throw std::runtime_error("invalid rollout before PPO update");
			}
			total += r.total / episodes;
			packets += r.packets;
			for (const auto& w : r.steps)
			{
				commands += w.command.size();
				actions += w.tactics.size();
				motors += w.motor.size();
			}
		}
		if (!motors || (stage >= 5 && !actions) || (stage >= 7 && !commands))
		{
			throw std::runtime_error("incomplete hierarchical rollout: increase episode count or duration");
		}
		opt.update(model, batch, rng, run.rewardOnly);
		++model.rounds;
		log << t << ',' << stage << ',' << total << ',' << commands << ',' << actions << ',' << motors << ',' << packets;
		for (float x : opt.observed) { log << ',' << x; }
		for (float x : opt.multiplier) { log << ',' << x; }
		std::cout << "round " << t << " " << lessons[stage-1] << " reward " << total;
		// Keep validation seeds and promotion timing independent of process restarts.
		if (t == 1 || t % 2 == 0)
		{
			const Evaluation val = evaluate(scenario, model, checks, duration, 82000000 + stage*10000 + (t%4)*100, stage);
			const auto* reason = val.failure(stage);
			const bool pass = !reason;
			log << ',' << val.reward << ',' << val.error << ',' << pass;
			streak = pass ? streak+1 : 0;
			if (stage >= 7 && streak >= 2)
			{
				const Evaluation candidate = evaluate(scenario,model,checks,seconds,81000000,7);
				if (candidate.passes(7) && candidate.better(high))
				{
					best = model;
					high = candidate;
					selected = t;
				}
			}
			log << ',' << selected << ',' << streak << ',' << (reason ? reason : "pass") << ',' << val.impact << ',' << val.reverse;
			for (float x : val.cost) { log << ',' << x; }
			if (reason) { std::cout << " validation " << reason; }
			if (streak == 2)
			{
				run.graduated = t;
				if (stage < 8) { ++stage; streak = 0; }
				else { std::cout << " transfer passed"; }
			}
		}
		else { log << ",,,," << selected << ',' << streak << ",,,,,,"; }
		run.history += log.str() + '\n';
		run.completed = t;
		run.save(output,model,opt,rng);
		std::cout << " next stage " << stage << " best " << selected << std::endl;
	}
	std::ostringstream report;
	report << "stage,mode,seed,return,launched,received,changed,aircraft_seconds,separation,stability,intervention,"
		"overlap_s,terrain_s,reverse_s,stall_s,plans,corrected,infeasible,error,hull_contact_s,invalid,held_fire,"
		"peer_risk,floor_risk,ship_risk,invalid_path,held_state,held_peer,held_ship,model_rounds,policy,selected_round\n";
	const auto& assessed = selected ? best : model;
	std::cout << "Holdout policy " << (selected ? "selected" : "latest (not deployed)") << " round " << assessed.rounds << '\n';
	for (int level : {7,8})
		for (bool silent : {false, true}) { evaluate(scenario, assessed, 2 * checks, seconds, 91000000, level, silent, &report, selected); }
	if (!selected) { std::cout << "No new deployment. Existing fleet.txt was left untouched. Current stage " << stage << '\n'; }
	std::cout << "selected round " << selected << " (0 = no selection)" << std::endl;
	publishFile(output / "holdout.csv", report.str());
	return 0;
}
catch (const std::exception& e)
{
	std::cerr << e.what() << '\n';
	return 1;
}
