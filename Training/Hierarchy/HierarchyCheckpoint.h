#pragma once
#include "HierarchyPPO.h"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>

namespace hierarchy_training
{
namespace fs = std::filesystem;

// Commit a whole round at once. The checkpoint is authoritative if publishing a CSV
// or an inference snapshot is interrupted. Never try to resume from actor weights.
inline void publishFile(const fs::path& path, const std::string& bytes)
{
	auto temp = path;
	temp += ".tmp";
	std::ofstream out(temp, std::ios::binary | std::ios::trunc);
	out << bytes;
	out.close();
	if (!out) { throw std::runtime_error("cannot write " + temp.string()); }
	fs::rename(temp,path);
}

inline std::string actorFile(const FleetModel& model)
{
	std::ostringstream bytes;
	if (!model.write(bytes)) { throw std::runtime_error("invalid actor weights"); }
	return bytes.str();
}

struct TrainingRun
{
	lab::Scenario scenario = lab::Scenario::Defense;
	int completed = 0, episodes = 12, seconds = 180, stage = 1, streak = 0, selected = 0;
	int graduated = 0;
	unsigned trainingSeed = 6724;
	bool rewardOnly = false;
	FleetModel best;
	Evaluation high;
	std::string history = "round,stage,return,commands,tactics,motor_steps,packets,separation,stability,intervention,lambda_sep,lambda_stab,lambda_int,validation,error,pass,best_round,streak,validation_reason,validation_impact,validation_reverse,validation_separation,validation_stability,validation_intervention\n";

	void publish(const fs::path& dir, const FleetModel& model) const
	{
		publishFile(dir/"training.csv",history);
		publishFile(dir/"latest.txt",actorFile(model));
		if (selected) { publishFile(dir/"fleet.txt",actorFile(best)); }
		if (completed && graduated == completed)
		{
			const int passed = stage == 8 && streak >= 2 ? 8 : stage-1;
			publishFile(dir/("stage-"+std::to_string(passed)+".txt"),actorFile(model));
		}
	}

	void save(const fs::path& dir, const FleetModel& model, const Optimizer& opt, const std::mt19937& rng) const
	{
		std::ostringstream out;
		out << std::setprecision(std::numeric_limits<double>::max_digits10)
			<< "SKY_HIERARCHY_RUN_3 " << (scenario == lab::Scenario::Duel ? "duel " : "defense ")
			<< completed << ' ' << episodes << ' ' << seconds << ' ' << stage
			<< ' ' << streak << ' ' << selected << ' ' << graduated << ' ' << trainingSeed << ' ' << rewardOnly << '\n' << rng << '\n'
			<< std::quoted(actorFile(model)) << '\n' << std::quoted(actorFile(best)) << '\n';
		const auto number = [&](double x)
		{
			if (!std::isfinite(x)) { throw std::runtime_error("non-finite training state"); }
			out << x << ' ';
		};
		for (auto x : {high.reward,high.error,high.exposure,high.impact,high.reverse,high.overlap,high.hull,high.floor}) { number(x); }
		out << high.invalid << ' ' << high.noFlight << ' ';
		for (float x : high.cost) { number(x); }
		for (float x : opt.multiplier) { number(x); }
		for (float x : opt.observed) { number(x); }
		for (float x : opt.critic.weights) { number(x); }
		for (const Adam* a : {&opt.director,&opt.worker,&opt.motor,&opt.attention,&opt.value})
		{
			out << '\n' << a->t << ' ' << a->m.size() << ' ';
			for (float x : a->m) { number(x); }
			for (float x : a->v) { number(x); }
		}
		out << '\n' << std::quoted(history) << "\nEND\n";
		if (!out) { throw std::runtime_error("failed to serialize training state"); }
		publishFile(dir/"checkpoint.txt",out.str());
		publish(dir,model);
	}

	static std::string readHeader(std::istream& in, lab::Scenario expected)
	{
		std::string tag;
		in >> tag;
		std::string mode = "duel"; // Versions 1 and 2 always ran two carriers.
		if (tag == "SKY_HIERARCHY_RUN_3") { in >> mode; }
		else if (tag != "SKY_HIERARCHY_RUN_1" && tag != "SKY_HIERARCHY_RUN_2")
		{
			throw std::runtime_error("invalid hierarchy checkpoint header");
		}
		if (!in || mode != (expected == lab::Scenario::Duel ? "duel" : "defense"))
		{
			throw std::runtime_error("checkpoint scenario mismatch: " + mode);
		}
		return tag;
	}

	void load(const fs::path& dir, FleetModel& model, Optimizer& opt, std::mt19937& rng)
	{
		std::ifstream in(dir/"checkpoint.txt",std::ios::binary);
		if (!in) { throw std::runtime_error("no training checkpoint in " + dir.string()); }
		const auto invalid = [] { throw std::runtime_error("invalid or incompatible hierarchy checkpoint"); };
		std::string tag = readHeader(in, scenario);
		in >> completed >> episodes >> seconds >> stage >> streak >> selected >> graduated;
		if (tag != "SKY_HIERARCHY_RUN_1") { in >> trainingSeed >> rewardOnly; }
		if (!(in >> rng) || completed < 0 || episodes < 1 || seconds < 1 || seconds > 900 ||
			stage < 1 || stage > 8 || streak < 0 || streak > completed || selected < 0 || selected > completed ||
			graduated < 0 || graduated > completed || (stage < 8 && streak > 1)) { invalid(); }
		for (auto* actor : {&model,&best})
		{
			std::string bytes;
			if (!(in >> std::quoted(bytes))) { invalid(); }
			std::istringstream snapshot(bytes);
			if (!actor->read(snapshot)) { invalid(); }
		}
		if (model.rounds < unsigned(completed) || model.rounds - unsigned(completed) + unsigned(selected) != best.rounds ||
			model.scratch != best.scratch) { invalid(); }
		const auto read = [&](auto& x) { if (!(in >> x) || !std::isfinite(x)) { invalid(); } };
		for (auto* x : {&high.reward,&high.error,&high.exposure,&high.impact,&high.reverse,&high.overlap,&high.hull,&high.floor}) { read(*x); }
		if (!(in >> high.invalid >> high.noFlight) || high.invalid < 0 || high.noFlight < 0) { invalid(); }
		for (auto& x : high.cost) { read(x); }
		for (auto& x : opt.multiplier) { read(x); if (x < 0 || x > 20) { invalid(); } }
		for (auto& x : opt.observed) { read(x); }
		for (auto& x : opt.critic.weights) { read(x); }
		const auto moments = [&](Adam& a, size_t count)
		{
			size_t n = 0;
			if (!(in >> a.t >> n) || a.t < 0 || a.t == std::numeric_limits<int>::max() || n != (a.t ? count : 0)) { invalid(); }
			a.m.resize(n);
			a.v.resize(n);
			for (auto& x : a.m) { read(x); }
			for (auto& x : a.v) { read(x); if (x < 0) { invalid(); } }
		};
		moments(opt.director,model.director.weights.size());
		moments(opt.worker,model.worker.weights.size());
		moments(opt.motor,model.motor.weights.size());
		moments(opt.attention,pack(model.messages).size());
		moments(opt.value,opt.critic.weights.size());
		const auto header = history;
		if (!(in >> std::quoted(history) >> tag) || tag != "END" || !history.starts_with(header) ||
			std::count(history.begin(),history.end(),'\n') != static_cast<long long>(completed)+1 ||
			!(in >> std::ws).eof() || (selected && !high.passes(7))) { invalid(); }
	}
};
}
