#pragma once
#include "RobustTraining.h"

namespace robust
{
inline int audit(const fs::path& dir, int games)
{
	if (games < 1 || games > 1000) { throw std::runtime_error("use 1..1000 seeds per case"); }
	Run run;
	run.load(dir);
	if (run.step != FlightSteps + run.rounds) { throw std::runtime_error("finish the run before the held-out audit"); }
	const Stack candidate(run.best), scratchModel(baseline());
	Battle b(1);
	b.useJointStack();
	const Stack previous(b.commander.policy, *b.team.net, *b.pilot.network, b.pilot.pathGain);
	auto swapped = candidate;
	swapped.motor = scratchModel.motor;
	struct Arm { const char* name; const Stack& model; Variant variant; };
	const Arm arms[] = {
		{ "Rules", candidate, Variant::Rules }, { "JointStack", previous, Variant::Full },
		{ "ScratchStack", scratchModel, Variant::Full }, { "NoCommander", candidate, Variant::NoCommander },
		{ "NoTeam", candidate, Variant::NoTeam }, { "MaskFriends", candidate, Variant::MaskFriends },
		{ "OldPilot", swapped, Variant::Full }, { "RobustStack", candidate, Variant::Full }
	};
	std::ostringstream summary, rows, flights, decisions;
	decisions << "environment,arm,rules,press,flank,free,support,evade\n";
	summary << "environment,arm,games,wins,loss,hull,left,error_mps,slew\n";
	rows << "environment,arm,seed,own,plan,won,loss,hull,left,error_mps,slew\n";
	flights << "environment,arm,error_mps,slew,altitude_m,recovery_s,stall_fraction\n";
	for (const double level : { 0., 1.5 })
	{
		const char* environment = level ? "stress" : "normal";
		for (const auto& arm : arms)
		{
			const std::string name = arm.name;
			if (name == "Rules" || name == "ScratchStack" || name == "JointStack" || name == "RobustStack")
			{
				const auto policy = name == "Rules" ? PilotPolicy{} : arm.model.pilot();
				const auto f = fly(policy, 4100000, 512, level);
				flights << environment << ',' << name << ',' << f.error << ',' << f.slew << ',' << f.altitude << ',' << f.recovery << ',' << f.stalled << '\n';
				if (level)
				{
					std::ostringstream trace;
					trace << "case,t,x,y,z,speed,target,alpha,roll,pitch\n";
					fly(policy, 4100000, 4, level, &trace);
					publish(dir/(name + "-trace.csv"), trace.str());
				}
			}
			const int count = games * 16;
			std::vector<Trial> trials(count);
			std::vector<std::array<int, Moves>> counts(count);
			constexpr int sizes[] = {40,44,48,56};
			parallel(count, [&](int i)
			{
				trials[i] = simulate(arm.model, 4200000 + i/16, sizes[i/4%4], 30, Plan(i%4), level, arm.variant, false, &counts[i]);
			});
			decisions << environment << ',' << name;
			for (int move = 0; move < Moves; ++move)
			{
				long long total = 0;
				for (const auto& bins : counts) { total += bins[move]; }
				decisions << ',' << total;
			}
			decisions << '\n';
			publish(dir/"decisions.csv", decisions.str());
			Trial avg{};
			for (int i = 0; i < count; ++i)
			{
				const auto& r = trials[i];
				if (!std::isfinite(r.loss)) { throw std::runtime_error("non-finite trial"); }
				rows << environment << ',' << name << ',' << 4200000+i/16 << ',' << sizes[i/4%4] << ',' << i%4 << ','
					<< r.won << ',' << r.loss << ',' << r.hull << ',' << r.left << ',' << r.error << ',' << r.slew << '\n';
				avg.won += r.won; avg.loss += r.loss/count; avg.hull += r.hull/count;
				avg.left += r.left/count; avg.error += r.error/count; avg.slew += r.slew/count;
			}
			summary << environment << ',' << name << ',' << count << ',' << avg.won << ',' << avg.loss << ','
				<< avg.hull << ',' << avg.left << ',' << avg.error << ',' << avg.slew << '\n';
			std::printf("%s %s %.0f/%d loss %.5f\n", environment, arm.name, avg.won, count, avg.loss);
			std::fflush(stdout);
			publish(dir/"summary.csv", summary.str());
			publish(dir/"flights.csv", flights.str());
		}
	}
	publish(dir/"trials.csv", rows.str());
	return 0;
}
}
