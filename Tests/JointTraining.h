#pragma once

// One batch of paired simulations updates the commander by mirrored ES, the
// shared tactics actor by MAPPO and the shared motor actor by continuous PPO.
struct Joint
{
	Commander::Policy command = Commander::Learned;
	Net team = Battle::learnedTeam();
	NeuralPilot motor = control::warmStart(Battle::learnedPilot());

	double test(const char* name, int games, unsigned seed) const
	{
		auto p = Battle::learnedPilot();
		p.network = &motor;
		return exam(name, &team, games, seed, p, true, command);
	}

	bool save() const
	{
		std::ofstream file("joint.txt");
		file << std::setprecision(17);
		const auto write = [&](const auto& weights)
		{
			for (const auto v : weights)
			{
				if (!std::isfinite(v)) { return false; }
				file << v << ",\n";
			}
			return true;
		};
		return write(command) && write(team.weights) && write(motor.weights) && file.flush();
	}
};

template<class T>
static double distanceFrom(const T& a, const T& b)
{
	double sum = 0;
	for (size_t i = 0; i < a.size(); ++i) { sum += (a[i] - b[i]) * (a[i] - b[i]); }
	return std::sqrt(sum);
}

static void compareJoint(const Joint& best, int games, unsigned seed)
{
	const Joint initial;
	exam("CEM", &initial.team, games, seed, Battle::learnedPilot(), true);
	initial.test("warm", games, seed);
	best.test("joint", games, seed);
	auto p = Battle::learnedPilot();
	for (const NeuralPilot* net : std::array<const NeuralPilot*, 3>{ nullptr, &initial.motor, &best.motor })
	{
		p.network = net;
		const auto scores = evaluate(p, seed == 980000 ? 100000 : 110000, 1024);
		std::printf("%s tracking: velocity error %.4f, slew %.4f, loss %.4f\n",
			!net ? "CEM" : net == &initial.motor ? "warm" : "joint", scores.error, scores.slew, scores.loss());
	}
}

static int trainJoint(int rounds, int games)
{
	std::mt19937 random(193);
	if (checkGradient(random) > .02) { return 1; }
	std::normal_distribution<float> normal;
	const Joint initial;
	Joint current = initial, best;
	control::Trainer trainer(random);
	Net critic(CriticIn, 1);
	for (auto& w : critic.weights) { w = .08f * normal(random); }
	Adam adamA, adamC;
	double bestScore = -1;
	int bestRound = 0;
	constexpr int pairs = 12;
	for (int t = 1; t <= rounds; ++t)
	{
		const int stage = t * 4 <= rounds ? 0 : t * 2 <= rounds ? 1 : 2;
		const int size[] = { 8, 24, 40 }, foes[] = { 6, 14, 30 };
		std::array<Commander::Policy, pairs> noise;
		std::vector<Raid> jobs;
		for (int k = 0; k < pairs; ++k)
		{
			for (auto& z : noise[k]) { z = normal(random); }
			const unsigned seed = random() % 800000;
			const int own = size[stage] + int(random() % (stage + 1)) * 8;
			for (double sign : { 1., -1. })
			{
				Raid job{ own, foes[stage], Plan(k % Plans), seed };
				for (size_t j = 0; j < job.command.size(); ++j)
				{
					job.command[j] = current.command[j] + sign * .6 * noise[k][j];
				}
				jobs.push_back(std::move(job));
			}
		}
		spread(jobs.size(), [&](size_t i, int)
		{
			collect(jobs[i], current.team, critic, true, &current.motor, &trainer.critic);
		});
		std::vector<Sample> actions;
		std::vector<control::Step> controls;
		for (const auto& job : jobs)
		{
			actions.insert(actions.end(), job.samples.begin(), job.samples.end());
			controls.insert(controls.end(), job.controls.begin(), job.controls.end());
		}
		if (actions.size() <= 512 || controls.empty()) { std::puts("insufficient joint rollout"); return 1; }
		for (int k = 0; k < pairs; ++k)
		{
			const double delta = jobs[2*k].score - jobs[2*k+1].score;
			for (size_t j = 0; j < current.command.size(); ++j)
			{
				current.command[j] += .035 * std::clamp(delta, -1., 1.) * noise[k][j] / pairs;
			}
		}
		learn(actions, current.team, critic, adamA, adamC, 8e-5f, random);
		trainer.update(current.motor, controls, random);
		std::printf("round %3d: %zu team, %zu motor steps | parameter changes from start ES %.6f MAPPO %.6f PPO %.6f\n",
			t, actions.size(), controls.size(), distanceFrom(initial.command, current.command),
			distanceFrom(initial.team.weights, current.team.weights), distanceFrom(initial.motor.weights, current.motor.weights));
		std::fflush(stdout);
		if (t % 5 == 0 || t == rounds)
		{
			const double score = current.test("validation", 2, 810000);
			if (score > bestScore) { best = current; bestScore = score; bestRound = t; }
		}
	}
	if (!bestRound || best.command == initial.command || best.team.weights == initial.team.weights ||
		best.motor.weights == initial.motor.weights || !best.save())
	{
		std::puts("joint checkpoint failed: check parameter updates and output path");
		return 1;
	}
	std::printf("selected round %d, saved joint.txt\n", bestRound);
	compareJoint(best, games, 980000);
	return 0;
}

/** Whole duels, every other wing of ours strikes. Returns how far ahead our hull ends, -1 to 1, which tells two policies apart sooner than who won. */
static double duels(const char* name, const Joint& policy, int games, unsigned seeds)
{
	struct Out { double won, lost, ahead, time; };
	std::vector<Out> out(games);
	auto p = Battle::learnedPilot();
	p.network = &policy.motor;
	spread(out.size(), [&](size_t i, int)
	{
		DuelRaid r(seeds + unsigned(i));
		r.battle.commander.adviceReach = 1;
		r.battle.commander.policy = policy.command;
		r.battle.pilot = p;
		r.battle.team.net = &policy.team;
		r.d.play();
		const double own = std::max(r.d.hull[0], 0.), foe = std::max(r.d.hull[1], 0.);
		out[i] = { double(r.won()), double(own <= 0), (own - foe) / 100, r.d.now };
	});
	Out s{};
	double var = 0;
	for (const Out& o : out) { s.won += o.won / games; s.lost += o.lost / games; s.ahead += o.ahead / games; s.time += o.time / games; }
	for (const Out& o : out) { var += (o.ahead - s.ahead) * (o.ahead - s.ahead) / games; }
	std::printf("%-10s %d duels: won %.3f +-%.3f, lost %.3f, ahead %+.3f +-%.3f, %.0f s\n", name, games, s.won, std::sqrt(s.won * (1 - s.won) / games), s.lost, s.ahead, std::sqrt(var / games), s.time);
	std::fflush(stdout);
	return s.ahead;
}

/** The same decisions from a network that also sees the fuel and chooses a pace. At first it mostly leaves that to the rules. */
static Net widened(const Net& old)
{
	if (old.out > Moves) { return old; }
	constexpr int H = Net::Hidden;
	Net net(Team::Full, Moves + Paces);
	auto to = net.weights.begin();
	auto from = old.weights.begin();
	for (int j = 0; j < H; ++j)
	{
		to = std::copy(from, from + Team::Seen, to);
		*to++ = 0;
		*to++ = from[Team::Seen];
		from += Team::Seen + 1;
	}
	std::copy(from, old.weights.end(), to);
	net.weights[net.size() - (H + 1) * (Paces - 1) - 1] = 1;
	return net;
}

/**
 * Goes on from the JointStack in the build, half raids and half duels. With `pace` it learns when to be fast as well,
 * in raids that grow from a few drones to full size before the duels join in. Writes joint.txt only if something beat the start.
 */
static int retrainJoint(int rounds, int games, bool pace)
{
	std::mt19937 random(727);
	if (checkGradient(random) > .02) { return 1; }
	std::normal_distribution<float> normal;
	Battle built(0);
	built.useJointStack();
	const Joint initial{ built.commander.policy, *built.team.net, *built.pilot.network };
	Joint current = initial, best = initial;
	if (pace) { current.team = widened(initial.team); }
	const Joint start = current;
	control::Trainer trainer(random);
	Net critic(CriticIn, 1);
	for (auto& w : critic.weights) { w = .08f * normal(random); }
	Adam adamA, adamC;
	// Raids are nearly always won, so they only guard against forgetting.
	const auto grade = [&](const Joint& j) { return duels("  check", j, 128, 7300000) + j.test("  check", 4, 810000); };
	double bestScore = grade(initial);
	int bestRound = 0;
	constexpr int pairs = 12, Warm = 4; // rounds in which only the fresh critics learn
	for (int t = 1; t <= rounds; ++t)
	{
		std::array<Commander::Policy, pairs> noise;
		std::vector<Raid> jobs;
		const int stage = pace ? std::min(5 * t / rounds, 2) : 2;
		for (int k = 0; k < pairs; ++k)
		{
			for (auto& z : noise[k]) { z = normal(random); }
			const bool duel = stage == 2 && k % 2;
			Raid job{ duel ? 80 : 40 + int(random() % 3) * 8, duel ? 80 : 30, Plan(k / 2 % Plans), unsigned(random() % 800000) };
			job.duel = duel;
			if (stage < 2) { job.own = stage ? 24 : 8; job.foes = stage ? 16 : 6; }
			for (const double sign : { 1., -1. })
			{
				for (size_t j = 0; j < job.command.size(); ++j) { job.command[j] = current.command[j] + sign * .6 * noise[k][j]; }
				jobs.push_back(job);
			}
		}
		spread(jobs.size(), [&](size_t i, int) { collect(jobs[i], current.team, critic, true, &current.motor, &trainer.critic); });
		std::vector<Sample> actions;
		std::vector<control::Step> controls;
		double won[2] = {}, score[2] = {}, paces[Paces] = {}, choices = 0;
		for (const Raid& job : jobs)
		{
			actions.insert(actions.end(), job.samples.begin(), job.samples.end());
			controls.insert(controls.end(), job.controls.begin(), job.controls.end());
			won[job.duel] += double(job.won) / (stage < 2 ? 2 * pairs : pairs);
			score[job.duel] += job.score / (stage < 2 ? 2 * pairs : pairs);
			for (int i = 0; i < Paces; ++i) { paces[i] += job.paces[i]; choices += job.paces[i]; }
		}
		if (actions.size() <= 512 || controls.empty()) { std::puts("insufficient joint rollout"); return 1; }
		if (t > Warm)
		{
			for (int k = 0; k < pairs; ++k)
			{
				const double delta = jobs[2 * k].score - jobs[2 * k + 1].score;
				for (size_t j = 0; j < current.command.size(); ++j) { current.command[j] += .035 * std::clamp(delta, -1., 1.) * noise[k][j] / pairs; }
			}
		}
		learn(actions, current.team, critic, adamA, adamC, t > Warm ? pace ? 2.5e-4f : 8e-5f : 0, random);
		trainer.update(current.motor, controls, random);
		if (t <= Warm) { current.motor = initial.motor; }
		std::printf("round %3d: %zu team, %zu motor steps | raids won %.2f score %.2f, duels won %.2f score %.2f | moved ES %.3f MAPPO %.3f PPO %.3f\n",
			t, actions.size(), controls.size(), won[0], score[0], won[1], score[1], distanceFrom(initial.command, current.command),
			distanceFrom(start.team.weights, current.team.weights), distanceFrom(initial.motor.weights, current.motor.weights));
		if (pace) { std::printf("           pace: rules %.2f slow %.2f cruise %.2f fast %.2f\n", paces[0] / choices, paces[1] / choices, paces[2] / choices, paces[3] / choices); }
		std::fflush(stdout);
		if (t > Warm && (t % 5 == 0 || t == rounds))
		{
			if (const double s = grade(current); s > bestScore) { best = current; bestScore = s; bestRound = t; }
		}
	}
	std::printf("selected round %d\n", bestRound);
	// Battles neither trained on nor picked by.
	for (const Joint* j : { &initial, static_cast<const Joint*>(&best) })
	{
		const char* name = j == &best ? "retrained" : "before";
		duels(name, *j, games * 16, 7500000);
		j->test(name, games, 980000);
	}
	if (!bestRound) { std::puts("nothing beat the start, joint.txt not written"); return 0; }
	return best.save() ? 0 : 1;
}
