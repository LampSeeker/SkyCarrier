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

