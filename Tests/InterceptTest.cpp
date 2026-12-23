// The missile defence range: the same salvos against each kind of defence. Built and run by Tests/intercept.cmd.
#include "Lab.h"

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <thread>

using namespace flight;

static int failures = 0;

static void check(const char* what, double value, double low, double high)
{
	const bool ok = value >= low && value <= high;
	failures += !ok;
	std::printf("%s %-58s %8.2f  [%g, %g]\n", ok ? "ok  " : "FAIL", what, value, low, high);
}

struct Result
{
	double leaks = 0, lost = 0, shots = 0, doubled = 0, downed = 0, gun = 0, blocked = 0, expired = 0, first = 0, any = 0;
	void add(const Result& r)
	{
		leaks += r.leaks; lost += r.lost; shots += r.shots; doubled += r.doubled; downed += r.downed;
		gun += r.gun; blocked += r.blocked; expired += r.expired; first += r.first; any += r.any;
	}
};

constexpr int Drones = 8; // two flights of four
constexpr MissileDefense Arms[] = { MissileDefense::Block, MissileDefense::Nearest, MissileDefense::Shared };
constexpr const char* Names[] = { "block", "nearest", "shared" };

static Result salvoAgainst(MissileDefense defense, int missiles, double range, unsigned seed)
{
	constexpr double Step = 1. / 30;
	Battle b(seed);
	b.cameras = false;
	b.missileDefense = defense;
	b.ship.at = { 0, 0, 2500 };
	b.ship.velocity = { 150, 0, 0 };
	for (int i = 0; i < Drones; ++i)
	{
		Drone d;
		d.slot = i;
		b.launch(i, b.post(d), { 0, i % 2 ? 150. : -150., 0 });
	}
	Result r;
	const auto step = [&]
	{
		b.ship.at = b.ship.at + b.ship.velocity * Step;
		b.advance(Step);
		for (const Event& e : b.events) { r.leaks += e.kind == Event::ShipHit; }
	};
	for (double t = 0; t < 10; t += Step) { step(); } // into formation
	std::mt19937 random(seed);
	for (const Vec& from : salvo(missiles, range, random)) { b.incoming(b.ship.at + from); }
	while (b.inbound()) { step(); }
	r.lost = Drones - b.count(false);
	r.shots = b.shots; r.doubled = b.doubled; r.downed = b.downed;
	r.gun = b.intercepted; r.blocked = b.blocked; r.expired = b.expired;
	r.any = b.downed > 0; r.first = b.firstDowned;
	return r;
}

/** Runs all games on every core but two. The result does not depend on how they are shared out. */
template<class R, class F> static std::vector<R> parallel(int games, F play)
{
	std::vector<R> each(games);
	std::vector<std::thread> pool;
	const int workers = std::max(1, int(std::thread::hardware_concurrency()) - 2);
	for (int w = 0; w < workers; ++w) { pool.emplace_back([&, w] { for (int g = w; g < games; g += workers) { each[g] = play(g); } }); }
	for (auto& t : pool) { t.join(); }
	return each;
}

int main(int argc, char** argv)
{
	const int games = argc > 1 ? std::max(1, std::atoi(argv[1])) : 200;
	std::ofstream csv;
	if (argc > 2)
	{
		csv.open(argv[2]);
		if (!csv) { std::printf("cannot write %s\n", argv[2]); return 1; }
		csv << "range_m,missiles,defense,seed,leaks,drones_lost,shots,doubled,downed,gun,blocked,expired,first_downed_m\n";
	}

	std::printf("%d drones, %d salvos each from three sides, means per salvo\n", Drones, games);
	std::puts("range  missiles defense   leaks  lost  shots doubled downed  gun  blocked expired  first kill m");
	Result main[3];
	for (const double range : { 2000., 8000. })
	{
		for (const int missiles : { 6, 12, 18, 24 })
		{
			for (int a = 0; a < 3; ++a)
			{
				const auto each = parallel<Result>(games, [&](int g) { return salvoAgainst(Arms[a], missiles, range, 1000 + g); });
				Result sum;
				double unaccounted = 0;
				for (int g = 0; g < games; ++g)
				{
					const Result& r = each[g];
					sum.add(r);
					unaccounted += std::abs(missiles - r.leaks - r.downed - r.gun - r.blocked - r.expired);
					if (csv.is_open())
					{
						csv << range << ',' << missiles << ',' << Names[a] << ',' << 1000 + g << ',' << r.leaks << ',' << r.lost << ',' << r.shots << ',' << r.doubled
							<< ',' << r.downed << ',' << r.gun << ',' << r.blocked << ',' << r.expired << ',' << std::lround(r.first) << '\n';
					}
				}
				const double n = games;
				std::printf("%5.0f  %8d %-8s %6.2f %5.2f %6.2f %7.2f %6.2f %4.2f %8.2f %7.2f %8.0f\n", range, missiles, Names[a],
					sum.leaks / n, sum.lost / n, sum.shots / n, sum.doubled / n, sum.downed / n, sum.gun / n, sum.blocked / n, sum.expired / n, sum.any ? sum.first / sum.any : 0);
				if (unaccounted) { check("every missile is accounted for, missing", unaccounted, 0, 0); }
				if (sum.shots > n * Drones * 2) { check("no more shots than carried", sum.shots / n, 0, Drones * 2); }
				if (range == 8000 && missiles == 12) { main[a] = sum; }
			}
		}
	}

	std::puts("12 missiles from 8 km");
	check("shared leaks against blocking", main[2].leaks / std::max(main[0].leaks, 1.), 0, .5);
	check("shared leaks against each for itself", main[2].leaks / std::max(main[1].leaks, 1.), 0, .5);
	check("drones lost with shared against blocking", main[2].lost / std::max(main[0].lost, 1.), 0, .5); // a missile may still run into one
	const Result once = salvoAgainst(MissileDefense::Shared, 12, 8000, 1000), again = salvoAgainst(MissileDefense::Shared, 12, 8000, 1000);
	check("same seed, same result", once.leaks == again.leaks && once.shots == again.shots && once.first == again.first, 1, 1);

	// What it does to the game as it is, where enemies fire from 0.6 to 2 km.
	struct Raided { double won, hull, left; };
	const int raids = std::min(games, 60);
	std::printf("whole raids of 30 against 40 drones, %d of each plan: won %%, hull, drones left\n", raids);
	for (int a = 0; a < 3; ++a)
	{
		const auto each = parallel<Raided>(raids * Plans, [&](int g)
		{
			lab::Raid r(40, 30, Plan(g % Plans), g / Plans + 1);
			r.battle.missileDefense = Arms[a];
			r.play();
			return Raided{ double(r.won()), std::max(r.hull, 0.), double(r.left()) };
		});
		Raided s{};
		for (const Raided& e : each) { s.won += e.won / each.size(); s.hull += e.hull / each.size(); s.left += e.left / each.size(); }
		std::printf("     %-8s %4.0f%% %5.1f %5.1f\n", Names[a], s.won * 100, s.hull, s.left);
	}
	std::printf("%s\n", failures ? "FAILED" : "ALL PASSED");
	return failures != 0;
}
