// Is there anything to gain from working together? Asks that of the four drone task before anybody trains on it. Tests/coop.cmd [episodes]
#include "CoopLab.h"

#include <cstdio>
#include <cstdlib>

static int failures = 0;

static void check(const char* what, double value, double low, double high)
{
	const bool ok = value >= low && value <= high;
	failures += !ok;
	std::printf("%s %-58s %8.3f  [%g, %g]\n", ok ? "ok  " : "FAIL", what, value, low, high);
}

int main(int argc, char** argv)
{
	using namespace coop;
	const int games = argc > 1 ? std::max(1, std::atoi(argv[1])) : 4000;
	struct Arm { const char* name; int (*policy)(const View&); bool cut; int team; };
	const Arm arms[] = {
		{ "one drone alone", nearest, false, 1 },
		{ "each the nearest", nearest, false, Drones },
		{ "planned, connected", planned, false, Drones },
		{ "planned, link cut", planned, true, Drones },
	};
	std::printf("%d threats, %d drones, %d charges each, %d episodes: means\n", Threats, Drones, Charges, games);
	std::puts("                        leaks  +-95%  no leak  charges  overlap s");
	double leaks[4] = {}, overlap[4] = {}, lost = 0, most = 0;
	for (int a = 0; a < 4; ++a)
	{
		double square = 0, clean = 0, spent = 0;
		for (int g = 0; g < games; ++g)
		{
			const Result r = play(arms[a].policy, 100000 + g, arms[a].cut, arms[a].team);
			leaks[a] += r.leaks / games;
			square += r.leaks * r.leaks / games;
			clean += (r.leaks == 0) * 100. / games;
			spent += r.spent / games;
			overlap[a] += r.overlap / games;
			lost += std::abs(Threats - r.leaks - r.handled);
			most = std::max(most, r.spent);
		}
		std::printf("     %-18s %5.2f  %5.2f  %5.1f%%  %6.2f  %8.2f\n", arms[a].name, leaks[a], 1.96 * std::sqrt((square - leaks[a] * leaks[a]) / games), clean, spent, overlap[a]);
	}
	check("threats unaccounted for", lost, 0, 0);
	check("most charges spent", most, 1, Drones * Charges);
	const Result one = play(planned, 5000, true), two = play(planned, 5000, true);
	check("same seed, same episode", one.leaks == two.leaks && one.spent == two.spent && one.overlap == two.overlap, 1, 1);
	std::puts("worth training on?");
	check("one drone can not do it, share leaked", leaks[0] / Threats, .5, 1);
	check("planning together against the nearest, leaks", leaks[2] / leaks[1], 0, .7);
	check("cutting the link costs leaks, room for learning", leaks[3] - leaks[2], .5, Threats);
	check("and planning cut off still beats the nearest", leaks[3] / leaks[1], 0, .95);
	std::printf("%s\n", failures ? "FAILED" : "ALL PASSED");
	return failures != 0;
}
