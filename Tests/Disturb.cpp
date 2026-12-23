// The carrier in turbulence and with imperfect instruments. Tests/disturb.cmd writes the table of the dev log.
#include "../Source/SkyCarrier/FlightModel.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <future>
#include <random>
#include <string>
#include <vector>

using namespace flight;

constexpr double Pi = 3.14159265358979323846, Deg = Pi / 180, Dt = 1. / 120;

struct Case
{
	const char* name;
	double gust = 0;   // m/s, standard deviation
	double noise = 0;  // times the instruments below
	double delay = 0;  // s
	bool tip = false, told = true; // right wing tip lost at 60 s, and whether the computer learns what is left
	double filter = 0; // s, smoothing of the measurements
	double throttle = .45;
};

/** Dryden turbulence above 600 m, every axis as a first-order lag. `spin` is its rolling part over the whole span. */
struct Turbulence
{
	static constexpr double Scale = 533, Span = 1099;
	double sigma;
	Vec gust;
	double spin = 0;
	static void lag(double& x, double sigma, double tau, double z)
	{
		const double keep = std::exp(-Dt / tau);
		x = x * keep + sigma * std::sqrt(1 - keep * keep) * z;
	}
	template<class R> void step(double speed, R& roll)
	{
		for (double* g : { &gust.x, &gust.y, &gust.z }) { lag(*g, sigma, Scale / speed, roll()); }
		const double rate = sigma * std::sqrt(.8 * Pi * Pi / (8 * Span) * std::cbrt(Pi / (4 * Span)) / std::cbrt(Scale * Scale));
		lag(spin, rate, 4 * Span / (Pi * speed), roll());
	}
};

using Reading = std::array<double, 9>;
// White noise per 1/120 s sample and a bias that stays for the whole flight, same order.
constexpr Reading Noise = { 1, .1 * Deg, .1 * Deg, .3 * Deg, .3 * Deg, .01, .1 * Deg, .1 * Deg, .1 * Deg };
constexpr Reading Bias = { 1, .3 * Deg, .1 * Deg, .3 * Deg, .3 * Deg, .005, .01 * Deg, .01 * Deg, .01 * Deg };

struct Result { double bank = 0, climb = 0, alpha = 0, flap = 0, height = 0; bool lost = false; };

static Result fly(const Case& c, unsigned seed)
{
	std::mt19937 random(seed);
	std::normal_distribution<double> normal;
	const auto roll = [&] { return normal(random); };
	FlightModel m({ 0, 0, 5200 }, 0, 152);
	m.knowsLoss = c.told;
	Turbulence air{ c.gust };
	Reading bias, smooth{};
	for (size_t i = 0; i < bias.size(); ++i) { bias[i] = c.noise * Bias[i] * roll(); }
	std::deque<Reading> past;
	Result r;
	double flap = 0;
	int n = 0;
	for (int i = 0; i < 300 * 120; ++i)
	{
		const double t = i * Dt;
		if (c.tip && i == 60 * 120) { m.tearOff(1, 405); }
		air.step(m.airspeed(), roll);
		m.wind = air.gust;
		m.windSpin = { air.spin, 0, 0 };
		const Reading truth = { m.airspeed(), m.bank(), m.climb(), m.alpha(), m.sideslip(), m.loadFactor(), m.rates.x, m.rates.y, m.rates.z };
		Reading seen;
		for (size_t k = 0; k < seen.size(); ++k) { seen[k] = truth[k] + bias[k] + c.noise * Noise[k] * roll(); }
		past.push_back(seen);
		if (past.size() > size_t(std::lround(c.delay / Dt)) + 1) { past.pop_front(); }
		const double keep = c.filter > 0 && i ? std::exp(-Dt / c.filter) : 0;
		Reading e;
		for (size_t k = 0; k < e.size(); ++k) { smooth[k] = smooth[k] * keep + past.front()[k] * (1 - keep); e[k] = smooth[k] - truth[k]; }
		m.errors = { e[0], e[1], e[2], e[3], e[4], e[5], { e[6], e[7], e[8] } };
		// Level for two minutes, then a 20 degree turn.
		const Command want{ t < 120 ? 0 : 20 * Deg, 0, c.throttle };
		m.advance(Dt, want);
		r.lost |= !std::isfinite(m.position.z) || std::fabs(m.bank()) > 60 * Deg || m.alpha() > 15 * Deg;
		r.alpha = std::max(r.alpha, m.alpha() / Deg);
		const double moved = std::fabs(m.elevatorAngle() - flap) / Dt / Deg;
		flap = m.elevatorAngle();
		if ((t > 60 && t < 120) || t > 150)
		{
			++n;
			r.bank += std::pow((m.bank() - want.bank) / Deg, 2);
			r.climb += std::pow(m.climb() / Deg, 2);
			r.flap += moved;
			r.height = std::max(r.height, std::fabs(m.position.z - 5200));
		}
	}
	r.bank = std::sqrt(r.bank / n);
	r.climb = std::sqrt(r.climb / n);
	r.flap /= n;
	return r;
}

static std::string row(const Case& c, int seeds, unsigned first)
{
	Result s;
	int lost = 0;
	for (int i = 0; i < seeds; ++i)
	{
		const Result r = fly(c, first + i);
		s.bank += r.bank / seeds; s.climb += r.climb / seeds; s.flap += r.flap / seeds; s.height += r.height / seeds;
		s.alpha = std::max(s.alpha, r.alpha);
		lost += r.lost;
	}
	char text[160];
	std::snprintf(text, sizeof text, "%-26s %9.3f %9.3f %9.2f %11.2f %9.1f %3d/%d", c.name, s.bank, s.climb, s.alpha, s.flap, s.height, lost, seeds);
	return text;
}

/** Arguments: flights per case, first seed. A flight is lost beyond the 15 degree stall or 60 degrees of bank. */
int main(int argc, char** argv)
{
	const int seeds = argc > 1 ? std::atoi(argv[1]) : 40;
	const unsigned first = argc > 2 ? std::atoi(argv[2]) : 1000;
	const Case cases[] = {
		{ "calm, exact" },
		{ "gusts 1.5", 1.5 }, { "gusts 3", 3 }, { "gusts 6", 6 }, { "gusts 6, more power", 6, 0, 0, false, true, 0, .8 },
		{ "noise x1", 0, 1 }, { "noise x3", 0, 3 }, { "gusts 3, noise x1", 3, 1 },
		{ "  0.1 s late", 3, 1, .1 }, { "  0.2 s late", 3, 1, .2 }, { "  0.3 s late", 3, 1, .3 }, { "  0.4 s late", 3, 1, .4 }, { "  0.5 s late", 3, 1, .5 },
		{ "  filter 0.1 s", 3, 1, 0, false, true, .1 }, { "  filter 0.3 s", 3, 1, 0, false, true, .3 }, { "  filter 0.5 s", 3, 1, 0, false, true, .5 }, { "  filter 1 s", 3, 1, 0, false, true, 1 },
		{ "  filter 0.1 s, 0.1 s late", 3, 1, .1, false, true, .1 }, { "  filter 0.3 s, 0.1 s late", 3, 1, .1, false, true, .3 }, { "  filter 0.3 s, 0.2 s late", 3, 1, .2, false, true, .3 },
		{ "tip lost, told", 3, 1, 0, true, true, 0, .6 }, { "tip lost, not told", 3, 1, 0, true, false, 0, .6 },
	};
	std::vector<std::string> rows(std::size(cases));
	std::atomic<size_t> next = 0;
	std::vector<std::future<void>> workers;
	for (int w = 0; w < 6; ++w)
	{
		workers.push_back(std::async(std::launch::async, [&] { for (size_t i; (i = next++) < rows.size();) { rows[i] = row(cases[i], seeds, first); } }));
	}
	for (auto& w : workers) { w.get(); }
	std::printf("%-26s %9s %9s %9s %11s %9s %6s\n", "case", "bank deg", "climb deg", "alpha max", "flap deg/s", "height m", "lost");
	for (const std::string& r : rows) { std::puts(r.c_str()); }
}
