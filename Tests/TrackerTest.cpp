// Checks the drone's camera and InEKF against a weaving target. Built and run by Tests/run.cmd.
#include "../Source/SkyCarrier/TargetTracker.h"

#include <cmath>
#include <cstdio>

using namespace flight;

static int failures = 0;

static void check(const char* what, double value, double low, double high)
{
	const bool ok = value >= low && value <= high;
	failures += !ok;
	std::printf("%s %-46s %10.3f  [%g, %g]\n", ok ? "ok  " : "FAIL", what, value, low, high);
}

// Distance by which a shot aimed at one point passes another.
static double miss(const Vec& self, const Vec& aim, const Vec& target)
{
	return length(cross(aim - self, target - self)) / length(aim - self);
}

struct Target
{
	Vec at, speed;
};

// Crosses at 240 m/s, turning left and right at the given load.
static Target weave(double t, double g)
{
	const double w = .8, a = g * FlightModel::Gravity / w / w;
	return { { 350, -1500 + 240 * t, 5200 + a * std::sin(w * t) }, { 0, 240, a * w * std::cos(w * t) } };
}

int main()
{
	const auto run = [](double g, double dt)
	{
		struct { double position = 0, raw = 0, aim = 0, rawAim = 0, speed = 0, hits = 0, rawHits = 0; } r;
		int n = 0;
		for (unsigned seed = 1; seed <= 40; ++seed)
		{
			TargetTracker tracker(seed);
			for (double t = 0; t < 12; t += dt)
			{
				const Target target = weave(t, g);
				const Vec self{ 0, -1500 + 235 * t, 5200 };
				tracker.advance(dt, self, { 1, 0, 0 }, target.at);
				if (t < 3 || !tracker.tracking()) { continue; }
				const double aim = miss(self, tracker.position(), target.at), rawAim = miss(self, tracker.raw(), target.at);
				r.position += length(tracker.position() - target.at);
				r.raw += length(tracker.raw() - target.at);
				r.speed += length(tracker.velocity() - target.speed);
				r.aim += aim;
				r.rawAim += rawAim;
				r.hits += aim < 10;
				r.rawHits += rawAim < 10;
				++n;
			}
		}
		for (double* v : { &r.position, &r.raw, &r.aim, &r.rawAim, &r.speed, &r.hits, &r.rawHits }) { *v /= n; }
		return r;
	};
	std::puts("tracking, target at 350 m");
	const auto calm = run(0, 1.0 / 60), hard = run(5, 1.0 / 60), slow = run(5, 1.0 / 30);
	check("level target: filtered over raw position error", calm.position / calm.raw, 0, 0.5);
	check("level target: speed error m/s", calm.speed, 0, 25);
	check("5 g weave: position error m", hard.position, 0, 20);
	check("5 g weave: filtered over raw position error", hard.position / hard.raw, 0, 0.6);
	check("5 g weave: aim error m", hard.aim, 0, 7);
	check("5 g weave: raw aim error m", hard.rawAim, 15, 40);
	check("5 g weave: aim within 10 m", hard.hits, 0.8, 1);
	check("5 g weave: raw aim within 10 m", hard.rawHits, 0, 0.3);
	check("30 fps over 60 fps aim error", slow.aim / hard.aim, 0.7, 1.4);

	std::puts("losing sight");
	{
		TargetTracker tracker(1);
		double t = 0;
		const auto fly = [&](double seconds, double nose)
		{
			for (const double end = t + seconds; t < end; t += 1.0 / 60) { tracker.advance(1.0 / 60, { 0, 0, 5200 }, { nose, 0, 0 }, weave(t, 0).at); }
		};
		fly(4, 1);
		fly(1, -1); // turned away, the airframe hides the target
		check("coasts for a second: position error m", length(tracker.position() - weave(t, 0).at), 0, 60);
		fly(1.5, -1);
		check("gives up after two seconds", tracker.tracking(), 0, 0);
		fly(0.5, 1);
		check("finds the target again", tracker.tracking(), 1, 1);
	}
	std::printf("%s\n", failures ? "FAILED" : "ALL PASSED");
	return failures != 0;
}
