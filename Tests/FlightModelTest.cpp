// Checks the flight model without Unreal. Build and run with Tests/run.cmd; pass -v for time histories.
#include "../Source/SkyCarrier/FlightModel.h"

#include <cmath>
#include <cstdio>
#include <cstring>

using namespace flight;

static constexpr double Deg = 3.14159265358979323846 / 180;
static int failures = 0;
static bool verbose = false;

static void check(const char* what, double value, double low, double high)
{
	const bool ok = value >= low && value <= high;
	failures += !ok;
	std::printf("%s %-46s %10.3f  [%g, %g]\n", ok ? "ok  " : "FAIL", what, value, low, high);
}

static void fly(FlightModel& m, double seconds, const Command& c, double dt = 1.0 / 60, double* peakAlpha = nullptr, double* worstSink = nullptr)
{
	double next = 0;
	for (double t = 0; t < seconds; t += dt)
	{
		m.advance(dt, c);
		if (peakAlpha) { *peakAlpha = std::fmax(*peakAlpha, m.alpha() / Deg); }
		if (worstSink) { *worstSink = std::fmin(*worstSink, m.velocity.z); }
		if (verbose && t >= next)
		{
			std::printf("  t%5.0f alt%7.0f v%6.1f a%6.2f b%6.2f bank%7.2f climb%6.2f hdg%7.2f n%5.2f\n", t, m.position.z, m.airspeed(),
				m.alpha() / Deg, m.sideslip() / Deg, m.bank() / Deg, m.climb() / Deg, m.heading() / Deg, m.loadFactor());
			next += 5;
		}
	}
}

static FlightModel start() { return FlightModel({ 0, 0, 5200 }, 0, 152); }

int main(int argc, char** argv)
{
	verbose = argc > 1 && !std::strcmp(argv[1], "-v");
	std::puts("cruise");
	{
		FlightModel m = start();
		check("wing area m2", m.wingArea(), 80000, 90000);
		fly(m, 180, {});
		check("altitude held", m.position.z, 5150, 5250);
		check("speed m/s", m.airspeed(), 135, 170);
		check("angle of attack deg", m.alpha() / Deg, 2, 9);
		check("lift over weight", m.loadFactor(), 0.98, 1.02);
		check("heading deg", m.heading() / Deg, -0.1, 0.1);
	}
	std::puts("turn");
	{
		FlightModel m = start();
		const Command c{ 25 * Deg, 0, 0.5 };
		fly(m, 60, c);
		const double before = m.heading();
		fly(m, 10, c);
		const double rate = std::remainder(m.heading() - before, 360 * Deg) / 10;
		check("bank deg", m.bank() / Deg, 24, 26);
		check("turn rate over g tan(bank)/v", rate / (FlightModel::Gravity * std::tan(m.bank()) / m.airspeed()), 0.95, 1.05);
		check("sideslip deg", m.sideslip() / Deg, -1.5, 1.5);
		check("altitude held", m.position.z, 5080, 5320);
	}
	std::puts("climb, then glide without power");
	{
		FlightModel m = start();
		fly(m, 60, { 0, 4 * Deg, 1 });
		check("climb angle deg", m.climb() / Deg, 3.5, 4.5);
		for (bool& e : m.engineRunning) { e = false; }
		fly(m, 60, { 0, -3 * Deg, 0 });
		const double z = m.position.z, x = m.position.x, energy = m.airspeed() * m.airspeed() / 2 / FlightModel::Gravity;
		fly(m, 60, { 0, -3 * Deg, 0 });
		const double lost = z - m.position.z + energy - m.airspeed() * m.airspeed() / 2 / FlightModel::Gravity;
		check("glide ratio", (m.position.x - x) / lost, 15, 32);
	}
	std::puts("stall");
	{
		const Command pull{ 0, 20 * Deg, 0 };
		FlightModel safe = start();
		double peak = 0;
		fly(safe, 120, pull, 1.0 / 60, &peak);
		check("flight computer stays below the 15 deg stall", peak, 8, 14);
		FlightModel m = start();
		m.alphaLimit = 40 * Deg;
		double sink = 0;
		peak = 0;
		fly(m, 90, pull, 1.0 / 60, &peak, &sink);
		check("limit off: alpha passes the stall deg", peak, 16, 60);
		check("limit off: worst sink though told to climb", sink, -150, -20);
		m.alphaLimit = 11 * Deg;
		fly(m, 90, { 0, 0, 1 });
		check("recovered: speed m/s", m.airspeed(), 110, 260);
		check("recovered: climb deg", m.climb() / Deg, -1.5, 1.5);
	}
	std::puts("two right-hand engines out");
	{
		FlightModel m = start();
		m.engineRunning[6] = m.engineRunning[7] = false;
		fly(m, 3, {});
		check("nose swings to the dead side deg", m.heading() / Deg, 0.001, 5);
		fly(m, 117, { 0, 0, 0.6 });
		check("flight computer holds wings level deg", m.bank() / Deg, -1.5, 1.5);
		check("sideslip deg", m.sideslip() / Deg, -2, 2);
		check("altitude held", m.position.z, 5100, 5300);
	}
	std::puts("right wing tip torn off, four engines out");
	{
		FlightModel m = start(), whole = start();
		for (const int dead : { 0, 1, 6, 7 }) { m.engineRunning[dead] = whole.engineRunning[dead] = false; }
		fly(m, 20, {});
		fly(whole, 20, {});
		const Vec before = m.pose().origin;
		const double weight = m.mass, area = m.wingArea();
		m.tearOff(1, 405);
		const Vec after = m.pose().origin;
		check("the ship does not jump, m", length(after - before), 0, 0.1);
		check("weight left, %", m.mass / weight * 100, 90, 99.5);
		check("wing left, %", m.wingArea() / area * 100, 85, 97);
		double dip = 0;
		for (int i = 0; i < 100; ++i)
		{
			fly(m, 0.1, {});
			fly(whole, 0.1, {});
			dip = std::fmax(dip, m.bank() / Deg);
		}
		check("drops the torn side at first, deg", dip, 0.03, 5);
		fly(m, 110, { 0, 0, 1 });
		fly(whole, 110, { 0, 0, 1 });
		check("the flight computer catches it, bank deg", m.bank() / Deg, -3, 3);
		check("full power holds it up, climb deg", m.climb() / Deg, -1, 1);
		check("needs more angle of attack than a whole ship, deg", (m.alpha() - whole.alpha()) / Deg, 0.1, 6);
		FlightModel mirror = start(), other = start();
		mirror.tearOff(-1, 405);
		other.tearOff(1, 405);
		fly(mirror, 60, {});
		fly(other, 60, {});
		check("left mirrors right, m", std::fabs(mirror.pose().origin.y + other.pose().origin.y), 0, 0.01);
	}
	std::puts("most of the right wing gone, and the flight computer with it");
	{
		FlightModel m = start();
		fly(m, 20, {});
		m.tearOff(1, 115);
		m.computer = false;
		fly(m, 10, {});
		check("rolls towards the missing wing, deg", m.bank() / Deg, 5, 90);
		fly(m, 20, {});
		check("goes right over, deg", m.bank() / Deg, 60, 180);
		check("and falls, m", 5200 - m.position.z, 300, 5200);
		check("numbers stay numbers", std::isfinite(m.position.x + m.velocity.z + m.rates.x), 1, 1);
	}
	std::puts("gusts and wrong instruments");
	{
		FlightModel m = start(), misled = start();
		m.computer = false;
		m.windSpin = { 1 * Deg, 0, 0 };
		fly(m, 5, {});
		check("a rolling gust takes the wing along, deg", -m.bank() / Deg, 0.5, 5.5);
		misled.errors.bank = 2 * Deg;
		fly(misled, 60, {});
		check("a horizon 2 deg off flies 2 deg off", misled.bank() / Deg, -2.5, -1.5);
	}
	std::puts("numerics");
	{
		const Command c{ 20 * Deg, 2 * Deg, 0.7 };
		FlightModel a = start(), b = start(), l = start();
		fly(a, 60, c, 1.0 / 30);
		fly(b, 60, c, 1.0 / 120);
		check("30 and 120 fps agree, m", std::hypot(a.position.x - b.position.x, a.position.y - b.position.y), 0, 5);
		fly(l, 60, { -c.bank, c.climb, c.throttle }, 1.0 / 30);
		FlightModel j = start();
		double low = 1e9, high = 0, last = j.pose().origin.x;
		for (int i = 0; i < 82 * 5; ++i)
		{
			j.advance(1.0 / 82, {});
			const double moved = j.pose().origin.x - last;
			last += moved;
			low = std::fmin(low, moved);
			high = std::fmax(high, moved);
		}
		check("82 fps: longest over shortest frame step", high / low, 1, 1.03);
		check("left mirrors right, m", std::fabs(a.position.y + l.position.y) + std::fabs(a.position.x - l.position.x), 0, 0.01);
	}
	std::printf("%s\n", failures ? "FAILED" : "ALL PASSED");
	return failures != 0;
}
