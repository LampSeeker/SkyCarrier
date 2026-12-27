#pragma once

#include <cmath>
#include <vector>

/**
 * Rigid-body flight model of the carrier: a strip-theory wing, eight engines and the flight computer a
 * tailless aircraft needs. Standard C++ only, so Tests/FlightModelTest.cpp runs it without Unreal.
 *
 * SI units, radians. Axes X forward, Y right, Z up, with the same quaternion algebra as Unreal's FQuat.
 * In these axes a positive rate about X lifts the right wing and one about Y drops the nose.
 */
namespace flight
{
struct Vec
{
	double x = 0, y = 0, z = 0;
};

inline Vec operator+(const Vec& a, const Vec& b) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
inline Vec operator-(const Vec& a, const Vec& b) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
inline Vec operator*(const Vec& a, double s) { return { a.x * s, a.y * s, a.z * s }; }
inline double dot(const Vec& a, const Vec& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec cross(const Vec& a, const Vec& b) { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }
inline double length(const Vec& a) { return std::sqrt(dot(a, a)); }

struct Quat
{
	double x = 0, y = 0, z = 0, w = 1;
	Vec rotate(const Vec& v) const;
	Vec unrotate(const Vec& v) const;
};

Quat turned(const Quat& q, const Vec& rates, double seconds);

/** What the pilot asks the flight computer for. */
struct Command
{
	double bank = 0;  // right wing down is positive
	double climb = 0; // flight path angle
	double throttle = 0.4;
};

/** What the flight computer's instruments add to the truth. */
struct Errors
{
	double airspeed = 0, bank = 0, climb = 0, alpha = 0, sideslip = 0, load = 0;
	Vec rates;
};

class FlightModel
{
public:
	static constexpr int Engines = 8; // left to right
	static constexpr double Gravity = 9.80665;

	FlightModel(const Vec& position, double heading, double speed);

	/** Advances in fixed steps, so results do not depend on the frame rate. */
	void advance(double seconds, const Command& command);

	/** Everything beyond `y` metres from the middle breaks off on one side, -1 left or 1 right: its lift, drag, flaps, weight and engines are gone. */
	void tearOff(int side, double y);

	/**
	 * Where to draw the ship: mesh origin and attitude, carried forward over the time not yet simulated.
	 * Without that, frames that contain one step and frames that contain two make the motion judder.
	 */
	struct Pose
	{
		Vec origin;
		Quat attitude;
	};
	Pose pose() const;
	double airspeed() const;
	double alpha() const;    // angle of attack at the centre of gravity
	double sideslip() const; // positive when moving towards the right wing
	double bank() const;
	double climb() const;
	double heading() const;
	double loadFactor() const { return load; }
	double enginePower(int engine) const { return power[engine]; } // 0 to 1
	double wingArea() const { return area; }
	double elevatorAngle() const { return elevator; }

	static double airDensity(double altitude);

	Vec position; // centre of gravity, world
	Vec velocity;
	Quat attitude;
	Vec rates; // body
	Vec wind;
	Vec windSpin; // body, a gust that differs along the wing, as the turn rate it feels like
	Errors errors;
	bool knowsLoss = true; // the flight computer learns the weight and wing left after tearOff
	bool engineRunning[Engines] = { true, true, true, true, true, true, true, true };
	bool computer = true; // the flight computer. Without it the flaps stay where they are
	double alphaLimit; // the flight computer refuses to exceed this, raise it to allow a stall
	double mass = 3.5e7;

private:
	struct Panel
	{
		Vec at; // quarter chord, from the centre of gravity
		Vec chordAxis, normal;
		double chord, area, span; // span is the signed fraction of the half span
		double projected;
	};
	struct Lump
	{
		Vec at; // ship axes, not from the centre of gravity
		double mass, chord;
	};

	void step(const Command& command);
	void control(const Command& command);
	void setInertia();

	std::vector<Panel> panels;
	std::vector<Lump> lumps;
	bool engineThere[Engines] = { true, true, true, true, true, true, true, true };
	Vec gravityCentre, inertia;
	double area = 0;
	double loading = 0; // kg per m2 the flight computer reckons with
	double power[Engines];
	double elevator = 0, aileron = 0, rudder = 0; // trailing edge up, roll right, yaw right
	double alphaTrim = 0, elevatorTrim = 0, aileronTrim = 0, rudderTrim = 0;
	double load = 1;
	double pending = 0;
};
}
