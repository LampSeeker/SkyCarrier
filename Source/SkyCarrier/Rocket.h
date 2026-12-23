#pragma once

#include "Tactics.h"

/**
 * The missile both sides fire. Numbers marked WT are read from War Thunder's us_aim9g_sidewinder.blkx, under their names
 * there. The file does not say how the game turns them into forces, that part is this game's own. Standard C++, SI units.
 */
namespace flight
{
struct Rocket
{
	static constexpr double Mass = 88.45, MassEnd = 55.8;      // WT mass, massEnd
	static constexpr double BurnTime = 5, Force = 11000;       // WT timeFire, force
	static constexpr double GuidanceDelay = .4;                // WT selfHomingAutopilot.timeOut
	static constexpr double GuidanceTime = 20;                 // WT workTime. Destroys itself then
	static constexpr double Navigation = 4;                    // WT propNavMult
	static constexpr double MaxAccel = 18 * FlightModel::Gravity; // WT reqAccelMax, loadFactorMax
	static constexpr double FullControlSpeed = 1800 / 3.6;     // WT baseIndSpeed, km/h. Taken as where the fins reach MaxAccel
	static constexpr double FinAngle = .17;                    // WT finsAoaHor. Taken as the angle of attack at full deflection
	static constexpr double SeekerAngle = 40 * 3.14159265358979 / 180; // WT lockAngleMax, angleMax
	static constexpr double SeekerRate = 12 * 3.14159265358979 / 180;  // WT rateMax
	static constexpr double LockMemory = 3;                    // WT breakLockMaxTime
	static constexpr double Fuse = 5;                          // WT proximityFuse.radius
	static constexpr double SeekerRange = 8000;                // WT rangeBand2
	/** m2. Fitted to the tail chase ranges in the file's guidance tables: within 18 % up to 6 km, short by a quarter at 12 km. */
	static constexpr double DragArea = .022;

	double age = 0;
	double unseen = 0; // s since the seeker last followed the target

	/** Moves it on. `target` is null if it does not know where that is. */
	void fly(Vec& at, Vec& velocity, const Vec* target, const Vec& targetVelocity, double seconds);
	bool spent() const { return age > GuidanceTime || unseen > LockMemory; }
	bool burning() const { return age < BurnTime; }
};

/** How far a rocket has come after every tenth of a second when it flies straight. */
class Reach
{
public:
	Reach(double altitude, double speed);
	/** Seconds until it can be at a target that keeps its course, or -1 if it can not within `limit`. */
	double meets(const Vec& from, const Vec& target, const Vec& targetVelocity, double limit = Rocket::GuidanceTime) const;

private:
	static constexpr double Step = .1;
	static constexpr int Steps = int(Rocket::GuidanceTime / Step + .5);
	double way[Steps + 1];
};

/** Whether the seeker of something pointing along `nose` can look at the target. */
bool inSeeker(const Vec& at, const Vec& nose, const Vec& target);
}
