#pragma once

#include "Tactics.h"

/**
 * The missiles both sides fire, made for play. Numbers marked WT are read from War Thunder's us_aim9g_sidewinder.blkx,
 * under their names there. The file does not say how the game turns them into forces, that part is this game's own.
 * Standard C++, SI units.
 */
namespace flight
{
/** What differs between two kinds of missile. */
struct RocketType
{
	double mass, massEnd;     // WT mass, massEnd
	double burnTime, force;   // WT timeFire, force
	double load;              // g, WT loadFactorMax, reqAccelMax
	bool vectored;            // turns with its nozzle while the motor burns, however slow it is
	double navigation;        // WT propNavMult
	double prop, intg, diff;  // WT accelControlProp, Intg, Diff: from the error in m/s2 to a share of the full deflection
	double finAngle;          // rad, WT finsAoaHor. Taken as the angle of attack at full deflection
	double dragArea;          // m2
	double seekerAngle;       // rad off the nose, WT lockAngleMax, angleMax
	double seekerRate;        // rad/s, WT rateMax
};

/** Every number but the drag from the file. That is fitted to the tail chase ranges in the file's tables: within 18 % up to 6 km, short by a quarter at 12 km. */
inline constexpr RocketType Sidewinder9G{ 88.45, 55.8, 5, 11000, 18, false, 4, .0055, .0631, .0012, .17, .022, .69813170079773, .20943951023932 };
/**
 * What own drones fire at missiles, after the AIM-9X: 60 g, a vectored nozzle and a seeker that looks to the side. The autopilot gains
 * are the ones above over the higher load. Drag, fin angle and seeker rate are tuned for play. No flares in this game, so nothing against them.
 */
inline constexpr RocketType Sidewinder9X{ 85, 57, 5, 11000, 60, true, 4, .00165, .01893, .00036, .1, .018, 1.5707963267949, 1.0471975511966 };

struct Rocket
{
	static constexpr double GuidanceDelay = .4;                // WT selfHomingAutopilot.timeOut
	static constexpr double GuidanceTime = 20;                 // WT workTime. Destroys itself then
	static constexpr double FullControlSpeed = 1800 / 3.6;     // WT baseIndSpeed, km/h. Taken as where the fins reach the full load
	static constexpr double FinLag = .05;                      // s, until the fins stand where the autopilot wants them
	static constexpr double LockMemory = 3;                    // WT breakLockMaxTime
	static constexpr double Prolongation = 1;                  // WT prolongationTimeMax: keeps after a target it lost for so long
	static constexpr double MachMax = 2.5;                     // WT machMax. Taken as where the motor stops making it faster
	static constexpr double Fuse = 5, FuseDelay = 1.8;         // WT proximityFuse.radius, timeOut. It sees missiles too, WT detectShells
	static constexpr double SeekerRange = 8000;                // WT rangeBand2

	const RocketType* type = &Sidewinder9G;
	double age = 0;
	double unseen = 0; // s since the seeker last followed the target
	Vec pull;          // m/s2 across its path that the fins make right now
	Vec held;          // the autopilot's integral, WT accelControlIntgLim 1

	/**
	 * Moves it on. `target` is null if nobody knows where that is. `told` by a radar over the data link, the seeker need not
	 * see it yet: it flies there on that and looks for itself once it is close.
	 */
	void fly(Vec& at, Vec& velocity, const Vec* target, const Vec& targetVelocity, double seconds, bool told = false);
	bool spent() const { return age > GuidanceTime || unseen > LockMemory; }
	bool burning() const { return age < type->burnTime; }
	bool armed() const { return age > FuseDelay; }
};

/** How far a rocket has come after every tenth of a second when it flies straight. */
class Reach
{
public:
	Reach(double altitude, double speed, const RocketType& type = Sidewinder9G);
	/** Seconds until it can be at a target that keeps its course, or -1 if it can not within `limit`. */
	double meets(const Vec& from, const Vec& target, const Vec& targetVelocity, double limit = Rocket::GuidanceTime) const;

private:
	static constexpr double Step = .1;
	static constexpr int Steps = int(Rocket::GuidanceTime / Step + .5);
	double way[Steps + 1];
};

/** Whether the seeker of something pointing along `nose` can look at the target. */
bool inSeeker(const Vec& at, const Vec& nose, const Vec& target, const RocketType& type = Sidewinder9G);
}
