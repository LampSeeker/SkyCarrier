#pragma once

#include "FlightModel.h"

#include <deque>
#include <memory>
#include <random>

namespace guidance { class TargetInEKF; }

/**
 * A drone's view of one target: a gimballed camera with noise, delay, dropouts and blind spots, and the
 * repository's TargetInEKF (src/cpp/module3) that turns those images into position and velocity.
 * Standard C++ and Eigen only, so Tests/TrackerTest.cpp runs it without Unreal. Metres and seconds.
 */
namespace flight
{
class TargetTracker
{
public:
	static constexpr double Period = 0.05;    // 20 images a second
	static constexpr double Latency = 0.08;   // from exposure to result
	static constexpr double Focal = 1760;     // pixels, 40 degrees across 1280
	static constexpr double PixelNoise = 2.5; // image noise and own attitude error together
	static constexpr double WidthNoise = 0.1; // fraction of the apparent width, so of range too
	static constexpr double MissRate = 0.1;
	static constexpr double TargetWidth = 31; // m, a drone at its flight scale
	static constexpr double MemoryTime = 2;   // coasts this long without an image

	explicit TargetTracker(unsigned seed);
	~TargetTracker();

	/** Drops the target. The next image starts a new track. */
	void reset();
	/** Call every frame. The true target position only goes into the simulated camera. */
	void advance(double seconds, const Vec& self, const Vec& nose, const Vec& target);

	bool tracking() const;
	double unseen() const { return now - seenAt; } // seconds since the last image that arrived
	Vec position() const; // estimated for this moment
	Vec velocity() const;
	Vec raw() const { return lastRaw; } // latest image alone, no filter

private:
	struct Image
	{
		double time;
		Vec self, right, down, forward;
		double u, v, width;
	};
	void take(const Vec& self, const Vec& nose, const Vec& target);
	void process(const Image& image);

	std::unique_ptr<guidance::TargetInEKF> filter;
	std::deque<Image> images; // exposed, not yet processed
	std::mt19937 random;
	Vec lastRaw;
	double now = 0, nextImage = 0, seenAt = 0, stateTime = 0;
};
}
