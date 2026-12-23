#include "TargetTracker.h"

#ifdef THIRD_PARTY_INCLUDES_START
THIRD_PARTY_INCLUDES_START
#endif
#include "module3_inekf_kalmannet.cpp" // the repository's filter, compiled here because it is not an Unreal module
#ifdef THIRD_PARTY_INCLUDES_END
THIRD_PARTY_INCLUDES_END
#endif

namespace flight
{
using Eigen::Vector3d;

static Vector3d eigen(const Vec& v) { return { v.x, v.y, v.z }; }
static Vec vec(const Vector3d& v) { return { v.x(), v.y(), v.z() }; }

static constexpr double HalfView = 0.349;     // 20 degrees
static constexpr double GimbalCos = -0.5;     // the airframe hides everything beyond 120 degrees off the nose
static constexpr double Manoeuvre = 2500;     // velocity variance gained per second, a target pulling about 5 g
static constexpr double StartSpeed = 200;     // spread of the unknown velocity at first sight

TargetTracker::TargetTracker(unsigned seed)
	: filter(std::make_unique<guidance::TargetInEKF>(Focal, Focal, 0, 0, TargetWidth)), random(seed)
{
	filter->bearing_var = (PixelNoise / Focal) * (PixelNoise / Focal);
	filter->depth_rel_std = WidthNoise;
	filter->Q.diagonal().segment<3>(3).setConstant(Manoeuvre);
}

TargetTracker::~TargetTracker() = default;

void TargetTracker::reset()
{
	filter->reset();
	images.clear();
	seenAt = nextImage = now;
}

bool TargetTracker::tracking() const { return filter->initialized; }

Vec TargetTracker::position() const
{
	return vec(filter->X.block<3, 1>(0, 4) + filter->X.block<3, 1>(0, 3) * (now - stateTime));
}

Vec TargetTracker::velocity() const { return vec(filter->X.block<3, 1>(0, 3)); }

void TargetTracker::advance(double seconds, const Vec& self, const Vec& nose, const Vec& target)
{
	now += seconds;
	if (now >= nextImage)
	{
		nextImage = std::max(nextImage + Period, now);
		take(self, nose, target);
	}
	while (!images.empty() && now - images.front().time >= Latency)
	{
		process(images.front());
		images.pop_front();
	}
	if (unseen() > MemoryTime)
	{
		reset();
	}
}

void TargetTracker::take(const Vec& self, const Vec& nose, const Vec& target)
{
	const Vector3d line = eigen(target) - eigen(self);
	// The gimbal follows the track, and the carrier's radar cues it before there is one.
	const Vector3d forward = (tracking() ? Vector3d(eigen(position()) - eigen(self)) : line).normalized();
	const Vector3d side = Vector3d::UnitZ().cross(forward);
	const Vector3d right = side.norm() > 1e-3 ? Vector3d(side.normalized()) : Vector3d::UnitY();
	const Vector3d down = right.cross(forward); // Unreal's left-handed axes
	const double depth = line.dot(forward);
	const bool miss = std::uniform_real_distribution<>()(random) < MissRate;
	if (miss || depth < std::cos(HalfView) * line.norm() || line.normalized().dot(eigen(nose).normalized()) < GimbalCos)
	{
		return;
	}
	std::normal_distribution<> noise;
	const double width = Focal * TargetWidth / line.norm() * std::max(0.3, 1 + WidthNoise * noise(random));
	// shortcut: the apparent width ignores which way the target faces, model its aspect once range errors matter.
	images.push_back({ now, self, vec(right), vec(down), vec(forward),
		Focal * line.dot(right) / depth + PixelNoise * noise(random), Focal * line.dot(down) / depth + PixelNoise * noise(random), width });
}

void TargetTracker::process(const Image& image)
{
	Eigen::Matrix3d camera;
	camera << eigen(image.right), eigen(image.down), eigen(image.forward);
	const Eigen::Vector2d pixel(image.u, image.v);
	const auto [bearing, range] = filter->pixel_to_world_bearing_and_depth(pixel, image.width, camera);
	lastRaw = vec(eigen(image.self) + range * bearing);
	if (!filter->initialized)
	{
		const double spread = WidthNoise * range;
		filter->P.diagonal().segment<3>(3).setConstant(StartSpeed * StartSpeed);
		filter->P.diagonal().segment<3>(6).setConstant(spread * spread);
	}
	(void)filter->update(pixel, image.width, eigen(image.self), camera, image.time - stateTime, 0);
	stateTime = seenAt = image.time;
}
}
