#pragma once
#include "Tactics.h"
#include <array>
#include <algorithm>
#include <random>

// A non-combat course. The game and the trainer advance exactly the same fixed steps.
namespace formation
{
using flight::Vec;
using flight::dot;
using flight::length;
constexpr int Hz = 30, End = 58 * Hz, Exit = 41 * Hz;
constexpr double Dt = 1. / Hz, Radius = 6;
constexpr int Count = 4;
using Slots = std::array<Vec, Count>;
constexpr int BaseFeatures = 13;
using Policy = std::array<float, BaseFeatures + 2>;
enum class Mode { Shared, Solo, NoBroadcast, Reference, Outage };
struct Craft
{
	Vec pos, velocity, slot, desired;
	flight::Attitude attitude;
	bool active = true;
	double signal = 0, eta = 0;
	// Only a message received before disconnection can populate this cache.
	double cachedSide = 0, cachedEta = 0;
	bool localOnly = false, detected = false;
};
struct Obstacle { Vec pos; double radius; };
struct Summary
{
	double shape = 0, track = 0, turn = 0, effort = 0, clear = 1e6, gap = 1e6, recovery = 17;
	bool reformed = false;
	double rejoin = 0;
	bool rejoined = false;
	bool success() const { return clear > 0 && gap > 2 * Radius && reformed; }
	bool passed(Mode mode) const { return success() && (mode != Mode::Outage || rejoined); }
	double loss() const
	{
		return shape / 45 + track / 160 + turn / 120 + recovery / 12 + effort / 25
			+ std::max(0., 20-clear) / 8 + std::max(0., 50-gap) / 10 + (success() ? 0 : 3);
	}
};

class Course
{
public:
	int tick = 0, departing = 1;
	int offlineAt = 0, onlineAt = 0;
	double speed = 0, angle = 0, heading = 0, error = 0;
	Vec centre, forward{1,0,0}, right{0,1,0};
	std::array<Craft, Count> craft{};
	std::array<Obstacle, 2> towers{};
	Summary stats;
	flight::PilotPolicy pilot;

	explicit Course(unsigned seed, bool stress = false)
	{
		std::mt19937 rng(seed);
		std::uniform_real_distribution<double> u(-1,1);
		speed = 170 + u(rng) * (stress ? 19 : 10);
		angle = (rng()%2 ? 1 : -1) * (.55 + u(rng)*.12 + (stress ? .14 : 0));
		departing = rng()%2 ? 1 : 2;
		const double sign = rng()%2 ? 1 : -1;
		Vec route;
		for (int k = 0; k < 35*Hz; ++k)
		{
			const double yaw = courseAngle(k);
			route = route + Vec{std::cos(yaw),std::sin(yaw),0} * (speed*Dt);
			if (k+1 == 11*Hz || k+1 == 33*Hz)
			{
				const int j = k+1 == 11*Hz ? 0 : 1;
				const double side = (j ? -sign : sign) * (110 + 9*u(rng));
				towers[j] = {route + Vec{-std::sin(yaw),std::cos(yaw),0} * side, 54 + u(rng)*5 + (stress ? 5 : 0)};
			}
		}
		for (int i = 0; i < Count; ++i)
		{
			Craft& c = craft[i];
			c.slot = offset(i);
			c.pos = c.slot + Vec{u(rng)*28,u(rng)*21,u(rng)*9} * (stress ? 1.6 : 1.);
			c.velocity = {speed + 6*u(rng),5*u(rng),0};
			c.desired = c.velocity;
		}
		// Draw the link schedule last so the course geometry stays identical across modes.
		const int tower = (rng()%2 ? 11 : 33) * Hz;
		offlineAt = tower - 3 * (12 + int(rng()%79));
		onlineAt = tower + 3 * (12 + int(rng()%14));
	}
	double time() const { return tick*Dt; }
	bool done() const { return tick >= End; }
	bool offline() const { return tick >= offlineAt && tick < onlineAt; }
	void step(const Policy& weights, Mode mode = Mode::Shared, const Slots* targets = nullptr)
	{
		if (done()) { return; }
		// Snapshot before decisions. No drone can see a peer's next state early.
		if (tick % 3 == 0)
		{
			decide(weights, mode == Mode::Outage ? (offline() ? Mode::Solo : Mode::Shared) : mode);
		}
		const auto oldForward = forward;
		centre = centre + oldForward * (speed*Dt);
		++tick;
		heading = courseAngle(tick);
		forward = {std::cos(heading),std::sin(heading),0};
		right = {-forward.y, forward.x, 0};
		double change = 0;
		for (int i = 0; i < Count; ++i)
		{
			auto& c = craft[i];
			if (!c.active) { continue; }
			const auto before = c.attitude;
			flight::flyDrone(c.velocity,c.attitude,c.desired,Dt,true,1,pilot);
			change += std::abs(c.attitude.roll-before.roll)+std::abs(c.attitude.pitch-before.pitch);
			c.pos = c.pos + c.velocity*Dt;
			c.slot = centre + (targets ? forward*(*targets)[i].x + right*(*targets)[i].y : offset(i));
		}
		if (tick == Exit) { craft[departing].active = false; }
		measure(change);
		if (mode == Mode::Outage && tick > onlineAt && tick < Exit && !stats.rejoined)
		{
			// Require a full second of stable relative geometry after receiving peers again.
			stable = error < 10 ? stable+1 : 0;
			stats.rejoin = (tick-onlineAt)*Dt;
			stats.rejoined = stable >= Hz;
		}
	}
private:
	int held = 0, stable = 0;
	double courseAngle(int k) const
	{
		const double s = std::clamp((k*Dt-17)/9.,0.,1.);
		return angle*s*s*(3-2*s);
	}
	Vec offset(int i) const
	{
		if (i == 0) { return {}; }
		const double side = (i == 3 ? departing : i) == 1 ? -1 : 1;
		const int row = i == 3 && tick < Exit ? 2 : 1;
		return (forward * -92 + right * (78*side)) * row;
	}
	static double alarm(double eta) { return std::clamp(std::min((7-eta)/4.,(1+eta)/1.5),0.,1.); }
	void decide(const Policy& w, Mode mode)
	{
		const bool solo = mode == Mode::Solo || mode == Mode::Reference;
		// Each aircraft reports obstacles in its own nominal lane only.
		for (auto& c : craft)
		{
			c.signal = 0;
			if (!c.active) { continue; }
			for (const auto& obstacle : towers)
			{
				const Vec d = obstacle.pos-c.slot;
				const double eta = dot(d,forward)/speed;
				if (eta < -1 || eta > 7 || std::abs(dot(d,right)) > obstacle.radius + 23) { continue; }
				const double side = dot(obstacle.pos-centre,right) > 0 ? 1 : -1;
				c.eta = eta;
				c.signal = side * alarm(eta);
			}
		}
		for (auto& c : craft)
		{
			if (!c.active) { continue; }
			Vec peerError, peerSpeed, separation;
			double report = 0, reportEta = 0;
			int n = 0;
			for (const auto& other : craft)
			{
				if (solo || &other == &c || !other.active) { continue; }
				const Vec delta = c.pos-other.pos;
				const double range = length(delta);
				if (range > 425) { continue; }
				peerError = peerError + (other.pos-c.pos)-(other.slot-c.slot);
				peerSpeed = peerSpeed + (other.velocity-c.velocity);
				separation = separation + delta * (std::max(0.,90-range)/std::max(1.,range));
				if (mode == Mode::Shared && std::abs(other.signal) > std::abs(report)) { report = other.signal; reportEta = other.eta; }
				++n;
			}
			const bool connected = mode == Mode::Shared && n > 0;
			if (connected)
			{
				c.cachedSide = report == 0 ? 0 : std::copysign(1.,report);
				c.cachedEta = reportEta;
			}
			else { c.cachedEta -= .1; }
			const double cached = connected ? 0 : c.cachedSide * alarm(c.cachedEta);
			// Keep the avoidance direction chosen at first local detection through the pass.
			if (c.signal && !c.detected) { c.localOnly = !connected && !cached; }
			c.detected = c.signal != 0;
			peerError = peerError * (1./std::max(1,n));
			peerSpeed = peerSpeed * (1./std::max(1,n));
			const Vec e = c.slot-c.pos, dv = forward*speed-c.velocity;
			const double angular = (courseAngle(tick+3)-heading)/.1;
			const Vec offsetNow = c.slot-centre;
			const Vec feed = forward*speed + Vec{-offsetNow.y,offsetNow.x,0} * angular;
			if (mode == Mode::Reference)
			{
				c.desired = feed + e * .28;
				continue;
			}
			// Shared bounded continuous policy. Local velocity errors and
			// permutation-invariant peer messages in the rotating route frame.
			const double along = w[0]*dot(e,forward)/90 + w[1]*dot(dv,forward)/40
				+ w[2]*dot(peerError,forward)/90 + w[3]*dot(peerSpeed,forward)/40;
			const double across = w[4]*dot(e,right)/90 + w[5]*dot(dv,right)/40
				+ w[6]*dot(peerError,right)/90 + w[7]*dot(peerSpeed,right)/40
				+ w[8]*c.signal + w[9]*report
				+ w[13]*(c.localOnly ? c.signal : 0.) + w[14]*cached;
			const double up = w[10]*e.z/40 + w[11]*dv.z/25;
			c.desired = feed + forward * (45*std::tanh(along)) + right * (70*std::tanh(across))
				+ Vec{0,0,32*std::tanh(up)} + separation * std::clamp(double(w[12]),-1.,1.);
		}
	}

	void measure(double change)
	{
		const int alive = tick < Exit ? 4 : 3;
		double largest = 0, track = 0, shape = 0;
		for (int i = 0; i < Count; ++i)
		{
			const auto& c = craft[i];
			if (!c.active) { continue; }
			const double distance = length(c.pos-c.slot);
			track += distance;
			largest = std::max(largest,distance);
			for (const auto& obstacle : towers)
			{
				const Vec d = c.pos-obstacle.pos;
				stats.clear = std::min(stats.clear,std::hypot(d.x,d.y)-obstacle.radius-Radius);
			}
			for (int j = 0; j < i; ++j)
			{
				const auto& peer = craft[j];
				if (!peer.active) { continue; }
				stats.gap = std::min(stats.gap,length(c.pos-peer.pos));
				shape += length((c.pos-peer.pos)-(c.slot-peer.slot));
			}
		}
		error = shape * 2 / (alive*(alive-1));
		stats.shape += error / End;
		stats.track += track / (alive*End);
		stats.effort += change * Hz / (alive*End);
		if (tick > 17*Hz && tick <= 26*Hz) { stats.turn += error/(9*Hz); }
		if (tick > Exit && !stats.reformed)
		{
			held = largest < 25 ? held+1 : 0;
			if (held == 2*Hz)
			{
				stats.reformed = true;
				stats.recovery = (tick-Exit)*Dt;
			}
		}
	}
};
}
