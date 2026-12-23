#include "../Source/SkyCarrier/FormationPolicy.h"
#include "../Source/SkyCarrier/FormationChoice.h"
#include "../Source/SkyCarrier/SurveyTeamPolicy.h"
#include <cassert>
#include <cstdio>

using namespace formation;

static void checkSurveyTeam()
{
	using namespace formation::team;
	for (const bool hard : {false,true})
	{
		for (unsigned seed=160000;seed<160012;++seed)
		{
			Course c(seed,hard);
			Mission m;
			m.reset(c,seed,hard);
			flight::MotionAudit audit;
			c.pilot.audit=&audit;
			while (c.tick<12*Hz) { m.advance(c,trainedActor); }
			const int used=m.sent;
			assert(used>0 && m.observed>=28);
			m.advance(c,trainedActor);
			assert(m.failed>=0 && !m.agents[m.failed].camera && m.replacement>=0 && m.replacement!=m.failed);
			assert(m.agents[m.replacement].role==m.lostLane && m.sent>used);
			while (c.tick<23*Hz) { m.advance(c,trainedActor); }
			const auto before=m.agents;
			const int messages=m.sent;
			while (c.tick<35*Hz) { m.advance(c,trainedActor); }
			assert(m.sent==messages);
			for (int i=0;i<Count;++i) { assert(before[i].role==m.agents[i].role); }
			while (!m.done(c)) { m.advance(c,trainedActor); }
			assert(m.success(c) && m.duplicates==0 && m.returned==4);
			assert(audit.samples==Finish*Count*2 && audit.minForward>0 && !audit.flipped && !audit.invalid);
			assert(audit.maxStepDegrees<1);
		}
	}
	Course c(160000);
	Mission m;
	m.reset(c,160000,false);
	while (!m.done(c)) { m.advance(c,trainedActor,Protocol::Frozen); }
	assert(m.replacement<0 && m.observed<Total && !m.success(c));
	Course silent(160000);
	m.reset(silent,160000,false);
	while (!m.done(silent)) { m.advance(silent,trainedActor,Protocol::Silent); }
	assert(m.sent==0);
}

static void checkChoices()
{
	using namespace formation::survey;
	constexpr Weights b = {
#include "policies/choice/B.txt"
	};
	constexpr Weights c = {
#include "policies/choice/C.txt"
	};
	assert(clearance({-50,0,0},{50,0,0}) == 0);
	for (const Weights* model : std::array<const Weights*,3>{nullptr,&b,&c})
	{
		Course course(90000);
		Exercise x;
		x.reset(course,90000,false);
		assert(!x.ready(course));
		x.accept(course,x.options(course).front());
		assert(x.requests==0);
		while (!x.done(course))
		{
			if (x.ready(course))
			{
				const auto candidates=x.options(course);
				assert(!candidates.empty());
				for (const auto& o:candidates)
				{
					auto sorted=o.order;
					std::sort(sorted.begin(),sorted.end());
					for (int i=0;i<Count;++i)
					{
						assert(sorted[i]==i);
						for (int j=0;j<i;++j)
							assert(clearance(x.target[i]-x.target[j],o.points[i]-o.points[j])>=36);
					}
				}
				x.accept(course,candidates[x.choose(candidates,model)]);
			}
			x.advance(course);
		}
		assert(x.requests==3 && x.pass(course));
		for (int count:x.counts) { assert(count==1); }
	}
}

static Summary run(unsigned seed, bool stress, const Policy& policy, Mode mode)
{
	Course course(seed, stress);
	assert(course.departing == 1 || course.departing == 2);
	while (!course.done())
	{
		if (course.tick == Exit - 1)
		{
			for (const auto& drone : course.craft) { assert(drone.active); }
		}
		course.step(policy, mode);
		if (course.tick == Exit)
		{
			assert(!course.craft[course.departing].active);
			assert(course.craft[0].active && course.craft[3].active && course.craft[3-course.departing].active);
			assert(length(course.craft[3].slot - course.craft[course.departing].slot) < 1e-6);
			assert(!course.stats.success());
		}
	}
	const auto end = course.craft[0].pos;
	course.step(policy, mode);
	assert(course.tick == End && length(course.craft[0].pos - end) == 0);
	assert(std::isfinite(course.stats.loss()));
	return course.stats;
}

int main()
{
	checkChoices();
	checkSurveyTeam();
	const auto& shared = trained(Mode::Shared);
	const auto& solo = trained(Mode::Solo);
	const auto& resilient = trained(Mode::Outage);
	// Moving a neighbour cannot change the leader's decision while disconnected.
	// The very first decision after reconnect must read that neighbour again.
	Course link(900000);
	assert(link.offlineAt%3 == 0 && link.onlineAt%3 == 0 && link.onlineAt < Exit);
	for (int boundary : {link.offlineAt, link.onlineAt})
	{
		while (link.tick < boundary) { link.step(resilient,Mode::Outage); }
		Course moved = link;
		moved.craft[1].pos.x += 30;
		assert(link.offline() == (boundary == link.offlineAt));
		link.step(resilient,Mode::Outage);
		moved.step(resilient,Mode::Outage);
		const double diff = length(link.craft[0].desired - moved.craft[0].desired);
		assert(boundary == link.offlineAt ? diff == 0 : diff > .01);
	}
	assert(shared != solo);
	for (bool stress : {false, true})
	{
		double teamError = 0, soloError = 0;
		for (unsigned seed = 900000; seed < 900008; ++seed)
		{
			const auto together = run(seed, stress, shared, Mode::Shared);
			const auto alone = run(seed, stress, solo, Mode::Solo);
			const auto restored = run(seed, stress, resilient, Mode::Outage);
			assert(restored.passed(Mode::Outage) && restored.rejoin >= 1);
			assert(run(seed, stress, resilient, Mode::Solo).success());
			assert(run(seed, stress, resilient, Mode::NoBroadcast).success());
			assert(run(seed, stress, resilient, Mode::Shared).success());
			assert(together.success() && alone.success());
			assert(together.recovery >= 2 && together.recovery < 12);
			teamError += together.shape;
			soloError += alone.shape;
		}
		assert(teamError < soloError);
	}
	// Perturb only the broadcast coefficient. Both masking modes must suppress it.
	Policy changed = shared;
	changed[9] = 0;
	for (auto mode : {Mode::NoBroadcast, Mode::Solo})
	{
		assert(run(900000, false, shared, mode).loss() == run(900000, false, changed, mode).loss());
	}
	const auto first = run(900000, false, shared, Mode::Shared);
	assert(first.loss() == run(900000, false, shared, Mode::Shared).loss());
	assert(first.loss() != run(900000, false, changed, Mode::Shared).loss());
	std::puts("Formation tests passed");
}
