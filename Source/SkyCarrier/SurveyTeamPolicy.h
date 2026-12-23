#pragma once
#include "SurveyTeam.h"

namespace formation::team
{
inline constexpr Actor trainedActor = {
#include "../../Tests/policies/survey/actor.txt"
};
}
