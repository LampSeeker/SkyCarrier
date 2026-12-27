#pragma once
#include "../Training/CarrierScenario.h"

namespace lab
{
// Keep the original constructor for the duel-only tests and trainers.
struct Duel : CarrierScenario
{
	Duel(unsigned seed, int strikes, bool cameras)
		: CarrierScenario(Scenario::Duel, seed, strikes, cameras) {}
};
}
