#pragma once
#include "FormationLab.h"

namespace formation
{
inline const Policy& trained(Mode mode)
{
	static constexpr double shared[] = {
#include "../../Tests/policies/formation/shared.txt"
	};
	static constexpr double independent[] = {
#include "../../Tests/policies/formation/independent.txt"
	};
	static constexpr double resilient[] = {
#include "../../Tests/policies/formation/resilient.txt"
	};
	const auto unpack = [](const auto& data)
	{
		Policy w{};
		for (size_t i = 0; i < std::size(data); ++i) { w[i] = float(data[i]); }
		return w;
	};
	static_assert(std::size(shared) == BaseFeatures && std::size(independent) == BaseFeatures);
	static_assert(std::size(resilient) == std::tuple_size_v<Policy>);
	static const Policy together = unpack(shared), alone = unpack(independent), robust = unpack(resilient);
	if (mode == Mode::Outage) { return robust; }
	return mode == Mode::Solo ? alone : together;
}
}
