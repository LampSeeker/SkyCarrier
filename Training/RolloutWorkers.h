#pragma once

#include <algorithm>
#include <charconv>
#include <cstdlib>
#include <stdexcept>
#include <string_view>
#include <thread>

inline int rolloutWorkers()
{
	const char* setting = std::getenv("SKY_ROLLOUT_WORKERS");
	if (!setting) { return std::max(1, int(std::thread::hardware_concurrency()) - 2); }
	const std::string_view value(setting);
	int workers = 0;
	const auto end = value.data() + value.size();
	const auto parsed = std::from_chars(value.data(), end, workers);
	if (parsed.ec != std::errc{} || parsed.ptr != end || workers < 1)
	{
		throw std::invalid_argument("SKY_ROLLOUT_WORKERS must be a positive integer");
	}
	return workers;
}
