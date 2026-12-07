#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace x500sim {

enum class EventType {
	Arm,
	Disarm,
	Takeoff,
	Land,
	MissionStart,
	SetMode,
	RcOverride,
	SetWind,
};

struct ScenarioEvent {
	uint64_t step{0};
	EventType type{EventType::Arm};

	// Optional parameters depending on EventType
	double altitude_m{10.0};
	uint8_t custom_main_mode{0};
	uint8_t custom_sub_mode{0};
	bool force{false};
	std::array<uint16_t, 8> rc_channels{1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000};
	std::array<double, 3> wind_ned_mps{0.0, 0.0, 0.0};
};

struct Scenario {
	std::string name{"default"};
	double duration_s{30.0};
	bool rc_enabled{false};
	std::array<uint16_t, 8> initial_rc{1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000};
	std::vector<ScenarioEvent> events;
};

Scenario loadScenarioJson(const std::string &path, uint32_t step_hz);

} // namespace x500sim
