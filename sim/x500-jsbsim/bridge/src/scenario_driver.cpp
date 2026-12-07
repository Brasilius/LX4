#include "scenario_driver.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>

namespace x500sim {

Scenario loadScenarioJson(const std::string &path, uint32_t step_hz) {
	std::ifstream in(path);
	if (!in.is_open()) {
		throw std::runtime_error("Failed to open scenario file: " + path);
	}

	nlohmann::json j;
	in >> j;

	Scenario sc;
	sc.name = j.value("name", "unnamed");
	sc.duration_s = j.value("duration_s", 30.0);
	sc.rc_enabled = j.value("rc_enabled", false);

	if (j.contains("initial_rc") && j["initial_rc"].is_array()) {
		const auto &arr = j["initial_rc"];
		for (size_t i = 0; i < std::min<size_t>(8, arr.size()); ++i) {
			sc.initial_rc[i] = arr[i].get<uint16_t>();
		}
	}

	if (j.contains("events") && j["events"].is_array()) {
		for (const auto &ej : j["events"]) {
			ScenarioEvent ev;
			if (ej.contains("step")) {
				ev.step = ej["step"].get<uint64_t>();
			} else {
				const double at_s = ej.at("at_s").get<double>();
				ev.step = static_cast<uint64_t>(std::max(0LL, std::llround(at_s * static_cast<double>(step_hz))));
			}

			const std::string type = ej.at("type").get<std::string>();
			if (type == "arm") {
				ev.type = EventType::Arm;
				ev.force = ej.value("force", false);
			} else if (type == "disarm") {
				ev.type = EventType::Disarm;
				ev.force = ej.value("force", false);
			} else if (type == "takeoff") {
				ev.type = EventType::Takeoff;
				ev.altitude_m = ej.value("altitude_m", 10.0);
			} else if (type == "land") {
				ev.type = EventType::Land;
			} else if (type == "mission_start") {
				ev.type = EventType::MissionStart;
			} else if (type == "set_mode") {
				ev.type = EventType::SetMode;
				ev.custom_main_mode = ej.value("main_mode", 0);
				ev.custom_sub_mode = ej.value("sub_mode", 0);
			} else if (type == "rc") {
				ev.type = EventType::RcOverride;
				const auto &ch = ej.at("channels");
				for (size_t i = 0; i < std::min<size_t>(8, ch.size()); ++i) {
					ev.rc_channels[i] = ch[i].get<uint16_t>();
				}
			} else if (type == "wind") {
				ev.type = EventType::SetWind;
				ev.wind_ned_mps[0] = ej.value("north_mps", 0.0);
				ev.wind_ned_mps[1] = ej.value("east_mps", 0.0);
				ev.wind_ned_mps[2] = ej.value("down_mps", 0.0);
			} else {
				throw std::runtime_error("Unknown scenario event type: " + type);
			}

			sc.events.push_back(ev);
		}
	}

	std::stable_sort(sc.events.begin(), sc.events.end(),
			 [](const ScenarioEvent &a, const ScenarioEvent &b) { return a.step < b.step; });

	return sc;
}

} // namespace x500sim
