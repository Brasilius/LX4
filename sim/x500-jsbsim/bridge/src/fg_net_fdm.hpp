#pragma once

#include <array>
#include <cstdint>
#include <fstream>
#include <netinet/in.h>
#include <string>

namespace x500sim {

// FlightGear FGNetFDM protocol version 24 binary layout (408 bytes, big-endian on wire).
// Mirrors FlightGear src/Network/net_fdm.hxx.
struct FGNetFDM {
	static constexpr uint32_t kVersion = 24;
	static constexpr int kMaxEngines = 4;
	static constexpr int kMaxWheels = 3;
	static constexpr int kMaxTanks = 4;

	uint32_t version{kVersion};
	uint32_t padding{0};

	// Position
	double longitude{0.0}; // geodetic (radians)
	double latitude{0.0};  // geodetic (radians)
	double altitude{0.0};  // above sea level (meters)
	float agl{0.0f};       // above ground level (meters)

	// Orientation (radians)
	float phi{0.0f};   // roll
	float theta{0.0f}; // pitch
	float psi{0.0f};   // true heading / yaw
	float alpha{0.0f}; // angle of attack (radians)
	float beta{0.0f};  // side slip angle (radians)

	// Velocities
	float phidot{0.0f};     // roll rate (rad/s)
	float thetadot{0.0f};   // pitch rate (rad/s)
	float psidot{0.0f};     // yaw rate (rad/s)
	float vcas{0.0f};       // calibrated airspeed (knots)
	float climb_rate{0.0f}; // ft/s
	float v_north{0.0f};    // ft/s
	float v_east{0.0f};     // ft/s
	float v_down{0.0f};     // ft/s
	float v_body_u{0.0f};   // ft/s
	float v_body_v{0.0f};   // ft/s
	float v_body_w{0.0f};   // ft/s

	// Accelerations (ft/s^2)
	float A_X_pilot{0.0f};
	float A_Y_pilot{0.0f};
	float A_Z_pilot{0.0f};

	// Stall / slip
	float stall_warning{0.0f};
	float slip_deg{0.0f};

	// Engine status (used to animate the 4 X500 rotors in FlightGear)
	uint32_t num_engines{4};
	uint32_t eng_state[kMaxEngines]{};
	float rpm[kMaxEngines]{};
	float fuel_flow[kMaxEngines]{};
	float fuel_px[kMaxEngines]{};
	float egt[kMaxEngines]{};
	float cht[kMaxEngines]{};
	float mp_osi[kMaxEngines]{};
	float tit[kMaxEngines]{};
	float oil_temp[kMaxEngines]{};
	float oil_px[kMaxEngines]{};

	// Consumables
	uint32_t num_tanks{0};
	float fuel_quantity[kMaxTanks]{};

	// Gear status
	uint32_t num_wheels{0};
	uint32_t wow[kMaxWheels]{};
	float gear_pos[kMaxWheels]{};
	float gear_steer[kMaxWheels]{};
	float gear_compression[kMaxWheels]{};

	// Environment
	uint32_t cur_time{0};
	int32_t warp{0};
	float visibility{10000.0f};

	// Control surfaces (unused for quadrotor, kept for v24 layout fidelity)
	float elevator{0.0f};
	float elevator_trim_tab{0.0f};
	float left_flap{0.0f};
	float right_flap{0.0f};
	float left_aileron{0.0f};
	float right_aileron{0.0f};
	float rudder{0.0f};
	float nose_wheel{0.0f};
	float speedbrake{0.0f};
	float spoilers{0.0f};
};

static_assert(sizeof(FGNetFDM) == 408, "FGNetFDM v24 struct must be exactly 408 bytes");

// Serializes an FGNetFDM struct into a 408-byte big-endian wire buffer.
std::array<uint8_t, sizeof(FGNetFDM)> encodeFGNetFDM(const FGNetFDM &host_packet) noexcept;

// Binary trace record header for deterministic offline FlightGear replay (.fgfdm)
struct FGTraceRecord {
	uint64_t sim_time_us{0};
	std::array<uint8_t, sizeof(FGNetFDM)> wire_packet{};
};

// Strictly decoupled one-way visual sink: non-blocking UDP + optional deterministic file recorder.
class FlightGearViewerSink {
public:
	FlightGearViewerSink() = default;
	~FlightGearViewerSink();

	FlightGearViewerSink(const FlightGearViewerSink &) = delete;
	FlightGearViewerSink &operator=(const FlightGearViewerSink &) = delete;

	bool openUdp(const std::string &host, uint16_t port);
	bool openTraceFile(const std::string &path);

	// Never blocks, never throws, never feeds back into the FDM.
	void publish(uint64_t sim_time_us, const FGNetFDM &packet) noexcept;

	void close() noexcept;

private:
	int sock_fd_{-1};
	sockaddr_in dest_addr_{};
	std::ofstream trace_out_;
};

} // namespace x500sim
