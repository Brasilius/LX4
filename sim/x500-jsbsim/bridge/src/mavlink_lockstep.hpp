#pragma once

#include "sensor_model.hpp"

#include <array>
#include <cstdint>
#include <netinet/in.h>
#include <string>

#include <mavlink.h>

namespace x500sim {

struct ActuatorReply {
	uint64_t time_usec{0};
	std::array<float, 16> controls{};
	uint8_t mode{0};
	uint64_t flags{0};
	bool armed{false};
};

class MavlinkLockstepServer {
public:
	MavlinkLockstepServer() = default;
	~MavlinkLockstepServer();

	MavlinkLockstepServer(const MavlinkLockstepServer &) = delete;
	MavlinkLockstepServer &operator=(const MavlinkLockstepServer &) = delete;

	bool listenAndAccept(uint16_t tcp_port);
	bool openCommandUdp(const std::string &px4_host, uint16_t px4_port);

	// Wait for PX4's initial HEARTBEAT over the TCP simulator link
	bool waitForHeartbeat(int timeout_ms);

	// Send sensor/state messages over TCP lockstep channel
	bool sendHilSensor(const ImuBaroMagSample &s, uint8_t id = 0);
	bool sendHilGps(const GnssSample &g, uint8_t id = 0);
	bool sendHilStateQuaternion(uint64_t time_usec, const TrueVehicleState &truth);
	bool sendRcChannelsInBand(uint32_t time_boot_ms, const std::array<uint16_t, 8> &channels);

	// Block until PX4 returns HIL_ACTUATOR_CONTROLS for the current lockstep tick
	bool waitForActuatorControls(ActuatorReply &out, int timeout_ms);

	// Send a high-level MAV_CMD_* over PX4's onboard UDP MAVLink port (14580)
	bool sendCommandLongUdp(uint16_t command,
				float p1 = 0.0f, float p2 = 0.0f, float p3 = 0.0f, float p4 = 0.0f,
				float p5 = 0.0f, float p6 = 0.0f, float p7 = 0.0f);

	void close() noexcept;

private:
	bool sendTcpMessage(const mavlink_message_t &msg);
	bool sendUdpMessage(const mavlink_message_t &msg);

	int listen_fd_{-1};
	int client_fd_{-1};
	int udp_fd_{-1};
	sockaddr_in udp_dest_{};
	mavlink_status_t rx_status_{};
	uint8_t rx_buf_[4096]{};
	size_t rx_offset_{0};
	size_t rx_len_{0};
};

} // namespace x500sim
