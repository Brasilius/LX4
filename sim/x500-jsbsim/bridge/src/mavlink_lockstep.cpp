#include "mavlink_lockstep.hpp"

#include <algorithm>
#include <arpa/inet.h>
#include <cmath>
#include <cstring>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace x500sim {

namespace {
constexpr uint8_t kSimSysId = 1;
constexpr uint8_t kSimCompId = 1;
constexpr uint8_t kGcsSysId = 255;
constexpr uint8_t kGcsCompId = 190;
constexpr uint8_t kModeFlagArmed = 128;
} // namespace

MavlinkLockstepServer::~MavlinkLockstepServer() {
	close();
}

bool MavlinkLockstepServer::listenAndAccept(uint16_t tcp_port) {
	listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
	if (listen_fd_ < 0) {
		return false;
	}

	int yes = 1;
	::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

	sockaddr_in addr{};
	addr.sin_family = AF_INET;
	addr.sin_addr.s_addr = htonl(INADDR_ANY);
	addr.sin_port = htons(tcp_port);

	if (::bind(listen_fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
		close();
		return false;
	}

	if (::listen(listen_fd_, 1) < 0) {
		close();
		return false;
	}

	sockaddr_in peer{};
	socklen_t peer_len = sizeof(peer);
	client_fd_ = ::accept(listen_fd_, reinterpret_cast<sockaddr *>(&peer), &peer_len);
	if (client_fd_ < 0) {
		close();
		return false;
	}

	::setsockopt(client_fd_, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
	return true;
}

bool MavlinkLockstepServer::openCommandUdp(const std::string &px4_host, uint16_t px4_port) {
	udp_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
	if (udp_fd_ < 0) {
		return false;
	}

	std::memset(&udp_dest_, 0, sizeof(udp_dest_));
	udp_dest_.sin_family = AF_INET;
	udp_dest_.sin_port = htons(px4_port);
	return ::inet_pton(AF_INET, px4_host.c_str(), &udp_dest_.sin_addr) == 1;
}

bool MavlinkLockstepServer::sendTcpMessage(const mavlink_message_t &msg) {
	if (client_fd_ < 0) {
		return false;
	}
	uint8_t buf[MAVLINK_MAX_PACKET_LEN];
	const uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
	size_t sent = 0;
	while (sent < len) {
		const ssize_t n = ::send(client_fd_, buf + sent, len - sent, MSG_NOSIGNAL);
		if (n <= 0) {
			return false;
		}
		sent += static_cast<size_t>(n);
	}
	return true;
}

bool MavlinkLockstepServer::sendUdpMessage(const mavlink_message_t &msg) {
	if (udp_fd_ < 0) {
		return false;
	}
	uint8_t buf[MAVLINK_MAX_PACKET_LEN];
	const uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
	const ssize_t n = ::sendto(udp_fd_, buf, len, 0,
				   reinterpret_cast<const sockaddr *>(&udp_dest_), sizeof(udp_dest_));
	return n == len;
}

bool MavlinkLockstepServer::waitForHeartbeat(int timeout_ms) {
	pollfd pfd{};
	pfd.fd = client_fd_;
	pfd.events = POLLIN;

	while (true) {
		while (rx_offset_ < rx_len_) {
			mavlink_message_t msg{};
			if (mavlink_parse_char(MAVLINK_COMM_0, rx_buf_[rx_offset_++], &msg, &rx_status_)) {
				if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
					return true;
				}
			}
		}

		const int ret = ::poll(&pfd, 1, timeout_ms);
		if (ret <= 0) {
			return false;
		}
		const ssize_t n = ::recv(client_fd_, rx_buf_, sizeof(rx_buf_), 0);
		if (n <= 0) {
			return false;
		}
		rx_offset_ = 0;
		rx_len_ = static_cast<size_t>(n);
	}
}

bool MavlinkLockstepServer::sendHilSensor(const ImuBaroMagSample &s, uint8_t id) {
	mavlink_hil_sensor_t pkt{};
	pkt.time_usec = s.time_usec;
	pkt.xacc = s.xacc;
	pkt.yacc = s.yacc;
	pkt.zacc = s.zacc;
	pkt.xgyro = s.xgyro;
	pkt.ygyro = s.ygyro;
	pkt.zgyro = s.zgyro;
	pkt.xmag = s.xmag;
	pkt.ymag = s.ymag;
	pkt.zmag = s.zmag;
	pkt.abs_pressure = s.abs_pressure_hpa;
	pkt.diff_pressure = s.diff_pressure_hpa;
	pkt.pressure_alt = s.pressure_alt_m;
	pkt.temperature = s.temperature_c;
	pkt.fields_updated = s.fields_updated;
	pkt.id = id;

	mavlink_message_t msg{};
	mavlink_msg_hil_sensor_encode(kSimSysId, kSimCompId, &msg, &pkt);
	return sendTcpMessage(msg);
}

bool MavlinkLockstepServer::sendHilGps(const GnssSample &g, uint8_t id) {
	mavlink_hil_gps_t pkt{};
	pkt.time_usec = g.time_utc_usec;
	pkt.lat = g.lat_e7;
	pkt.lon = g.lon_e7;
	pkt.alt = g.alt_mm;
	pkt.eph = g.eph_cm;
	pkt.epv = g.epv_cm;
	pkt.vel = g.vel_cmps;
	pkt.vn = g.vn_cmps;
	pkt.ve = g.ve_cmps;
	pkt.vd = g.vd_cmps;
	pkt.cog = g.cog_cdeg;
	pkt.fix_type = g.fix_type;
	pkt.satellites_visible = g.satellites_visible;
	pkt.id = id;
	pkt.yaw = 0;

	mavlink_message_t msg{};
	mavlink_msg_hil_gps_encode(kSimSysId, kSimCompId, &msg, &pkt);
	return sendTcpMessage(msg);
}

bool MavlinkLockstepServer::sendHilStateQuaternion(uint64_t time_usec, const TrueVehicleState &truth) {
	const auto q = eulerToQuat(truth.phi_rad, truth.theta_rad, truth.psi_rad);

	mavlink_hil_state_quaternion_t pkt{};
	pkt.time_usec = time_usec;
	pkt.attitude_quaternion[0] = static_cast<float>(q[0]);
	pkt.attitude_quaternion[1] = static_cast<float>(q[1]);
	pkt.attitude_quaternion[2] = static_cast<float>(q[2]);
	pkt.attitude_quaternion[3] = static_cast<float>(q[3]);
	pkt.rollspeed = static_cast<float>(truth.p_radps);
	pkt.pitchspeed = static_cast<float>(truth.q_radps);
	pkt.yawspeed = static_cast<float>(truth.r_radps);
	pkt.lat = static_cast<int32_t>(std::llround(truth.lat_deg * 1e7));
	pkt.lon = static_cast<int32_t>(std::llround(truth.lon_deg * 1e7));
	pkt.alt = static_cast<int32_t>(std::llround(truth.alt_msl_m * 1e3));
	pkt.vx = static_cast<int16_t>(std::clamp(std::llround(truth.vn_mps * 100.0), -32767LL, 32767LL));
	pkt.vy = static_cast<int16_t>(std::clamp(std::llround(truth.ve_mps * 100.0), -32767LL, 32767LL));
	pkt.vz = static_cast<int16_t>(std::clamp(std::llround(truth.vd_mps * 100.0), -32767LL, 32767LL));
	pkt.ind_airspeed = static_cast<uint16_t>(std::clamp(
		std::llround(std::hypot(truth.u_mps, std::hypot(truth.v_mps, truth.w_mps)) * 100.0), 0LL, 65535LL));
	pkt.true_airspeed = pkt.ind_airspeed;
	pkt.xacc = static_cast<int16_t>(std::clamp(std::llround(truth.fx_mps2 * 1000.0 / 9.80665), -32767LL, 32767LL));
	pkt.yacc = static_cast<int16_t>(std::clamp(std::llround(truth.fy_mps2 * 1000.0 / 9.80665), -32767LL, 32767LL));
	pkt.zacc = static_cast<int16_t>(std::clamp(std::llround(truth.fz_mps2 * 1000.0 / 9.80665), -32767LL, 32767LL));

	mavlink_message_t msg{};
	mavlink_msg_hil_state_quaternion_encode(kSimSysId, kSimCompId, &msg, &pkt);
	return sendTcpMessage(msg);
}

bool MavlinkLockstepServer::sendRcChannelsInBand(uint32_t time_boot_ms, const std::array<uint16_t, 8> &ch) {
	mavlink_rc_channels_t pkt{};
	pkt.time_boot_ms = time_boot_ms;
	pkt.chancount = 8;
	pkt.chan1_raw = ch[0];
	pkt.chan2_raw = ch[1];
	pkt.chan3_raw = ch[2];
	pkt.chan4_raw = ch[3];
	pkt.chan5_raw = ch[4];
	pkt.chan6_raw = ch[5];
	pkt.chan7_raw = ch[6];
	pkt.chan8_raw = ch[7];
	pkt.chan9_raw = UINT16_MAX;
	pkt.chan10_raw = UINT16_MAX;
	pkt.chan11_raw = UINT16_MAX;
	pkt.chan12_raw = UINT16_MAX;
	pkt.chan13_raw = UINT16_MAX;
	pkt.chan14_raw = UINT16_MAX;
	pkt.chan15_raw = UINT16_MAX;
	pkt.chan16_raw = UINT16_MAX;
	pkt.chan17_raw = UINT16_MAX;
	pkt.chan18_raw = UINT16_MAX;
	pkt.rssi = 254;

	mavlink_message_t msg{};
	mavlink_msg_rc_channels_encode(kSimSysId, kSimCompId, &msg, &pkt);
	return sendTcpMessage(msg);
}

bool MavlinkLockstepServer::waitForActuatorControls(ActuatorReply &out, int timeout_ms) {
	pollfd pfd{};
	pfd.fd = client_fd_;
	pfd.events = POLLIN;

	while (true) {
		while (rx_offset_ < rx_len_) {
			mavlink_message_t msg{};
			if (mavlink_parse_char(MAVLINK_COMM_0, rx_buf_[rx_offset_++], &msg, &rx_status_)) {
				if (msg.msgid == MAVLINK_MSG_ID_HIL_ACTUATOR_CONTROLS) {
					mavlink_hil_actuator_controls_t act{};
					mavlink_msg_hil_actuator_controls_decode(&msg, &act);
					out.time_usec = act.time_usec;
					for (size_t i = 0; i < 16; ++i) {
						out.controls[i] = act.controls[i];
					}
					out.mode = act.mode;
					out.flags = act.flags;
					out.armed = (act.mode & kModeFlagArmed) != 0;
					return true;
				}
			}
		}

		const int ret = ::poll(&pfd, 1, timeout_ms);
		if (ret <= 0) {
			return false;
		}
		const ssize_t n = ::recv(client_fd_, rx_buf_, sizeof(rx_buf_), 0);
		if (n <= 0) {
			return false;
		}
		rx_offset_ = 0;
		rx_len_ = static_cast<size_t>(n);
	}
}

bool MavlinkLockstepServer::sendCommandLongUdp(uint16_t command,
					       float p1, float p2, float p3, float p4,
					       float p5, float p6, float p7) {
	mavlink_command_long_t cmd{};
	cmd.target_system = 0; // Broadcast over private TCP lockstep link (works for any px4 -i instance)
	cmd.target_component = 1;
	cmd.command = command;
	cmd.confirmation = 0;
	cmd.param1 = p1;
	cmd.param2 = p2;
	cmd.param3 = p3;
	cmd.param4 = p4;
	cmd.param5 = p5;
	cmd.param6 = p6;
	cmd.param7 = p7;

	mavlink_message_t msg{};
	mavlink_msg_command_long_encode(kGcsSysId, kGcsCompId, &msg, &cmd);
	// Send in-band over the TCP lockstep stream so SimulatorMavlink publishes
	// vehicle_command at the exact deterministic step k (zero UDP thread jitter).
	return sendTcpMessage(msg);
}

void MavlinkLockstepServer::close() noexcept {
	if (client_fd_ >= 0) {
		::close(client_fd_);
		client_fd_ = -1;
	}
	if (listen_fd_ >= 0) {
		::close(listen_fd_);
		listen_fd_ = -1;
	}
	if (udp_fd_ >= 0) {
		::close(udp_fd_);
		udp_fd_ = -1;
	}
}

} // namespace x500sim
