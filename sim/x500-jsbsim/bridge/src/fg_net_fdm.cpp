#include "fg_net_fdm.hpp"

#include <arpa/inet.h>
#include <cstring>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>

namespace x500sim {

namespace {

inline uint32_t toBigEndian32(uint32_t v) noexcept {
	return htonl(v);
}

inline uint64_t toBigEndian64(uint64_t v) noexcept {
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
	return __builtin_bswap64(v);
#else
	return v;
#endif
}

inline uint32_t floatToBigEndian(float f) noexcept {
	uint32_t u = 0;
	std::memcpy(&u, &f, sizeof(u));
	return toBigEndian32(u);
}

inline uint64_t doubleToBigEndian(double d) noexcept {
	uint64_t u = 0;
	std::memcpy(&u, &d, sizeof(u));
	return toBigEndian64(u);
}

class BigEndianWriter {
public:
	explicit BigEndianWriter(uint8_t *buf) noexcept : buf_(buf) {}

	void writeU32(uint32_t v) noexcept {
		const uint32_t be = toBigEndian32(v);
		std::memcpy(buf_ + offset_, &be, sizeof(be));
		offset_ += sizeof(be);
	}

	void writeI32(int32_t v) noexcept {
		uint32_t u = 0;
		std::memcpy(&u, &v, sizeof(u));
		writeU32(u);
	}

	void writeF32(float f) noexcept {
		const uint32_t be = floatToBigEndian(f);
		std::memcpy(buf_ + offset_, &be, sizeof(be));
		offset_ += sizeof(be);
	}

	void writeF64(double d) noexcept {
		const uint64_t be = doubleToBigEndian(d);
		std::memcpy(buf_ + offset_, &be, sizeof(be));
		offset_ += sizeof(be);
	}

	size_t bytesWritten() const noexcept { return offset_; }

private:
	uint8_t *buf_;
	size_t offset_{0};
};

} // namespace

std::array<uint8_t, sizeof(FGNetFDM)> encodeFGNetFDM(const FGNetFDM &p) noexcept {
	std::array<uint8_t, sizeof(FGNetFDM)> out{};
	BigEndianWriter w(out.data());

	w.writeU32(p.version);
	w.writeU32(p.padding);

	w.writeF64(p.longitude);
	w.writeF64(p.latitude);
	w.writeF64(p.altitude);
	w.writeF32(p.agl);

	w.writeF32(p.phi);
	w.writeF32(p.theta);
	w.writeF32(p.psi);
	w.writeF32(p.alpha);
	w.writeF32(p.beta);

	w.writeF32(p.phidot);
	w.writeF32(p.thetadot);
	w.writeF32(p.psidot);
	w.writeF32(p.vcas);
	w.writeF32(p.climb_rate);
	w.writeF32(p.v_north);
	w.writeF32(p.v_east);
	w.writeF32(p.v_down);
	w.writeF32(p.v_body_u);
	w.writeF32(p.v_body_v);
	w.writeF32(p.v_body_w);

	w.writeF32(p.A_X_pilot);
	w.writeF32(p.A_Y_pilot);
	w.writeF32(p.A_Z_pilot);

	w.writeF32(p.stall_warning);
	w.writeF32(p.slip_deg);

	w.writeU32(p.num_engines);
	for (int i = 0; i < FGNetFDM::kMaxEngines; ++i) w.writeU32(p.eng_state[i]);
	for (int i = 0; i < FGNetFDM::kMaxEngines; ++i) w.writeF32(p.rpm[i]);
	for (int i = 0; i < FGNetFDM::kMaxEngines; ++i) w.writeF32(p.fuel_flow[i]);
	for (int i = 0; i < FGNetFDM::kMaxEngines; ++i) w.writeF32(p.fuel_px[i]);
	for (int i = 0; i < FGNetFDM::kMaxEngines; ++i) w.writeF32(p.egt[i]);
	for (int i = 0; i < FGNetFDM::kMaxEngines; ++i) w.writeF32(p.cht[i]);
	for (int i = 0; i < FGNetFDM::kMaxEngines; ++i) w.writeF32(p.mp_osi[i]);
	for (int i = 0; i < FGNetFDM::kMaxEngines; ++i) w.writeF32(p.tit[i]);
	for (int i = 0; i < FGNetFDM::kMaxEngines; ++i) w.writeF32(p.oil_temp[i]);
	for (int i = 0; i < FGNetFDM::kMaxEngines; ++i) w.writeF32(p.oil_px[i]);

	w.writeU32(p.num_tanks);
	for (int i = 0; i < FGNetFDM::kMaxTanks; ++i) w.writeF32(p.fuel_quantity[i]);

	w.writeU32(p.num_wheels);
	for (int i = 0; i < FGNetFDM::kMaxWheels; ++i) w.writeU32(p.wow[i]);
	for (int i = 0; i < FGNetFDM::kMaxWheels; ++i) w.writeF32(p.gear_pos[i]);
	for (int i = 0; i < FGNetFDM::kMaxWheels; ++i) w.writeF32(p.gear_steer[i]);
	for (int i = 0; i < FGNetFDM::kMaxWheels; ++i) w.writeF32(p.gear_compression[i]);

	w.writeU32(p.cur_time);
	w.writeI32(p.warp);
	w.writeF32(p.visibility);

	w.writeF32(p.elevator);
	w.writeF32(p.elevator_trim_tab);
	w.writeF32(p.left_flap);
	w.writeF32(p.right_flap);
	w.writeF32(p.left_aileron);
	w.writeF32(p.right_aileron);
	w.writeF32(p.rudder);
	w.writeF32(p.nose_wheel);
	w.writeF32(p.speedbrake);
	w.writeF32(p.spoilers);

	return out;
}

FlightGearViewerSink::~FlightGearViewerSink() {
	close();
}

bool FlightGearViewerSink::openUdp(const std::string &host, uint16_t port) {
	if (sock_fd_ >= 0) {
		::close(sock_fd_);
		sock_fd_ = -1;
	}

	sock_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
	if (sock_fd_ < 0) {
		return false;
	}

	// Strictly non-blocking so FlightGear can never stall the deterministic FDM loop
	const int flags = ::fcntl(sock_fd_, F_GETFL, 0);
	if (flags >= 0) {
		::fcntl(sock_fd_, F_SETFL, flags | O_NONBLOCK);
	}

	std::memset(&dest_addr_, 0, sizeof(dest_addr_));
	dest_addr_.sin_family = AF_INET;
	dest_addr_.sin_port = htons(port);
	if (::inet_pton(AF_INET, host.c_str(), &dest_addr_.sin_addr) != 1) {
		::close(sock_fd_);
		sock_fd_ = -1;
		return false;
	}

	return true;
}

bool FlightGearViewerSink::openTraceFile(const std::string &path) {
	trace_out_.open(path, std::ios::binary | std::ios::trunc);
	if (!trace_out_.is_open()) {
		return false;
	}
	// Magic header: "FGFDM24\0" (8 bytes)
	const char magic[8] = {'F', 'G', 'F', 'D', 'M', '2', '4', '\0'};
	trace_out_.write(magic, sizeof(magic));
	return trace_out_.good();
}

void FlightGearViewerSink::publish(uint64_t sim_time_us, const FGNetFDM &packet) noexcept {
	const auto wire = encodeFGNetFDM(packet);

	if (sock_fd_ >= 0) {
		// Fire-and-forget; intentionally ignore EAGAIN/EWOULDBLOCK
		(void)::sendto(sock_fd_, wire.data(), wire.size(), MSG_DONTWAIT,
			       reinterpret_cast<const sockaddr *>(&dest_addr_), sizeof(dest_addr_));
	}

	if (trace_out_.is_open()) {
		trace_out_.write(reinterpret_cast<const char *>(&sim_time_us), sizeof(sim_time_us));
		trace_out_.write(reinterpret_cast<const char *>(wire.data()), static_cast<std::streamsize>(wire.size()));
	}
}

void FlightGearViewerSink::close() noexcept {
	if (sock_fd_ >= 0) {
		::close(sock_fd_);
		sock_fd_ = -1;
	}
	if (trace_out_.is_open()) {
		trace_out_.flush();
		trace_out_.close();
	}
}

} // namespace x500sim
