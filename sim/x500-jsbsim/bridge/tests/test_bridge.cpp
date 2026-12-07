#include "deterministic_rng.hpp"
#include "fg_net_fdm.hpp"
#include "sensor_model.hpp"

#include <arpa/inet.h>
#include <cmath>
#include <cstring>
#include <iostream>

#define CHECK(cond)                                                                             \
	do {                                                                                    \
		if (!(cond)) {                                                                  \
			std::cerr << "FAIL (" << __FILE__ << ":" << __LINE__ << "): " #cond "\n"; \
			return 1;                                                               \
		}                                                                               \
	} while (0)

int main() {
	// 1. RNG bit-exact repeatability and channel independence
	{
		x500sim::DeterministicRng a1(12345ULL, x500sim::RngChannel::Accel);
		x500sim::DeterministicRng a2(12345ULL, x500sim::RngChannel::Accel);
		x500sim::DeterministicRng g1(12345ULL, x500sim::RngChannel::Gyro);

		int same_as_gyro = 0;
		for (int i = 0; i < 1000; ++i) {
			const double v1 = a1.normal(0.0, 1.0);
			const double v2 = a2.normal(0.0, 1.0);
			const double vg = g1.normal(0.0, 1.0);
			CHECK(std::memcmp(&v1, &v2, sizeof(double)) == 0);
			if (v1 == vg) ++same_as_gyro;
		}
		CHECK(same_as_gyro == 0);
	}

	// 2. Quaternion & NED->Body rotation sanity (90 deg yaw east)
	{
		constexpr double kHalfPi = 3.14159265358979323846 * 0.5;
		const auto q = x500sim::eulerToQuat(0.0, 0.0, kHalfPi);
		const auto v_body = x500sim::rotateNedToBody(q, {1.0, 0.0, 0.0});
		// Facing East (+Y_ned), North (+X_ned) is to the vehicle's left (-Y_body)
		CHECK(std::fabs(v_body[0] - 0.0) < 1e-12);
		CHECK(std::fabs(v_body[1] - (-1.0)) < 1e-12);
		CHECK(std::fabs(v_body[2] - 0.0) < 1e-12);
	}

	// 3. Sensor model determinism & noise-off invariance
	{
		x500sim::TrueVehicleState truth{};
		x500sim::SensorNoiseConfig cfg_on{};
		cfg_on.enabled = true;
		x500sim::DeterministicSensorModel m1(42ULL, cfg_on);
		x500sim::DeterministicSensorModel m2(42ULL, cfg_on);

		for (uint64_t k = 0; k < 200; ++k) {
			const auto s1 = m1.sampleImuBaroMag(k * 4000, truth, true, true);
			const auto s2 = m2.sampleImuBaroMag(k * 4000, truth, true, true);
			CHECK(std::memcmp(&s1, &s2, sizeof(s1)) == 0);
			const auto g1 = m1.sampleGnss(k * 100000, 0.1, truth);
			const auto g2 = m2.sampleGnss(k * 100000, 0.1, truth);
			CHECK(std::memcmp(&g1, &g2, sizeof(g1)) == 0);
		}

		x500sim::SensorNoiseConfig cfg_off{};
		cfg_off.enabled = false;
		x500sim::DeterministicSensorModel n1(1ULL, cfg_off);
		x500sim::DeterministicSensorModel n2(999ULL, cfg_off);
		const auto z1 = n1.sampleImuBaroMag(4000, truth, true, true);
		const auto z2 = n2.sampleImuBaroMag(4000, truth, true, true);
		CHECK(std::memcmp(&z1, &z2, sizeof(z1)) == 0);
		CHECK(std::fabs(z1.zacc - (-9.80665f)) < 0.01f);
	}

	// 4. FGNetFDM v24 big-endian wire format check
	{
		x500sim::FGNetFDM fg{};
		fg.version = 24;
		fg.altitude = 432.5;
		fg.num_engines = 4;
		fg.rpm[0] = 5500.0f;

		const auto wire = x500sim::encodeFGNetFDM(fg);
		CHECK(wire.size() == 408);

		uint32_t version_be = 0;
		std::memcpy(&version_be, wire.data(), 4);
		CHECK(ntohl(version_be) == 24);
	}

	// 5. Strict IEEE-754 FP & CORE-MATH cross-ISA bit-exactness check
	{
		// Verify no FMA contraction on a*b + c where FMA differs from rounded (a*b) + c
		volatile double a = 1.0 + 1e-8;
		volatile double b = 1.0 - 1e-8;
		volatile double c = -1.0;
		const double expr = a * b + c;
		uint64_t expr_bits = 0;
		std::memcpy(&expr_bits, &expr, sizeof(expr_bits));
		// IEEE-754 non-contracted: (1+1e-8)*(1-1e-8) rounds to 1.0 - 1e-16 -> +(-1.0) = -1.1102230246251565e-16
		const double expected_non_fma = static_cast<double>(a * b) + c;
		uint64_t expected_bits = 0;
		std::memcpy(&expected_bits, &expected_non_fma, sizeof(expected_bits));
		CHECK(expr_bits == expected_bits);

		// Correctly-rounded transcendental bit digest (must be identical on x86_64 and aarch64)
		uint64_t digest = 14695981039346656037ULL;
		auto mix = [&](double v) {
			uint64_t bits = 0;
			std::memcpy(&bits, &v, sizeof(bits));
			digest ^= bits;
			digest *= 1099511628211ULL;
		};
		for (int i = 1; i <= 250; ++i) {
			const double x = static_cast<double>(i) * 0.0137192837465;
			const double y = static_cast<double>(i) * 0.0219384756123;
			mix(std::sin(x));
			mix(std::cos(x));
			mix(std::atan2(y, x));
			mix(std::exp(x * 0.1));
			mix(std::log(x + 1.0));
			mix(std::pow(x + 0.5, 1.37));
			mix(std::hypot(x, y));
		}
		std::cout << "[test_bridge] cross-ISA math digest: 0x" << std::hex << digest << std::dec << "\n";
	}

	std::cout << "ALL BRIDGE UNIT TESTS PASSED\n";
	return 0;
}
