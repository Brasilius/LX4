#pragma once

#include <cmath>
#include <cstdint>
#include <random>

namespace x500sim {

enum class RngChannel : uint64_t {
	Accel = 0x1001ULL,
	Gyro  = 0x2002ULL,
	Mag   = 0x3003ULL,
	Baro  = 0x4004ULL,
	Gnss  = 0x5005ULL,
	Wind  = 0x6006ULL,
};

// SplitMix64 mixer for deriving independent, well-distributed 64-bit seeds
inline uint64_t splitmix64(uint64_t x) noexcept {
	x += 0x9e3779b97f4a7c15ULL;
	x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
	x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
	return x ^ (x >> 31);
}

// Bit-exact portable PRNG channel using mt19937_64 and an explicit Box-Muller
// Gaussian sampler (avoids std::normal_distribution libstdc++/libc++ differences).
class DeterministicRng {
public:
	DeterministicRng() noexcept : DeterministicRng(0ULL, RngChannel::Accel) {}

	DeterministicRng(uint64_t master_seed, RngChannel channel) noexcept
		: engine_(splitmix64(master_seed ^ (static_cast<uint64_t>(channel) * 0x9e3779b97f4a7c15ULL)))
	{}

	// Uniform in (0, 1] with full 53-bit double precision
	double uniformOpen01() noexcept {
		// Top 53 bits of 64-bit output -> (0, 1]
		const uint64_t r = engine_() >> 11;
		return (static_cast<double>(r) + 1.0) * (1.0 / 9007199254740992.0);
	}

	// Deterministic Box-Muller standard normal draw N(0, 1)
	double standardNormal() noexcept {
		if (has_spare_) {
			has_spare_ = false;
			return spare_;
		}

		const double u1 = uniformOpen01();
		const double u2 = uniformOpen01();
		const double mag = std::sqrt(-2.0 * std::log(u1));
		constexpr double kTwoPi = 6.283185307179586476925286766559;
		const double theta = kTwoPi * u2;
		spare_ = mag * std::sin(theta);
		has_spare_ = true;
		return mag * std::cos(theta);
	}

	double normal(double mean, double stddev) noexcept {
		if (stddev <= 0.0) {
			return mean;
		}
		return mean + stddev * standardNormal();
	}

private:
	std::mt19937_64 engine_;
	bool has_spare_{false};
	double spare_{0.0};
};

} // namespace x500sim
