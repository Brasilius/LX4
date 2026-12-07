#include "sensor_model.hpp"

#include <algorithm>
#include <cmath>

namespace x500sim {

namespace {
constexpr double kEarthRadiusM = 6378137.0;
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

// MAVLink HIL_SENSOR fields_updated bitmask (matches PX4 SimulatorMavlink.hpp)
constexpr uint32_t kMaskAccel = 0b0000000000111u;
constexpr uint32_t kMaskGyro  = 0b0000000111000u;
constexpr uint32_t kMaskMag   = 0b0000111000000u;
constexpr uint32_t kMaskBaro  = 0b1101000000000u;
} // namespace

std::array<double, 4> eulerToQuat(double phi, double theta, double psi) noexcept {
	const double cr = std::cos(phi * 0.5);
	const double sr = std::sin(phi * 0.5);
	const double cp = std::cos(theta * 0.5);
	const double sp = std::sin(theta * 0.5);
	const double cy = std::cos(psi * 0.5);
	const double sy = std::sin(psi * 0.5);

	return {
		cr * cp * cy + sr * sp * sy,
		sr * cp * cy - cr * sp * sy,
		cr * sp * cy + sr * cp * sy,
		cr * cp * sy - sr * sp * cy
	};
}

std::array<double, 3> rotateNedToBody(const std::array<double, 4> &q,
				      const std::array<double, 3> &v) noexcept {
	// Conjugate rotation: q* * (0, v) * q
	const double w = q[0];
	const double x = -q[1];
	const double y = -q[2];
	const double z = -q[3];

	const double tx = 2.0 * (y * v[2] - z * v[1]);
	const double ty = 2.0 * (z * v[0] - x * v[2]);
	const double tz = 2.0 * (x * v[1] - y * v[0]);

	return {
		v[0] + w * tx + (y * tz - z * ty),
		v[1] + w * ty + (z * tx - x * tz),
		v[2] + w * tz + (x * ty - y * tx)
	};
}

DeterministicSensorModel::DeterministicSensorModel(uint64_t master_seed, const SensorNoiseConfig &cfg)
	: cfg_(cfg),
	  rng_accel_(master_seed, RngChannel::Accel),
	  rng_gyro_(master_seed, RngChannel::Gyro),
	  rng_mag_(master_seed, RngChannel::Mag),
	  rng_baro_(master_seed, RngChannel::Baro),
	  rng_gnss_(master_seed, RngChannel::Gnss)
{}

ImuBaroMagSample DeterministicSensorModel::sampleImuBaroMag(uint64_t time_usec,
							    const TrueVehicleState &truth,
							    bool update_mag,
							    bool update_baro) noexcept {
	ImuBaroMagSample s{};
	s.time_usec = time_usec;

	// When noise is disabled, apply a tiny deterministic, seed-independent +/-1 LSB
	// period-4 zero-mean dither (+1,+1,-1,-1) so trapezoidal IMU integration is non-zero
	// and PX4's DataValidator stale-sensor check never rejects a stationary vehicle.
	const double dither_sign = (((imu_sample_count_++ >> 1) & 1ULL) == 0ULL) ? 1.0 : -1.0;
	constexpr double kAccelOneLsbMps2 = 0.005;  // > 16g / 32768 (~0.00479 m/s^2)
	constexpr double kGyroOneLsbRadps = 0.0012; // > 2000 deg/s / 32768 (~0.00107 rad/s)

	const double n_ax = cfg_.enabled ? rng_accel_.normal(0.0, cfg_.accel_noise_std_mps2) : (dither_sign * kAccelOneLsbMps2);
	const double n_ay = cfg_.enabled ? rng_accel_.normal(0.0, cfg_.accel_noise_std_mps2) : (-dither_sign * kAccelOneLsbMps2);
	const double n_az = cfg_.enabled ? rng_accel_.normal(0.0, cfg_.accel_noise_std_mps2) : (dither_sign * kAccelOneLsbMps2);

	const double n_gx = cfg_.enabled ? rng_gyro_.normal(0.0, cfg_.gyro_noise_std_radps) : (dither_sign * kGyroOneLsbRadps);
	const double n_gy = cfg_.enabled ? rng_gyro_.normal(0.0, cfg_.gyro_noise_std_radps) : (-dither_sign * kGyroOneLsbRadps);
	const double n_gz = cfg_.enabled ? rng_gyro_.normal(0.0, cfg_.gyro_noise_std_radps) : (dither_sign * kGyroOneLsbRadps);

	s.xacc = static_cast<float>(truth.fx_mps2 + n_ax);
	s.yacc = static_cast<float>(truth.fy_mps2 + n_ay);
	s.zacc = static_cast<float>(truth.fz_mps2 + n_az);

	s.xgyro = static_cast<float>(truth.p_radps + n_gx);
	s.ygyro = static_cast<float>(truth.q_radps + n_gy);
	s.zgyro = static_cast<float>(truth.r_radps + n_gz);

	s.fields_updated = kMaskAccel | kMaskGyro;

	if (update_mag) {
		const auto q = eulerToQuat(truth.phi_rad, truth.theta_rad, truth.psi_rad);
		const auto mag_body = rotateNedToBody(q, cfg_.mag_ned_gauss);
		const double mag_dither = dither_sign * 1e-4;
		const double n_mx = cfg_.enabled ? rng_mag_.normal(0.0, cfg_.mag_noise_std_gauss) : mag_dither;
		const double n_my = cfg_.enabled ? rng_mag_.normal(0.0, cfg_.mag_noise_std_gauss) : -mag_dither;
		const double n_mz = cfg_.enabled ? rng_mag_.normal(0.0, cfg_.mag_noise_std_gauss) : mag_dither;
		s.xmag = static_cast<float>(mag_body[0] + n_mx);
		s.ymag = static_cast<float>(mag_body[1] + n_my);
		s.zmag = static_cast<float>(mag_body[2] + n_mz);
		s.fields_updated |= kMaskMag;
	}

	if (update_baro) {
		const double n_p = cfg_.enabled ? rng_baro_.normal(0.0, cfg_.baro_noise_std_hpa) : (dither_sign * 1e-3);
		s.abs_pressure_hpa = static_cast<float>(truth.pressure_hpa + n_p);
		s.pressure_alt_m = static_cast<float>(truth.alt_msl_m);
		s.temperature_c = static_cast<float>(truth.temperature_c);
		s.fields_updated |= kMaskBaro;
	}

	return s;
}

GnssSample DeterministicSensorModel::sampleGnss(uint64_t time_utc_usec,
						double dt_gnss_s,
						const TrueVehicleState &truth) noexcept {
	// Advance first-order Gauss-Markov correlated GNSS position error
	if (cfg_.enabled && dt_gnss_s > 0.0 && cfg_.gnss_gm_tau_s > 0.0) {
		const double phi = std::exp(-dt_gnss_s / cfg_.gnss_gm_tau_s);
		const double scale = std::sqrt(std::max(0.0, 1.0 - phi * phi));
		gnss_gm_err_m_[0] = phi * gnss_gm_err_m_[0] + scale * rng_gnss_.normal(0.0, cfg_.gnss_pos_xy_std_m);
		gnss_gm_err_m_[1] = phi * gnss_gm_err_m_[1] + scale * rng_gnss_.normal(0.0, cfg_.gnss_pos_xy_std_m);
		gnss_gm_err_m_[2] = phi * gnss_gm_err_m_[2] + scale * rng_gnss_.normal(0.0, cfg_.gnss_pos_z_std_m);
	} else {
		gnss_gm_err_m_ = {0.0, 0.0, 0.0};
	}

	const double cos_lat = std::max(1e-6, std::cos(truth.lat_deg * kDegToRad));
	const double lat_deg = truth.lat_deg + (gnss_gm_err_m_[0] / kEarthRadiusM) * kRadToDeg;
	const double lon_deg = truth.lon_deg + (gnss_gm_err_m_[1] / (kEarthRadiusM * cos_lat)) * kRadToDeg;
	const double alt_m = truth.alt_msl_m - gnss_gm_err_m_[2];

	const double vn = truth.vn_mps + (cfg_.enabled ? rng_gnss_.normal(0.0, cfg_.gnss_vel_std_mps) : 0.0);
	const double ve = truth.ve_mps + (cfg_.enabled ? rng_gnss_.normal(0.0, cfg_.gnss_vel_std_mps) : 0.0);
	const double vd = truth.vd_mps + (cfg_.enabled ? rng_gnss_.normal(0.0, cfg_.gnss_vel_std_mps) : 0.0);

	const double ground_speed = std::hypot(vn, ve);
	double course_deg = std::atan2(ve, vn) * kRadToDeg;
	if (course_deg < 0.0) {
		course_deg += 360.0;
	}

	GnssSample g{};
	g.time_utc_usec = time_utc_usec;
	g.lat_e7 = static_cast<int32_t>(std::llround(lat_deg * 1e7));
	g.lon_e7 = static_cast<int32_t>(std::llround(lon_deg * 1e7));
	g.alt_mm = static_cast<int32_t>(std::llround(alt_m * 1e3));
	g.vn_cmps = static_cast<int16_t>(std::clamp(std::llround(vn * 100.0), -32767LL, 32767LL));
	g.ve_cmps = static_cast<int16_t>(std::clamp(std::llround(ve * 100.0), -32767LL, 32767LL));
	g.vd_cmps = static_cast<int16_t>(std::clamp(std::llround(vd * 100.0), -32767LL, 32767LL));
	g.vel_cmps = static_cast<uint16_t>(std::clamp(std::llround(ground_speed * 100.0), 0LL, 65534LL));
	g.cog_cdeg = (ground_speed > 0.2)
		? static_cast<uint16_t>(std::clamp(std::llround(course_deg * 100.0), 0LL, 35999LL))
		: static_cast<uint16_t>(65535);
	g.eph_cm = cfg_.enabled ? 45 : 15;
	g.epv_cm = cfg_.enabled ? 80 : 25;
	g.fix_type = 3;
	g.satellites_visible = 12;
	return g;
}

} // namespace x500sim
