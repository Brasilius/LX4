#pragma once

#include "deterministic_rng.hpp"

#include <array>
#include <cstdint>

namespace x500sim {

struct TrueVehicleState {
	// Geodetic WGS84 position
	double lat_deg{47.458219};
	double lon_deg{8.555476};
	double alt_msl_m{432.0};
	double alt_agl_m{0.0};

	// NED velocity (m/s)
	double vn_mps{0.0};
	double ve_mps{0.0};
	double vd_mps{0.0};

	// Body FRD velocity (m/s)
	double u_mps{0.0};
	double v_mps{0.0};
	double w_mps{0.0};

	// Euler ZYX attitude (rad): roll (phi), pitch (theta), yaw/heading (psi)
	double phi_rad{0.0};
	double theta_rad{0.0};
	double psi_rad{0.0};

	// Body FRD angular velocity (rad/s)
	double p_radps{0.0};
	double q_radps{0.0};
	double r_radps{0.0};

	// Body FRD specific force sensed by IMU (m/s^2); stationary on ground = [0, 0, -g]
	double fx_mps2{0.0};
	double fy_mps2{0.0};
	double fz_mps2{-9.80665};

	// Atmosphere
	double pressure_hpa{1013.25};
	double temperature_c{15.0};

	// Propulsion telemetry
	std::array<double, 4> motor_rpm{0.0, 0.0, 0.0, 0.0};
	double battery_voltage_v{16.8};
	double battery_current_a{0.0};
	double battery_soc{1.0};
};

struct ImuBaroMagSample {
	uint64_t time_usec{0};
	float xacc{0.0f};
	float yacc{0.0f};
	float zacc{0.0f};
	float xgyro{0.0f};
	float ygyro{0.0f};
	float zgyro{0.0f};
	float xmag{0.0f};
	float ymag{0.0f};
	float zmag{0.0f};
	float abs_pressure_hpa{1013.25f};
	float diff_pressure_hpa{0.0f};
	float pressure_alt_m{0.0f};
	float temperature_c{15.0f};
	uint32_t fields_updated{0};
};

struct GnssSample {
	uint64_t time_utc_usec{0};
	int32_t lat_e7{0};
	int32_t lon_e7{0};
	int32_t alt_mm{0};
	int16_t vn_cmps{0};
	int16_t ve_cmps{0};
	int16_t vd_cmps{0};
	uint16_t vel_cmps{0};
	uint16_t cog_cdeg{0};
	uint16_t eph_cm{50};
	uint16_t epv_cm{80};
	uint8_t fix_type{3};
	uint8_t satellites_visible{12};
};

struct SensorNoiseConfig {
	bool enabled{true};
	double accel_noise_std_mps2{0.04};
	double gyro_noise_std_radps{0.0015};
	double mag_noise_std_gauss{0.004};
	double baro_noise_std_hpa{0.04};

	// Non-white first-order Gauss-Markov GNSS position error model
	double gnss_gm_tau_s{60.0};
	double gnss_pos_xy_std_m{0.35};
	double gnss_pos_z_std_m{0.70};
	double gnss_vel_std_mps{0.04};

	// Local NED magnetic field in Gauss (LSZH default: ~0.485 G, ~63.6 deg incl, ~3 deg decl)
	std::array<double, 3> mag_ned_gauss{0.215, 0.011, 0.435};
};

// Quaternion [w, x, y, z] from ZYX Euler angles (roll phi, pitch theta, yaw psi)
std::array<double, 4> eulerToQuat(double phi, double theta, double psi) noexcept;

// Rotate a NED vector into body FRD frame using attitude quaternion q (body -> NED)
std::array<double, 3> rotateNedToBody(const std::array<double, 4> &q,
				      const std::array<double, 3> &v_ned) noexcept;

class DeterministicSensorModel {
public:
	DeterministicSensorModel(uint64_t master_seed, const SensorNoiseConfig &cfg);

	ImuBaroMagSample sampleImuBaroMag(uint64_t time_usec,
					  const TrueVehicleState &truth,
					  bool update_mag,
					  bool update_baro) noexcept;

	GnssSample sampleGnss(uint64_t time_utc_usec,
			      double dt_gnss_s,
			      const TrueVehicleState &truth) noexcept;

private:
	SensorNoiseConfig cfg_;
	DeterministicRng rng_accel_;
	DeterministicRng rng_gyro_;
	DeterministicRng rng_mag_;
	DeterministicRng rng_baro_;
	DeterministicRng rng_gnss_;

	// First-order Gauss-Markov GNSS position error states (meters, NED)
	std::array<double, 3> gnss_gm_err_m_{0.0, 0.0, 0.0};
	uint64_t imu_sample_count_{0};
};

} // namespace x500sim
