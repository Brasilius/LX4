#include "fg_net_fdm.hpp"
#include "mavlink_lockstep.hpp"
#include "scenario_driver.hpp"
#include "sensor_model.hpp"

#include <FGFDMExec.h>
#include <initialization/FGInitialCondition.h>
#include <input_output/FGPropertyManager.h>

#include <algorithm>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

namespace {

constexpr double kFtToM = 0.3048;
constexpr double kMToFt = 1.0 / 0.3048;
constexpr double kPsfToHpa = 47.88025898033584 * 0.01;
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr double kFpsToKnots = 0.5924838012958964;

volatile sig_atomic_t g_stop = 0;

void handleSignal(int) {
	g_stop = 1;
}

struct BridgeConfig {
	std::string model_dir{"models"};
	std::string aircraft{"holybro_x500"};
	std::string init_file{"init_flat.xml"};
	std::string scenario_path;
	std::string trace_csv_path;
	std::string fg_trace_path;
	std::string fg_host{"127.0.0.1"};
	uint16_t fg_port{5550};
	bool fg_udp_enabled{true};
	uint16_t px4_tcp_port{4560};
	uint16_t px4_cmd_udp_port{14580};
	uint32_t step_hz{250};
	uint32_t substeps{4};
	uint32_t fg_hz{62};
	double duration_s{30.0};
	uint64_t seed{42};
	uint64_t utc_epoch_us{1767225600ULL * 1000000ULL}; // 2026-01-01T00:00:00Z
	bool noise_enabled{true};
	bool realtime_pace{false};

	// Optional site & Monte Carlo perturbation parameters
	bool has_mag_ned{false};
	std::array<double, 3> mag_ned_gauss{0.215, 0.011, 0.435};
	std::array<double, 3> wind_ned_mps{0.0, 0.0, 0.0};
	bool has_gust{false};
	double gust_at_s{20.0};
	double gust_dur_s{5.0};
	std::array<double, 3> gust_ned_mps{0.0, 0.0, 0.0};
	double mass_kg{-1.0};
	double thrust_scale{1.0};
	double init_soc{1.0};
	bool has_init_yaw{false};
	double init_yaw_deg{0.0};
	double gnss_noise_scale{1.0};
	bool stop_on_disarm{false};
};

std::array<double, 3> parseVec3(const std::string &s) {
	std::array<double, 3> out{0.0, 0.0, 0.0};
	std::stringstream ss(s);
	std::string item;
	for (int i = 0; i < 3; ++i) {
		if (!std::getline(ss, item, ',')) {
			throw std::runtime_error("Expected comma-separated 3-vector, got: " + s);
		}
		out[i] = std::stod(item);
	}
	return out;
}

void printUsage(const char *prog) {
	std::cout << "Usage: " << prog << " [options]\n"
		  << "  --model-dir DIR         JSBSim models root directory (default: models)\n"
		  << "  --aircraft NAME         JSBSim aircraft directory/XML name (default: holybro_x500)\n"
		  << "  --init FILE             JSBSim init XML filename (default: init_flat.xml)\n"
		  << "  --scenario FILE         Optional deterministic JSON scenario file\n"
		  << "  --duration SEC          Max sim duration in seconds (default: 30, or scenario duration)\n"
		  << "  --seed UINT64           Master PRNG seed (default: 42)\n"
		  << "  --noise on|off          Enable/disable seeded sensor noise (default: on)\n"
		  << "  --step-hz HZ            PX4 lockstep HIL_SENSOR rate (default: 250)\n"
		  << "  --substeps N            JSBSim integration substeps per sensor tick (default: 4)\n"
		  << "  --tcp-port PORT         PX4 SimulatorMavlink TCP listen port (default: 4560)\n"
		  << "  --fg-host IP            FlightGear viewer UDP host (default: 127.0.0.1)\n"
		  << "  --fg-port PORT          FlightGear viewer UDP port (default: 5550)\n"
		  << "  --no-fg-udp             Disable FlightGear UDP packets (headless)\n"
		  << "  --record-fg FILE        Write deterministic .fgfdm binary trace for offline FG replay\n"
		  << "  --trace-csv FILE        Write bit-exact IEEE-754 JSBSim state trace CSV\n"
		  << "  --utc-epoch-us UINT64   Fixed UTC epoch in microseconds (default: 2026-01-01T00:00:00Z)\n"
		  << "  --mag-ned N,E,D         Local NED magnetic field in Gauss\n"
		  << "  --wind-ned N,E,D        Steady NED wind vector in m/s\n"
		  << "  --gust-at-s SEC         Deterministic gust start time (s)\n"
		  << "  --gust-dur-s SEC        Deterministic gust duration (s)\n"
		  << "  --gust-ned N,E,D        Additional NED gust vector in m/s\n"
		  << "  --mass-kg KG            Override empty weight in kg\n"
		  << "  --thrust-scale SCALE    Propulsion thrust multiplier (default: 1.0)\n"
		  << "  --init-soc FRAC         Initial battery state-of-charge [0..1] (default: 1.0)\n"
		  << "  --init-yaw-deg DEG      Initial heading in degrees\n"
		  << "  --gnss-noise-scale S    GNSS noise scale factor (default: 1.0)\n"
		  << "  --stop-on-disarm        Stop cleanly 2 s after airborne landing + disarm\n";
}

bool parseArgs(int argc, char **argv, BridgeConfig &cfg) {
	bool duration_overridden = false;
	for (int i = 1; i < argc; ++i) {
		const std::string arg = argv[i];
		auto needVal = [&](const char *name) -> std::string {
			if (i + 1 >= argc) {
				throw std::runtime_error(std::string("Missing value for ") + name);
			}
			return argv[++i];
		};

		if (arg == "--model-dir") cfg.model_dir = needVal("--model-dir");
		else if (arg == "--aircraft") cfg.aircraft = needVal("--aircraft");
		else if (arg == "--init") cfg.init_file = needVal("--init");
		else if (arg == "--scenario") cfg.scenario_path = needVal("--scenario");
		else if (arg == "--duration") {
			cfg.duration_s = std::stod(needVal("--duration"));
			duration_overridden = true;
		} else if (arg == "--seed") cfg.seed = std::stoull(needVal("--seed"));
		else if (arg == "--noise") {
			const std::string v = needVal("--noise");
			cfg.noise_enabled = (v == "on" || v == "1" || v == "true");
		} else if (arg == "--step-hz") cfg.step_hz = static_cast<uint32_t>(std::stoul(needVal("--step-hz")));
		else if (arg == "--substeps") cfg.substeps = static_cast<uint32_t>(std::stoul(needVal("--substeps")));
		else if (arg == "--tcp-port") cfg.px4_tcp_port = static_cast<uint16_t>(std::stoul(needVal("--tcp-port")));
		else if (arg == "--fg-host") cfg.fg_host = needVal("--fg-host");
		else if (arg == "--fg-port") cfg.fg_port = static_cast<uint16_t>(std::stoul(needVal("--fg-port")));
		else if (arg == "--no-fg-udp") cfg.fg_udp_enabled = false;
		else if (arg == "--record-fg") cfg.fg_trace_path = needVal("--record-fg");
		else if (arg == "--trace-csv") cfg.trace_csv_path = needVal("--trace-csv");
		else if (arg == "--utc-epoch-us") cfg.utc_epoch_us = std::stoull(needVal("--utc-epoch-us"));
		else if (arg == "--mag-ned") { cfg.mag_ned_gauss = parseVec3(needVal("--mag-ned")); cfg.has_mag_ned = true; }
		else if (arg == "--wind-ned") cfg.wind_ned_mps = parseVec3(needVal("--wind-ned"));
		else if (arg == "--gust-at-s") { cfg.gust_at_s = std::stod(needVal("--gust-at-s")); cfg.has_gust = true; }
		else if (arg == "--gust-dur-s") cfg.gust_dur_s = std::stod(needVal("--gust-dur-s"));
		else if (arg == "--gust-ned") { cfg.gust_ned_mps = parseVec3(needVal("--gust-ned")); cfg.has_gust = true; }
		else if (arg == "--mass-kg") cfg.mass_kg = std::stod(needVal("--mass-kg"));
		else if (arg == "--thrust-scale") cfg.thrust_scale = std::stod(needVal("--thrust-scale"));
		else if (arg == "--init-soc") cfg.init_soc = std::clamp(std::stod(needVal("--init-soc")), 0.05, 1.0);
		else if (arg == "--init-yaw-deg") { cfg.init_yaw_deg = std::stod(needVal("--init-yaw-deg")); cfg.has_init_yaw = true; }
		else if (arg == "--gnss-noise-scale") cfg.gnss_noise_scale = std::stod(needVal("--gnss-noise-scale"));
		else if (arg == "--stop-on-disarm") cfg.stop_on_disarm = true;
		else if (arg == "-h" || arg == "--help") {
			printUsage(argv[0]);
			return false;
		} else {
			std::cerr << "Unknown option: " << arg << "\n";
			printUsage(argv[0]);
			return false;
		}
	}

	if (!duration_overridden && !cfg.scenario_path.empty()) {
		// Will be replaced by scenario.duration_s after loading
		cfg.duration_s = -1.0;
	}
	return true;
}

x500sim::TrueVehicleState readTruth(JSBSim::FGFDMExec &fdm) {
	x500sim::TrueVehicleState t{};
	t.lat_deg = fdm.GetPropertyValue("position/lat-geod-deg");
	t.lon_deg = fdm.GetPropertyValue("position/long-gc-deg");
	t.alt_msl_m = fdm.GetPropertyValue("position/h-sl-meters");
	t.alt_agl_m = fdm.GetPropertyValue("position/h-agl-ft") * kFtToM;

	t.vn_mps = fdm.GetPropertyValue("velocities/v-north-fps") * kFtToM;
	t.ve_mps = fdm.GetPropertyValue("velocities/v-east-fps") * kFtToM;
	t.vd_mps = fdm.GetPropertyValue("velocities/v-down-fps") * kFtToM;

	t.u_mps = fdm.GetPropertyValue("velocities/u-fps") * kFtToM;
	t.v_mps = fdm.GetPropertyValue("velocities/v-fps") * kFtToM;
	t.w_mps = fdm.GetPropertyValue("velocities/w-fps") * kFtToM;

	t.phi_rad = fdm.GetPropertyValue("attitude/phi-rad");
	t.theta_rad = fdm.GetPropertyValue("attitude/theta-rad");
	t.psi_rad = fdm.GetPropertyValue("attitude/psi-rad");

	t.p_radps = fdm.GetPropertyValue("velocities/p-rad_sec");
	t.q_radps = fdm.GetPropertyValue("velocities/q-rad_sec");
	t.r_radps = fdm.GetPropertyValue("velocities/r-rad_sec");

	t.fx_mps2 = fdm.GetPropertyValue("accelerations/a-pilot-x-ft_sec2") * kFtToM;
	t.fy_mps2 = fdm.GetPropertyValue("accelerations/a-pilot-y-ft_sec2") * kFtToM;
	t.fz_mps2 = fdm.GetPropertyValue("accelerations/a-pilot-z-ft_sec2") * kFtToM;

	t.pressure_hpa = fdm.GetPropertyValue("atmosphere/P-psf") * kPsfToHpa;
	t.temperature_c = (fdm.GetPropertyValue("atmosphere/T-R") - 491.67) * (5.0 / 9.0);

	t.motor_rpm[0] = fdm.GetPropertyValue("propulsion/x500/motor0-rpm");
	t.motor_rpm[1] = fdm.GetPropertyValue("propulsion/x500/motor1-rpm");
	t.motor_rpm[2] = fdm.GetPropertyValue("propulsion/x500/motor2-rpm");
	t.motor_rpm[3] = fdm.GetPropertyValue("propulsion/x500/motor3-rpm");

	t.battery_voltage_v = fdm.GetPropertyValue("propulsion/x500/battery-voltage-v");
	t.battery_current_a = fdm.GetPropertyValue("propulsion/x500/battery-current-a");
	t.battery_soc = fdm.GetPropertyValue("propulsion/x500/battery-soc");

	return t;
}

x500sim::FGNetFDM buildFgPacket(uint64_t sim_time_us, const x500sim::TrueVehicleState &t) {
	x500sim::FGNetFDM fg{};
	fg.version = x500sim::FGNetFDM::kVersion;
	fg.longitude = t.lon_deg * kDegToRad;
	fg.latitude = t.lat_deg * kDegToRad;
	fg.altitude = t.alt_msl_m;
	fg.agl = static_cast<float>(t.alt_agl_m);

	fg.phi = static_cast<float>(t.phi_rad);
	fg.theta = static_cast<float>(t.theta_rad);
	fg.psi = static_cast<float>(t.psi_rad);

	fg.phidot = static_cast<float>(t.p_radps);
	fg.thetadot = static_cast<float>(t.q_radps);
	fg.psidot = static_cast<float>(t.r_radps);

	const double v_total_fps = std::hypot(t.u_mps, std::hypot(t.v_mps, t.w_mps)) * kMToFt;
	fg.vcas = static_cast<float>(v_total_fps * kFpsToKnots);
	fg.climb_rate = static_cast<float>(-t.vd_mps * kMToFt);
	fg.v_north = static_cast<float>(t.vn_mps * kMToFt);
	fg.v_east = static_cast<float>(t.ve_mps * kMToFt);
	fg.v_down = static_cast<float>(t.vd_mps * kMToFt);
	fg.v_body_u = static_cast<float>(t.u_mps * kMToFt);
	fg.v_body_v = static_cast<float>(t.v_mps * kMToFt);
	fg.v_body_w = static_cast<float>(t.w_mps * kMToFt);

	fg.A_X_pilot = static_cast<float>(t.fx_mps2 * kMToFt);
	fg.A_Y_pilot = static_cast<float>(t.fy_mps2 * kMToFt);
	fg.A_Z_pilot = static_cast<float>(t.fz_mps2 * kMToFt);

	fg.num_engines = 4;
	for (int i = 0; i < 4; ++i) {
		fg.eng_state[i] = (t.motor_rpm[i] > 10.0) ? 2u : 0u; // 2 = running
		fg.rpm[i] = static_cast<float>(t.motor_rpm[i]);
	}

	fg.cur_time = static_cast<uint32_t>(sim_time_us / 1000000ULL);
	fg.visibility = 20000.0f;
	return fg;
}

} // namespace

int main(int argc, char **argv) {
	std::signal(SIGINT, handleSignal);
	std::signal(SIGTERM, handleSignal);

	BridgeConfig cfg;
	try {
		if (!parseArgs(argc, argv, cfg)) {
			return 0;
		}
	} catch (const std::exception &e) {
		std::cerr << "Argument error: " << e.what() << "\n";
		return 1;
	}

	if (cfg.step_hz == 0 || (1000000ULL % cfg.step_hz) != 0) {
		std::cerr << "ERROR: --step-hz must evenly divide 1,000,000 us (e.g. 250, 200, 500).\n";
		return 1;
	}
	const uint64_t dt_us = 1000000ULL / cfg.step_hz;
	const double dt_sub_s = 1.0 / (static_cast<double>(cfg.step_hz) * static_cast<double>(cfg.substeps));

	x500sim::Scenario scenario;
	if (!cfg.scenario_path.empty()) {
		try {
			scenario = x500sim::loadScenarioJson(cfg.scenario_path, cfg.step_hz);
			if (cfg.duration_s < 0.0) {
				cfg.duration_s = scenario.duration_s;
			}
			std::cout << "[bridge] Loaded scenario '" << scenario.name
				  << "' (" << scenario.events.size() << " events, duration=" << cfg.duration_s << "s)\n";
		} catch (const std::exception &e) {
			std::cerr << "ERROR loading scenario: " << e.what() << "\n";
			return 1;
		}
	}

	// 1. Initialize JSBSim deterministically
	JSBSim::FGFDMExec fdm;
	fdm.SetDebugLevel(0);
	fdm.SetRootDir(SGPath(cfg.model_dir));
	fdm.SetAircraftPath(SGPath("."));
	fdm.SetEnginePath(SGPath("engine"));
	fdm.SetSystemsPath(SGPath("systems"));
	fdm.Setdt(dt_sub_s);

	if (!fdm.LoadModel(cfg.aircraft)) {
		std::cerr << "ERROR: Failed to load JSBSim aircraft model '" << cfg.aircraft
			  << "' from '" << cfg.model_dir << "'\n";
		return 1;
	}

	auto ic = fdm.GetIC();
	if (!ic || !ic->Load(SGPath(cfg.init_file))) {
		std::cerr << "ERROR: Failed to load JSBSim initial condition '" << cfg.init_file << "'\n";
		return 1;
	}

	if (cfg.has_init_yaw) {
		ic->SetPsiDegIC(cfg.init_yaw_deg);
	}
	if (cfg.mass_kg > 0.0) {
		constexpr double kKgToLbs = 2.2046226218487757;
		fdm.SetPropertyValue("inertia/empty-weight-lbs", cfg.mass_kg * kKgToLbs);
	}

	if (!fdm.RunIC()) {
		std::cerr << "ERROR: JSBSim RunIC() failed\n";
		return 1;
	}

	// Apply propulsion / battery / steady-wind initial parameters
	for (int i = 0; i < 4; ++i) {
		fdm.SetPropertyValue("fcs/x500-motor-cmd-" + std::to_string(i), 0.0);
	}
	fdm.SetPropertyValue("propulsion/x500/thrust-scale", cfg.thrust_scale);
	fdm.SetPropertyValue("propulsion/x500/battery-init-used-frac", 1.0 - cfg.init_soc);
	fdm.SetPropertyValue("atmosphere/wind-north-fps", cfg.wind_ned_mps[0] * kMToFt);
	fdm.SetPropertyValue("atmosphere/wind-east-fps", cfg.wind_ned_mps[1] * kMToFt);
	fdm.SetPropertyValue("atmosphere/wind-down-fps", cfg.wind_ned_mps[2] * kMToFt);

	// 2. Initialize deterministic sensors & FlightGear viewer sink
	x500sim::SensorNoiseConfig noise_cfg{};
	noise_cfg.enabled = cfg.noise_enabled;
	if (cfg.has_mag_ned) {
		noise_cfg.mag_ned_gauss = cfg.mag_ned_gauss;
	}
	noise_cfg.gnss_pos_xy_std_m *= cfg.gnss_noise_scale;
	noise_cfg.gnss_pos_z_std_m *= cfg.gnss_noise_scale;
	noise_cfg.gnss_vel_std_mps *= cfg.gnss_noise_scale;
	x500sim::DeterministicSensorModel sensors(cfg.seed, noise_cfg);

	x500sim::FlightGearViewerSink fg_sink;
	if (cfg.fg_udp_enabled) {
		if (!fg_sink.openUdp(cfg.fg_host, cfg.fg_port)) {
			std::cerr << "WARN: Could not open FlightGear UDP sink " << cfg.fg_host << ":" << cfg.fg_port << "\n";
		}
	}
	if (!cfg.fg_trace_path.empty()) {
		if (!fg_sink.openTraceFile(cfg.fg_trace_path)) {
			std::cerr << "ERROR: Failed to open FG trace output file: " << cfg.fg_trace_path << "\n";
			return 1;
		}
	}

	std::ofstream csv_out;
	if (!cfg.trace_csv_path.empty()) {
		csv_out.open(cfg.trace_csv_path, std::ios::trunc);
		if (!csv_out.is_open()) {
			std::cerr << "ERROR: Failed to open CSV trace file: " << cfg.trace_csv_path << "\n";
			return 1;
		}
		csv_out << std::setprecision(17);
		csv_out << "step,time_us,lat_deg,lon_deg,alt_msl_m,alt_agl_m,"
			<< "vn_mps,ve_mps,vd_mps,phi_rad,theta_rad,psi_rad,"
			<< "p_radps,q_radps,r_radps,fx_mps2,fy_mps2,fz_mps2,"
			<< "cmd0,cmd1,cmd2,cmd3,rpm0,rpm1,rpm2,rpm3,bat_v,bat_a,bat_soc,armed\n";
	}

	// 3. Wait for PX4 SITL SimulatorMavlink TCP connection
	x500sim::MavlinkLockstepServer mav;
	mav.openCommandUdp("127.0.0.1", cfg.px4_cmd_udp_port);

	std::cout << "[bridge] Listening for PX4 SimulatorMavlink on TCP port " << cfg.px4_tcp_port
		  << " (seed=" << cfg.seed << ", noise=" << (cfg.noise_enabled ? "on" : "off")
		  << ", dt_us=" << dt_us << ", substeps=" << cfg.substeps << ")\n" << std::flush;

	if (!mav.listenAndAccept(cfg.px4_tcp_port)) {
		std::cerr << "ERROR: Failed to accept PX4 TCP connection on port " << cfg.px4_tcp_port << "\n";
		return 1;
	}

	if (!mav.waitForHeartbeat(30000)) {
		std::cerr << "ERROR: Timed out waiting for PX4 HEARTBEAT\n";
		return 1;
	}

	std::cout << "[bridge] PX4 connected; sending t_0 bootstrap sensor frame...\n" << std::flush;

	const uint64_t gps_div = std::max<uint64_t>(1, cfg.step_hz / 10);  // 10 Hz GPS
	const uint64_t mag_div = std::max<uint64_t>(1, cfg.step_hz / 50);  // 50 Hz Mag
	const uint64_t baro_div = std::max<uint64_t>(1, cfg.step_hz / 50); // 50 Hz Baro
	const uint64_t gt_div = std::max<uint64_t>(1, cfg.step_hz / 50);   // 50 Hz Ground Truth
	const uint64_t fg_div = std::max<uint64_t>(1, cfg.step_hz / 62);   // ~62.5 Hz FG viewer
	const uint64_t rc_div = std::max<uint64_t>(1, cfg.step_hz / 50);   // 50 Hz in-band RC
	const double dt_gps_s = static_cast<double>(gps_div) / static_cast<double>(cfg.step_hz);

	// Bootstrap phase: advance fixed stationary ticks until PX4's initial discovery timers
	// (e.g. VehicleAngularVelocity 10 ms / MixingOutput 50 ms) fire and emit the very first
	// HIL_ACTUATOR_CONTROLS. Once received, switch to strict 1-to-1 blocking lockstep.
	x500sim::TrueVehicleState truth = readTruth(fdm);
	const double home_alt_msl_m = truth.alt_msl_m;
	x500sim::ActuatorReply act{};
	uint64_t boot_tick = 0;
	bool lockstep_engaged = false;
	constexpr uint64_t kMaxBootstrapTicks = 100; // up to 400 ms sim time

	for (; boot_tick < kMaxBootstrapTicks && !g_stop; ++boot_tick) {
		const uint64_t boot_time_us = (boot_tick + 1) * dt_us;
		if (boot_tick % gt_div == 0) {
			mav.sendHilStateQuaternion(boot_time_us, truth);
		}
		if (boot_tick % gps_div == 0) {
			mav.sendHilGps(sensors.sampleGnss(cfg.utc_epoch_us + boot_time_us, dt_gps_s, truth), 0);
		}
		const bool do_mag = (boot_tick % mag_div == 0);
		const bool do_baro = (boot_tick % baro_div == 0);
		mav.sendHilSensor(sensors.sampleImuBaroMag(boot_time_us, truth, do_mag, do_baro), 0);
		if (boot_tick % fg_div == 0) {
			fg_sink.publish(boot_time_us, buildFgPacket(boot_time_us, truth));
		}

		// Generous 250 ms wall-clock settle window per bootstrap tick so heavy CPU load
		// does not shift which tick produces the first HIL_ACTUATOR_CONTROLS.
		if (mav.waitForActuatorControls(act, 250)) {
			lockstep_engaged = true;
			++boot_tick;
			break;
		}
	}

	if (!lockstep_engaged) {
		std::cerr << "ERROR: PX4 never engaged lockstep (no HIL_ACTUATOR_CONTROLS within "
			  << kMaxBootstrapTicks << " bootstrap ticks)\n";
		return 1;
	}

	std::cout << "[bridge] Lockstep engaged after " << boot_tick
		  << " bootstrap ticks (t=" << act.time_usec << " us); running deterministic loop...\n" << std::flush;

	const uint64_t max_steps = static_cast<uint64_t>(std::llround(cfg.duration_s * static_cast<double>(cfg.step_hz)));
	size_t next_event_idx = 0;
	bool rc_active = scenario.rc_enabled;
	std::array<uint16_t, 8> current_rc = scenario.initial_rc;

	uint64_t completed_steps = 0;
	bool was_airborne = false;
	uint64_t post_disarm_steps = 0;
	const uint64_t gust_start_step = static_cast<uint64_t>(std::max(0LL, std::llround(cfg.gust_at_s * cfg.step_hz)));
	const uint64_t gust_end_step = static_cast<uint64_t>(std::max(0LL, std::llround((cfg.gust_at_s + cfg.gust_dur_s) * cfg.step_hz)));
	bool gust_active = false;

	for (uint64_t step = 1; step <= max_steps && !g_stop; ++step) {
		const uint64_t sim_time_us = (boot_tick + step) * dt_us;

		// Deterministic gust pulse overlay on top of steady wind
		if (cfg.has_gust) {
			if (!gust_active && step >= gust_start_step && step < gust_end_step) {
				gust_active = true;
				fdm.SetPropertyValue("atmosphere/wind-north-fps", (cfg.wind_ned_mps[0] + cfg.gust_ned_mps[0]) * kMToFt);
				fdm.SetPropertyValue("atmosphere/wind-east-fps", (cfg.wind_ned_mps[1] + cfg.gust_ned_mps[1]) * kMToFt);
				fdm.SetPropertyValue("atmosphere/wind-down-fps", (cfg.wind_ned_mps[2] + cfg.gust_ned_mps[2]) * kMToFt);
			} else if (gust_active && step >= gust_end_step) {
				gust_active = false;
				fdm.SetPropertyValue("atmosphere/wind-north-fps", cfg.wind_ned_mps[0] * kMToFt);
				fdm.SetPropertyValue("atmosphere/wind-east-fps", cfg.wind_ned_mps[1] * kMToFt);
				fdm.SetPropertyValue("atmosphere/wind-down-fps", cfg.wind_ned_mps[2] * kMToFt);
			}
		}

		// 1. Dispatch exact-step scenario events
		while (next_event_idx < scenario.events.size() && scenario.events[next_event_idx].step <= step) {
			const auto &ev = scenario.events[next_event_idx++];
			switch (ev.type) {
			case x500sim::EventType::Arm:
				std::cout << "[bridge] step=" << step << " (" << (sim_time_us * 1e-6) << "s): ARM\n";
				mav.sendCommandLongUdp(MAV_CMD_COMPONENT_ARM_DISARM, 1.0f, ev.force ? 21196.0f : 0.0f);
				break;
			case x500sim::EventType::Disarm:
				std::cout << "[bridge] step=" << step << " (" << (sim_time_us * 1e-6) << "s): DISARM\n";
				mav.sendCommandLongUdp(MAV_CMD_COMPONENT_ARM_DISARM, 0.0f, ev.force ? 21196.0f : 0.0f);
				break;
			case x500sim::EventType::Takeoff:
				std::cout << "[bridge] step=" << step << " (" << (sim_time_us * 1e-6)
					  << "s): TAKEOFF +" << ev.altitude_m << "m\n";
				mav.sendCommandLongUdp(MAV_CMD_NAV_TAKEOFF, 0.0f, 0.0f, 0.0f, NAN, NAN, NAN,
						       static_cast<float>(home_alt_msl_m + ev.altitude_m));
				break;
			case x500sim::EventType::Land:
				std::cout << "[bridge] step=" << step << " (" << (sim_time_us * 1e-6) << "s): LAND\n";
				mav.sendCommandLongUdp(MAV_CMD_NAV_LAND);
				break;
			case x500sim::EventType::MissionStart:
				std::cout << "[bridge] step=" << step << " (" << (sim_time_us * 1e-6) << "s): MISSION_START\n";
				mav.sendCommandLongUdp(MAV_CMD_MISSION_START);
				break;
			case x500sim::EventType::SetMode:
				std::cout << "[bridge] step=" << step << " (" << (sim_time_us * 1e-6) << "s): SET_MODE "
					  << static_cast<int>(ev.custom_main_mode) << "/"
					  << static_cast<int>(ev.custom_sub_mode) << "\n";
				mav.sendCommandLongUdp(MAV_CMD_DO_SET_MODE,
						       static_cast<float>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
						       static_cast<float>(ev.custom_main_mode),
						       static_cast<float>(ev.custom_sub_mode));
				break;
			case x500sim::EventType::RcOverride:
				rc_active = true;
				current_rc = ev.rc_channels;
				break;
			case x500sim::EventType::SetWind:
				std::cout << "[bridge] step=" << step << " (" << (sim_time_us * 1e-6)
					  << "s): WIND NED=(" << ev.wind_ned_mps[0] << ", "
					  << ev.wind_ned_mps[1] << ", " << ev.wind_ned_mps[2] << ") m/s\n";
				fdm.SetPropertyValue("atmosphere/wind-north-fps", ev.wind_ned_mps[0] * kMToFt);
				fdm.SetPropertyValue("atmosphere/wind-east-fps", ev.wind_ned_mps[1] * kMToFt);
				fdm.SetPropertyValue("atmosphere/wind-down-fps", ev.wind_ned_mps[2] * kMToFt);
				break;
			}
		}

		// 2. Apply PX4 normalized motor commands [0, 1] into JSBSim
		for (int i = 0; i < 4; ++i) {
			const double cmd = act.armed ? std::clamp(static_cast<double>(act.controls[i]), 0.0, 1.0) : 0.0;
			fdm.SetPropertyValue("fcs/x500-motor-cmd-" + std::to_string(i), cmd);
		}

		// 3. Advance JSBSim by exact fixed substeps
		for (uint32_t s = 0; s < cfg.substeps; ++s) {
			if (!fdm.Run()) {
				std::cerr << "ERROR: JSBSim fdm.Run() returned false at step " << step << "\n";
				return 1;
			}
		}

		// 4. Read exact truth state
		truth = readTruth(fdm);

		// 5. Publish synchronized in-band RC, ground truth, GPS, and primary IMU/baro/mag
		if (rc_active && (step % rc_div == 0)) {
			if (!mav.sendRcChannelsInBand(static_cast<uint32_t>(sim_time_us / 1000ULL), current_rc)) {
				break;
			}
		}

		if (step % gt_div == 0) {
			if (!mav.sendHilStateQuaternion(sim_time_us, truth)) {
				break;
			}
		}

		if (step % gps_div == 0) {
			const auto gps = sensors.sampleGnss(cfg.utc_epoch_us + sim_time_us, dt_gps_s, truth);
			if (!mav.sendHilGps(gps, 0)) {
				break;
			}
		}

		const bool do_mag = (step % mag_div == 0);
		const bool do_baro = (step % baro_div == 0);
		const auto imu = sensors.sampleImuBaroMag(sim_time_us, truth, do_mag, do_baro);
		if (!mav.sendHilSensor(imu, 0)) {
			break;
		}

		// 6. Non-blocking FlightGear viewer emission (zero feedback into sim)
		if (step % fg_div == 0) {
			fg_sink.publish(sim_time_us, buildFgPacket(sim_time_us, truth));
		}

		// 7. Record bit-exact ground truth trace
		if (csv_out.is_open()) {
			csv_out << step << ',' << sim_time_us << ','
				<< truth.lat_deg << ',' << truth.lon_deg << ',' << truth.alt_msl_m << ',' << truth.alt_agl_m << ','
				<< truth.vn_mps << ',' << truth.ve_mps << ',' << truth.vd_mps << ','
				<< truth.phi_rad << ',' << truth.theta_rad << ',' << truth.psi_rad << ','
				<< truth.p_radps << ',' << truth.q_radps << ',' << truth.r_radps << ','
				<< truth.fx_mps2 << ',' << truth.fy_mps2 << ',' << truth.fz_mps2 << ','
				<< act.controls[0] << ',' << act.controls[1] << ',' << act.controls[2] << ',' << act.controls[3] << ','
				<< truth.motor_rpm[0] << ',' << truth.motor_rpm[1] << ',' << truth.motor_rpm[2] << ',' << truth.motor_rpm[3] << ','
				<< truth.battery_voltage_v << ',' << truth.battery_current_a << ',' << truth.battery_soc << ','
				<< (act.armed ? 1 : 0) << '\n';
		}

		// 8. Lockstep wait for PX4 actuator controls
		if (!mav.waitForActuatorControls(act, 10000)) {
			std::cerr << "[bridge] Lockstep wait ended early at step " << step << "\n";
			break;
		}
		completed_steps = step;

		if (truth.alt_agl_m > 2.0) {
			was_airborne = true;
		}
		if (cfg.stop_on_disarm && was_airborne && !act.armed) {
			if (++post_disarm_steps >= 2 * cfg.step_hz) {
				std::cout << "[bridge] Touchdown & disarm detected; ending cleanly at step "
					  << step << " (" << (sim_time_us * 1e-6) << "s).\n";
				completed_steps = max_steps;
				break;
			}
		} else {
			post_disarm_steps = 0;
		}
	}

	if (csv_out.is_open()) {
		csv_out.flush();
		csv_out.close();
	}
	fg_sink.close();
	mav.close();

	if (completed_steps < max_steps && !g_stop) {
		std::cerr << "[bridge] ERROR: Completed only " << completed_steps << " / " << max_steps << " steps.\n";
		return 2;
	}

	std::cout << "[bridge] Completed cleanly (" << completed_steps << " steps).\n";
	return 0;
}
