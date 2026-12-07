#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
PX4_DIR="${PX4_DIR:-$(cd "${REPO_DIR}/../.." && pwd)}"
PX4_BUILD="${PX4_BUILD:-${PX4_DIR}/build/px4_sitl_default}"
BRIDGE_BIN="${BRIDGE_BIN:-${REPO_DIR}/build/jsbsim_px4_bridge}"

SCENARIO="${REPO_DIR}/scenarios/hover_30s.json"
INIT_FILE="init_flat.xml"
DATAMAN_FILE=""
OUTPUT_DIR=""
SEED=42
NOISE="on"
GUI=0
FG_UDP=1
DURATION=""
UTC_EPOCH_US="1767225600000000"
INSTANCE=0
TCP_PORT=""
FG_PORT=5550
PIN_CORE=""
EXTRA_BRIDGE_ARGS=()

usage() {
	cat <<EOF
Usage: $(basename "$0") [options]
  --scenario FILE       Scenario JSON path (default: scenarios/hover_30s.json)
  --output-dir DIR      Directory for ULog, CSV trace, and .fgfdm (default: temp dir)
  --seed UINT64         Master PRNG seed (default: 42)
  --noise on|off        Sensor noise toggle (default: on)
  --duration SEC        Override scenario duration in seconds
  --headless            Do not launch FlightGear GUI (default)
  --gui                 Launch FlightGear passive viewer (--fdm=null)
  --no-fg-udp           Disable FlightGear UDP packets entirely
  --pin-core CORE       Optional CPU core pin via taskset (e.g. 0)
  --tcp-port PORT       PX4 SimulatorMavlink TCP port (default: 4560)
  --fg-port PORT        FlightGear native-fdm UDP port (default: 5550)
EOF
}

while [[ $# -gt 0 ]]; do
	case "$1" in
		--scenario) SCENARIO="$2"; shift 2 ;;
		--init) INIT_FILE="$2"; shift 2 ;;
		--dataman) DATAMAN_FILE="$2"; shift 2 ;;
		--output-dir) OUTPUT_DIR="$2"; shift 2 ;;
		--seed) SEED="$2"; shift 2 ;;
		--noise) NOISE="$2"; shift 2 ;;
		--duration) DURATION="$2"; shift 2 ;;
		--headless) GUI=0; shift ;;
		--gui) GUI=1; FG_UDP=1; shift ;;
		--no-fg-udp) FG_UDP=0; shift ;;
		--pin-core) PIN_CORE="$2"; shift 2 ;;
		--instance) INSTANCE="$2"; shift 2 ;;
		--tcp-port) TCP_PORT="$2"; shift 2 ;;
		--fg-port) FG_PORT="$2"; shift 2 ;;
		--) shift; EXTRA_BRIDGE_ARGS+=("$@"); break ;;
		-h|--help) usage; exit 0 ;;
		*) echo "Unknown option: $1" >&2; usage; exit 1 ;;
	esac
done

if [[ -z "${TCP_PORT}" ]]; then
	TCP_PORT=$((4560 + INSTANCE))
fi

if [[ ! -x "${PX4_BUILD}/bin/px4" ]]; then
	echo "ERROR: PX4 SITL binary not found at ${PX4_BUILD}/bin/px4" >&2
	exit 1
fi
if [[ ! -x "${BRIDGE_BIN}" ]]; then
	echo "ERROR: Bridge binary not found at ${BRIDGE_BIN}" >&2
	exit 1
fi

if [[ -z "${OUTPUT_DIR}" ]]; then
	OUTPUT_DIR="$(mktemp -d /tmp/x500_sim_out.XXXXXX)"
else
	mkdir -p "${OUTPUT_DIR}"
	OUTPUT_DIR="$(cd "${OUTPUT_DIR}" && pwd)"
fi

# Fresh ephemeral rootfs for every run so parameters.bson / dataman / logs never leak across runs
ROOTFS_DIR="$(mktemp -d /tmp/x500_px4_rootfs.XXXXXX)"
if [[ -n "${DATAMAN_FILE}" ]]; then
	mkdir -p "${ROOTFS_DIR}/fs"
	cp "${DATAMAN_FILE}" "${ROOTFS_DIR}/fs/dataman"
fi
FG_PID=""
PX4_PID=""

cleanup() {
	set +e
	if [[ -n "${PX4_PID}" ]] && kill -0 "${PX4_PID}" 2>/dev/null; then
		kill -TERM "${PX4_PID}" 2>/dev/null
		wait "${PX4_PID}" 2>/dev/null || true
	fi
	if [[ -n "${FG_PID}" ]] && kill -0 "${FG_PID}" 2>/dev/null; then
		kill -TERM "${FG_PID}" 2>/dev/null
		wait "${FG_PID}" 2>/dev/null || true
	fi
	# Preserve generated ULog(s) cleanly before removing ephemeral rootfs
	find "${ROOTFS_DIR}" -name '*.ulg' -exec cp {} "${OUTPUT_DIR}/flight.ulg" \; 2>/dev/null || true
	rm -rf "${ROOTFS_DIR}"
}
trap cleanup EXIT

# Optional FlightGear passive viewer (strictly decoupled --fdm=null)
if [[ "${GUI}" -eq 1 ]]; then
	FG_BINARY="${FG_BINARY:-fgfs}"
	if ! command -v "${FG_BINARY}" >/dev/null 2>&1; then
		echo "ERROR: FlightGear binary '${FG_BINARY}' not found in PATH" >&2
		exit 1
	fi
	"${FG_BINARY}" \
		--fdm=null \
		--native-fdm="socket,in,60,,${FG_PORT},udp" \
		--fg-aircraft="${REPO_DIR}/models" \
		--aircraft=holybro_x500 \
		--airport=LSZH \
		--disable-hud \
		--disable-ai-models \
		--disable-real-weather-fetch \
		--disable-terrasync \
		> "${OUTPUT_DIR}/fgfs.log" 2>&1 &
	FG_PID=$!
fi

BRIDGE_ARGS=(
	--model-dir "${REPO_DIR}/models"
	--aircraft holybro_x500
	--init "${INIT_FILE}"
	--scenario "${SCENARIO}"
	--seed "${SEED}"
	--noise "${NOISE}"
	--tcp-port "${TCP_PORT}"
	--fg-port "${FG_PORT}"
	--utc-epoch-us "${UTC_EPOCH_US}"
	--trace-csv "${OUTPUT_DIR}/state_trace.csv"
	--record-fg "${OUTPUT_DIR}/fg_trace.fgfdm"
)
if [[ -n "${DURATION}" ]]; then
	BRIDGE_ARGS+=(--duration "${DURATION}")
fi
if [[ "${FG_UDP}" -eq 0 ]]; then
	BRIDGE_ARGS+=(--no-fg-udp)
fi
if [[ "${#EXTRA_BRIDGE_ARGS[@]}" -gt 0 ]]; then
	BRIDGE_ARGS+=("${EXTRA_BRIDGE_ARGS[@]}")
fi

# Preload correctly-rounded CORE-MATH libm override when installed so libstdc++ / JSBSim / PX4
# all execute bit-identical transcendentals across x86_64 and arm64.
COREMATH_SO="/usr/local/lib/libcoremath_override.so"
if [[ -f "${COREMATH_SO}" ]]; then
	export LD_PRELOAD="${COREMATH_SO}${LD_PRELOAD:+:${LD_PRELOAD}}"
fi

# Start JSBSim bridge first so TCP 4560 is listening before PX4 connects
"${BRIDGE_BIN}" "${BRIDGE_ARGS[@]}" > "${OUTPUT_DIR}/bridge.log" 2>&1 &
BRIDGE_PID=$!

# Wait briefly for bridge TCP socket to bind
sleep 0.2

# Launch PX4 SITL in deterministic mode with ephemeral rootfs
export PX4_SIM_DETERMINISTIC=1
export PX4_SIM_UTC_EPOCH_US="${UTC_EPOCH_US}"
export PX4_SIM_MODEL="jsbsim_x500"
export PX4_ROS2_MIDDLEWARE="none"

pushd "${ROOTFS_DIR}" >/dev/null
PX4_CMD=("${PX4_BUILD}/bin/px4" -i "${INSTANCE}" -d "${PX4_BUILD}/etc")
if [[ -n "${PIN_CORE}" ]]; then
	PX4_CMD=(taskset -c "${PIN_CORE}" "${PX4_CMD[@]}")
fi
"${PX4_CMD[@]}" > "${OUTPUT_DIR}/px4.log" 2>&1 &
PX4_PID=$!
popd >/dev/null

# Wait for the bridge to finish all deterministic steps
wait "${BRIDGE_PID}"
BRIDGE_RC=$?

# Bridge closed TCP cleanly; PX4 SimulatorMavlink initiates graceful shutdown & ULog flush.
# Wait for PX4 to exit cleanly before falling back to SIGINT.
for _ in $(seq 1 50); do
	kill -0 "${PX4_PID}" 2>/dev/null || break
	sleep 0.1
done
if kill -0 "${PX4_PID}" 2>/dev/null; then
	kill -INT "${PX4_PID}" 2>/dev/null || true
	for _ in $(seq 1 30); do
		kill -0 "${PX4_PID}" 2>/dev/null || break
		sleep 0.1
	done
fi

echo "Run complete (rc=${BRIDGE_RC}). Artifacts saved to: ${OUTPUT_DIR}"
exit "${BRIDGE_RC}"
