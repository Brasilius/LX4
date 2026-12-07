#!/usr/bin/env bash
set -euo pipefail

# Build PX4 SITL (px4_sitl_default) + Holybro X500 JSBSim C++ bridge + unit tests.
# Intended to be run inside the Ubuntu 22.04 Docker container:
#   ./sim/x500-jsbsim/scripts/dev_container.sh exec -- ./scripts/build_all.sh

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
PX4_DIR="${PX4_DIR:-$(cd "${SIM_DIR}/../.." && pwd)}"
JOBS="${JOBS:-$(nproc)}"

echo "[build_all] LX4 / PX4_DIR = ${PX4_DIR}"
echo "[build_all] SIM_DIR       = ${SIM_DIR}"

# Check that critical PX4 submodules are initialized (e.g. mavlink, libevents, gps)
if [[ ! -f "${PX4_DIR}/src/modules/mavlink/mavlink/CMakeLists.txt" ]] && \
   [[ ! -d "${PX4_DIR}/src/modules/mavlink/mavlink/message_definitions" ]]; then
	echo "[build_all] Initializing PX4 git submodules..."
	git -C "${PX4_DIR}" submodule update --init --recursive
fi

# Clear stale CMakeCache if the checkout was previously built at a different path (e.g. host vs container)
# or before libcoremath_override.so was installed in the container image.
PX4_CACHE="${PX4_DIR}/build/px4_sitl_default/CMakeCache.txt"
if [[ -f "${PX4_CACHE}" ]]; then
	if ! grep -q "CMAKE_HOME_DIRECTORY:INTERNAL=${PX4_DIR}$" "${PX4_CACHE}" || \
	   { [[ -f /usr/local/lib/libcoremath_override.so ]] && ! grep -q "COREMATH_OVERRIDE_LIB:FILEPATH=/usr/local/lib/libcoremath_override.so" "${PX4_CACHE}"; }; then
		echo "[build_all] Detected stale CMakeCache; cleaning build/px4_sitl_default..."
		rm -rf "${PX4_DIR}/build/px4_sitl_default"
	fi
fi

echo "[build_all] 1/3 Building PX4 SITL (px4_sitl_default)..."
make -C "${PX4_DIR}" px4_sitl_default

echo "[build_all] 2/3 Configuring & building Holybro X500 JSBSim bridge..."
cmake -S "${SIM_DIR}/bridge" -B "${SIM_DIR}/build" -G Ninja \
	-DPX4_BUILD_DIR="${PX4_DIR}/build/px4_sitl_default"
cmake --build "${SIM_DIR}/build" --parallel "${JOBS}"

echo "[build_all] 3/3 Running bridge unit tests..."
ctest --test-dir "${SIM_DIR}/build" --output-on-failure

echo "[build_all] Build complete!"
echo "  PX4 SITL binary: ${PX4_DIR}/build/px4_sitl_default/bin/px4"
echo "  JSBSim bridge:   ${SIM_DIR}/build/jsbsim_px4_bridge"
echo "  FG replay tool:  ${SIM_DIR}/build/fg_replay"
