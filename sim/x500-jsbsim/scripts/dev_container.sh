#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_DIR_HOST="$(cd "${SCRIPT_DIR}/.." && pwd)"
LX4_ROOT_HOST="${PX4_AUTOPILOT_DIR:-$(cd "${SIM_DIR_HOST}/../.." && pwd)}"
IMAGE_NAME="${IMAGE_NAME:-lx4-x500-jsbsim:ubuntu22.04}"

# Auto-detect container engine (docker or podman)
if [[ -n "${CONTAINER_ENGINE:-}" ]]; then
	ENGINE="${CONTAINER_ENGINE}"
elif command -v docker >/dev/null 2>&1 && docker info >/dev/null 2>&1; then
	ENGINE="docker"
elif command -v podman >/dev/null 2>&1; then
	ENGINE="podman"
else
	echo "ERROR: Neither working docker nor podman found." >&2
	exit 1
fi

usage() {
	cat <<EOF
Usage: $(basename "$0") <build|setup|shell|exec> [--gui] [-- <cmd...>]

Commands:
  build                 Build the Ubuntu 22.04 SITL image (${IMAGE_NAME})
  setup                 Build the Docker image + compile PX4 SITL & JSBSim bridge + run unit tests
  shell [--gui]         Start an interactive bash shell inside the container
  exec [--gui] -- CMD   Run a non-interactive command inside the container

Environment:
  PX4_AUTOPILOT_DIR     Path to LX4 / PX4-Autopilot root (default: ${LX4_ROOT_HOST})
  CONTAINER_ENGINE      Force 'docker' or 'podman' (auto-detected: ${ENGINE})
  IMAGE_NAME            Container image tag (default: ${IMAGE_NAME})
  JSBSIM_VERSION        JSBSim git tag (default: v1.2.1)
EOF
}

if [[ $# -lt 1 ]]; then
	usage
	exit 1
fi

CMD="$1"
shift

GUI=0
EXEC_ARGS=()
while [[ $# -gt 0 ]]; do
	case "$1" in
		--gui)
			GUI=1
			shift
			;;
		--)
			shift
			EXEC_ARGS=("$@")
			break
			;;
		-h|--help)
			usage
			exit 0
			;;
		*)
			EXEC_ARGS+=("$1")
			shift
			;;
	esac
done

build_image() {
	"${ENGINE}" build \
		--build-arg "JSBSIM_VERSION=${JSBSIM_VERSION:-v1.2.1}" \
		-t "${IMAGE_NAME}" \
		-f "${SIM_DIR_HOST}/docker/Dockerfile" \
		"${SIM_DIR_HOST}/docker"
}

run_in_container() {
	local interactive="$1"
	shift
	local RUN_FLAGS=()

	if [[ "${ENGINE}" == "docker" ]]; then
		RUN_FLAGS=(
			--rm
			--network=host
			--user "$(id -u):$(id -g)"
			-v "${LX4_ROOT_HOST}:/workspace/LX4"
			-e "HOME=/tmp"
			-e "PX4_DIR=/workspace/LX4"
			-e "SIM_DIR=/workspace/LX4/sim/x500-jsbsim"
			-w /workspace/LX4/sim/x500-jsbsim
		)
	else
		RUN_FLAGS=(
			--rm
			--network=host
			--userns=keep-id
			-v "${LX4_ROOT_HOST}:/workspace/LX4:Z"
			-e "HOME=/tmp"
			-e "PX4_DIR=/workspace/LX4"
			-e "SIM_DIR=/workspace/LX4/sim/x500-jsbsim"
			-w /workspace/LX4/sim/x500-jsbsim
		)
	fi

	if [[ "${GUI}" -eq 1 ]]; then
		if [[ -n "${DISPLAY:-}" ]]; then
			RUN_FLAGS+=(
				-e "DISPLAY=${DISPLAY}"
				-e "QT_X11_NO_MITSHM=1"
			)
			if [[ -d /tmp/.X11-unix ]]; then
				RUN_FLAGS+=(-v /tmp/.X11-unix:/tmp/.X11-unix:rw)
			fi
		fi
		if [[ -d /dev/dri ]]; then
			RUN_FLAGS+=(--device /dev/dri:/dev/dri)
		fi
	fi

	if [[ "${interactive}" == "1" ]]; then
		exec "${ENGINE}" run -it "${RUN_FLAGS[@]}" "${IMAGE_NAME}" "$@"
	else
		"${ENGINE}" run "${RUN_FLAGS[@]}" "${IMAGE_NAME}" "$@"
	fi
}

case "${CMD}" in
	build)
		build_image
		;;
	setup)
		build_image
		run_in_container 0 ./scripts/build_all.sh
		;;
	shell)
		run_in_container 1 /bin/bash
		;;
	exec)
		run_in_container 0 "${EXEC_ARGS[@]}"
		;;
	*)
		usage
		exit 1
		;;
esac
