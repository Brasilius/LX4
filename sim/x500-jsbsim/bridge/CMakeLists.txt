cmake_minimum_required(VERSION 3.20)
project(px4_x500_jsbsim_bridge VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Strict IEEE-754 floating-point flags for cross-ISA (x86_64 <-> arm64) bit-exact determinism
add_compile_options(
	-O2
	-fno-fast-math
	-ffp-contract=off
	-fno-reciprocal-math
	-fno-builtin-sincos
	-Wall
	-Wextra
)

find_library(COREMATH_OVERRIDE_LIB
	NAMES coremath_override
	PATHS /usr/local/lib /usr/lib
)

set(PX4_BUILD_DIR "" CACHE PATH "Path to PX4-Autopilot build/px4_sitl_default directory (contains mavlink headers)")
set(JSBSIM_ROOT_DIR "/usr/local" CACHE PATH "JSBSim install prefix")

find_path(JSBSIM_INCLUDE_DIR
	NAMES FGFDMExec.h
	PATHS
		${JSBSIM_ROOT_DIR}/include/JSBSim
		/usr/local/include/JSBSim
		/usr/include/JSBSim
	REQUIRED
)

find_library(JSBSIM_LIBRARY
	NAMES JSBSim
	PATHS
		${JSBSIM_ROOT_DIR}/lib
		/usr/local/lib
		/usr/lib
	REQUIRED
)

find_package(nlohmann_json 3.2 REQUIRED)
find_package(Threads REQUIRED)

# Locate PX4 generated MAVLink v2 headers (auto-detect enclosing LX4 repo if PX4_BUILD_DIR is unset)
if(NOT PX4_BUILD_DIR AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../../build/px4_sitl_default/mavlink")
	set(PX4_BUILD_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../build/px4_sitl_default")
endif()
set(MAVLINK_INCLUDE_DIRS "")
if(PX4_BUILD_DIR)
	if(EXISTS "${PX4_BUILD_DIR}/mavlink/development/mavlink.h")
		list(APPEND MAVLINK_INCLUDE_DIRS
			"${PX4_BUILD_DIR}/mavlink"
			"${PX4_BUILD_DIR}/mavlink/development"
		)
	elseif(EXISTS "${PX4_BUILD_DIR}/mavlink/common/mavlink.h")
		list(APPEND MAVLINK_INCLUDE_DIRS
			"${PX4_BUILD_DIR}/mavlink"
			"${PX4_BUILD_DIR}/mavlink/common"
		)
	endif()
endif()

if(NOT MAVLINK_INCLUDE_DIRS)
	message(FATAL_ERROR
		"Could not find PX4 generated MAVLink headers. "
		"Build PX4 SITL first and pass -DPX4_BUILD_DIR=/path/to/LX4/build/px4_sitl_default"
	)
endif()

# Core library (testable independently of main)
add_library(bridge_core STATIC
	src/fg_net_fdm.cpp
	src/sensor_model.cpp
	src/scenario_driver.cpp
	src/mavlink_lockstep.cpp
)

target_include_directories(bridge_core PUBLIC
	${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_include_directories(bridge_core SYSTEM PUBLIC
	${JSBSIM_INCLUDE_DIR}
	${MAVLINK_INCLUDE_DIRS}
)

# Suppress benign packed-member warnings from upstream MAVLink C headers
target_compile_options(bridge_core PRIVATE -Wno-address-of-packed-member)

target_link_libraries(bridge_core PUBLIC
	${JSBSIM_LIBRARY}
	nlohmann_json::nlohmann_json
	Threads::Threads
)
if(COREMATH_OVERRIDE_LIB)
	message(STATUS "Linking bridge_core against CORE-MATH override: ${COREMATH_OVERRIDE_LIB}")
	target_link_libraries(bridge_core PUBLIC -Wl,--no-as-needed ${COREMATH_OVERRIDE_LIB})
endif()

add_executable(jsbsim_px4_bridge
	src/main.cpp
)
target_compile_options(jsbsim_px4_bridge PRIVATE -Wno-address-of-packed-member)
target_link_libraries(jsbsim_px4_bridge PRIVATE bridge_core)

add_executable(fg_replay
	src/fg_replay.cpp
	src/fg_net_fdm.cpp
)
target_include_directories(fg_replay PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)

enable_testing()
add_executable(bridge_unit_tests
	tests/test_bridge.cpp
)
target_compile_options(bridge_unit_tests PRIVATE -Wno-address-of-packed-member)
target_link_libraries(bridge_unit_tests PRIVATE bridge_core)
add_test(NAME bridge_unit_tests COMMAND bridge_unit_tests)
