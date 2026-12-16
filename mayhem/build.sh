#!/usr/bin/env bash
# mayhem/build.sh — build robot_calibration's fuzz harnesses and its gtest suite.
#
# Runs in the commit image (mayhem/Dockerfile, ROS 2 jazzy) as `mayhem` in /mayhem. Every dependency is
# installed in the image, so this is offline and re-runnable. All outputs go under mayhem/out/
# (gitignored by mayhem/.gitignore):
#   out/msgs   robot_calibration_msgs (generated message code; normal flags, shared by both builds)
#   out/test   robot_calibration with the project's normal flags + BUILD_TESTING=ON (for test.sh)
#   out/fuzz   robot_calibration with $SANITIZER_FLAGS + SanCov + $DEBUG_FLAGS, then the harnesses
#   out/bin    the fuzz targets and their -standalone reproducers
set -euo pipefail
[ -n "${SOURCE_DATE_EPOCH:-}" ] || unset SOURCE_DATE_EPOCH
: "${SANITIZER_FLAGS=-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer}"
: "${DEBUG_FLAGS:=-g -gdwarf-3}"
: "${CC:=clang}" ; : "${CXX:=clang++}" ; : "${LIB_FUZZING_ENGINE:=-fsanitize=fuzzer}"
: "${STANDALONE_FUZZ_MAIN:=/opt/mayhem/StandaloneFuzzTargetMain.c}"
: "${MAYHEM_JOBS:=$(nproc)}"
: "${COVERAGE_FLAGS=}"
export CC CXX MAYHEM_JOBS
export MAKEFLAGS="-j${MAYHEM_JOBS}"

cd "${SRC:-/mayhem}"
OUT="$PWD/mayhem/out"
mkdir -p "$OUT/bin"

# ROS setup scripts reference unset variables.
set +u
# shellcheck disable=SC1091
. /opt/ros/jazzy/setup.bash
set -u

colcon_build() {  # colcon_build <name> <colcon args...>
  local name="$1"; shift
  colcon --log-base "$OUT/log" build --base-paths "$PWD" \
    --build-base "$OUT/$name/build" --install-base "$OUT/$name/install" \
    --parallel-workers 1 --event-handlers console_direct- "$@"
}

# 1) Messages (normal flags).
colcon_build msgs --packages-select robot_calibration_msgs --cmake-args -DBUILD_TESTING=OFF
set +u; . "$OUT/msgs/install/setup.bash"; set -u

# 2) Test build: the project's normal flags, with its gtest suite.
colcon_build test --packages-select robot_calibration \
  --cmake-args -DBUILD_TESTING=ON "-DCMAKE_CXX_FLAGS=${COVERAGE_FLAGS}" "-DCMAKE_C_FLAGS=${COVERAGE_FLAGS}"

# 3) Fuzz build: the library itself instrumented (sanitizers + SanCov edges + DWARF 3).
FUZZ_FLAGS="-O1 ${SANITIZER_FLAGS} -fsanitize=fuzzer-no-link ${DEBUG_FLAGS}"
colcon_build fuzz --packages-select robot_calibration \
  --cmake-args -DBUILD_TESTING=OFF "-DCMAKE_CXX_FLAGS=${FUZZ_FLAGS}" "-DCMAKE_C_FLAGS=${FUZZ_FLAGS}"

# 4) Harnesses, linked against the sanitized library. -Wl,--disable-new-dtags makes the RPATH apply to
#    the library's own dependencies too, so the targets run without sourcing a setup script.
HARNESS_FLAGS="-O1 ${SANITIZER_FLAGS} ${DEBUG_FLAGS}"
cmake -S mayhem/fuzz -B "$OUT/harness" \
  -DCMAKE_PREFIX_PATH="$OUT/fuzz/install/robot_calibration;$OUT/msgs/install/robot_calibration_msgs;/opt/ros/jazzy" \
  "-DCMAKE_CXX_FLAGS=${HARNESS_FLAGS}" "-DCMAKE_C_FLAGS=${HARNESS_FLAGS}" \
  "-DCMAKE_EXE_LINKER_FLAGS=${SANITIZER_FLAGS} -Wl,--disable-new-dtags" \
  "-DLSAN_OFF=$PWD/mayhem/lsan_off.cc" "-DFUZZ_ENGINE=${LIB_FUZZING_ENGINE}" "-DSTANDALONE_MAIN=${STANDALONE_FUZZ_MAIN}" \
  -DCMAKE_BUILD_RPATH="$OUT/fuzz/install/robot_calibration/lib;$OUT/msgs/install/robot_calibration_msgs/lib;/opt/ros/jazzy/lib;/opt/ros/jazzy/lib/x86_64-linux-gnu"
cmake --build "$OUT/harness" -j"$MAYHEM_JOBS"

for h in fuzz_update_urdf fuzz_poses_from_yaml fuzz_optimize; do
  cp -f "$OUT/harness/$h" "$OUT/harness/$h-standalone" "$OUT/bin/"
done
ls -la "$OUT/bin"
