#!/usr/bin/env bash
#
# mayhem/test.sh — RUN this repo's OWN functional test suite (already built by mayhem/build.sh).
# exit 0 = pass. EDIT per repo. PATCH-grade oracle: after an agent patches the source, the grader
# rebuilds (build.sh) then runs this. DELETE this file if the repo has no meaningful tests.
#
# IMPORTANT:
#  * Must assert BEHAVIOR/OUTPUT, not just exit status. The oracle has to check asserted values /
#    golden-output diffs / known-answer results — so a PATCH that "fixes" a bug by making the program
#    exit(0) (or any no-op) FAILS here. Running inputs and checking only "exit 0 / didn't crash" is
#    NOT a functional test (it's trivially reward-hackable) — use the project's real assertion suite.
#  * Do NOT build here — mayhem/build.sh already compiled the test suite (with the project's normal
#    flags). This script only RUNS the pre-built tests and reports counts. If the test runner is
#    missing, that's a build.sh bug — fail loudly rather than silently rebuilding.
#  * REQUIRED OUTPUT — a CTRF (https://ctrf.io) summary so Mayhem/the PATCH grader reads the counts:
#      - writes a CTRF JSON report to ${CTRF_REPORT:-$SRC/ctrf-report.json}, and
#      - prints a one-line `CTRF {...}` marker to stdout (same JSON, compact).
#    Only `results.summary` (with tests/passed/failed/pending/skipped/other) is required.
#    Use the emit_ctrf helper below; it computes tests = passed+failed+skipped and sets the exit
#    code (0 iff failed==0). Map your framework's output to passed/failed/skipped.
set -uo pipefail
[ -n "${SOURCE_DATE_EPOCH:-}" ] || unset SOURCE_DATE_EPOCH
: "${MAYHEM_JOBS:=$(nproc)}"   # build parallelism; env-overridable, falls back to nproc (use -j"$MAYHEM_JOBS")
cd "$SRC"

# emit_ctrf <tool> <passed> <failed> [skipped] [pending] [other]
# Writes a CTRF report (file + stdout `CTRF {...}` marker) and returns non-zero iff failed>0.
emit_ctrf() {
  local tool="$1" passed="$2" failed="$3" skipped="${4:-0}" pending="${5:-0}" other="${6:-0}"
  local tests=$(( passed + failed + skipped + pending + other ))
  cat > "${CTRF_REPORT:-$SRC/ctrf-report.json}" <<JSON
{
  "results": {
    "tool": { "name": "$tool" },
    "summary": {
      "tests": $tests,
      "passed": $passed,
      "failed": $failed,
      "pending": $pending,
      "skipped": $skipped,
      "other": $other
    }
  }
}
JSON
  printf 'CTRF {"results":{"tool":{"name":"%s"},"summary":{"tests":%d,"passed":%d,"failed":%d,"pending":%d,"skipped":%d,"other":%d}}}\n' \
    "$tool" "$tests" "$passed" "$failed" "$pending" "$skipped" "$other"
  [ "$failed" -eq 0 ]
}

# Runs all ten gtest binaries of upstream's suite (robot_calibration/test/CMakeLists.txt), built by
# build.sh with normal flags into mayhem/out/test: 14 test cases.
#  * Four are plain ament_add_gtest tests (offsets, chain model, poses-from-yaml, rotation).
#  * Six are ament_add_gtest_executable binaries that upstream's *_launch.py scripts start as a local
#    ROS node with test/<name>.yaml as its parameters. We start them the same way, without launch:
#    `<bin> --ros-args -r __node:=<name> --params-file test/<name>.yaml`. camera_info_tests and
#    feature_finder_loader_tests also need upstream's test/camera_info_publisher.py running as
#    /camera_info_publisher (with the same parameters the launch files give it). DDS discovery is kept
#    on localhost, so this works with no network.
OUT="$SRC/mayhem/out"
BIN="$OUT/test/build/robot_calibration/test"
TESTDIR="$SRC/robot_calibration/test"
XML="$(mktemp -d)"
set +u
. /opt/ros/jazzy/setup.bash
. "$OUT/msgs/install/local_setup.bash"
. "$OUT/test/install/local_setup.bash"
set -u
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_LOG_DIR="$XML/roslog"
passed=0; failed=0; skipped=0
PUB_PID=

start_publisher() {  # start_publisher <ros args...>
  python3 "$TESTDIR/camera_info_publisher.py" --ros-args -r __node:=camera_info_publisher "$@" \
    >"$XML/publisher.log" 2>&1 &
  PUB_PID=$!
}
stop_publisher() {
  if [ -n "$PUB_PID" ]; then kill "$PUB_PID" 2>/dev/null; wait "$PUB_PID" 2>/dev/null; PUB_PID=; fi
}
trap stop_publisher EXIT

# run_gtest <name> [args after the gtest flags...]
run_gtest() {
  local t="$1"; shift
  if [ ! -x "$BIN/$t" ]; then
    echo "missing test binary $BIN/$t (build.sh should have built it)" >&2
    failed=$((failed + 1)); return
  fi
  local pre="${LD_PRELOAD:-}"  # append to, never replace, an inherited LD_PRELOAD
  if [ -n "${RUN_PRELOAD:-}" ]; then pre="${pre:+$pre:}$RUN_PRELOAD"; fi
  (cd "$TESTDIR" && LD_PRELOAD="$pre" "$BIN/$t" --gtest_output="xml:$XML/$t.xml" "$@") || true
  if [ ! -s "$XML/$t.xml" ]; then
    echo "$t produced no result file" >&2
    failed=$((failed + 1)); return
  fi
  local n f s
  read -r n f s < <(python3 - "$XML/$t.xml" <<'PY'
import sys, xml.etree.ElementTree as ET
r = ET.parse(sys.argv[1]).getroot()
cases = r.findall('.//testcase')
fail = sum(1 for c in cases if c.find('failure') is not None or c.find('error') is not None)
skip = sum(1 for c in cases if c.find('skipped') is not None or c.get('status') == 'notrun')
print(len(cases), fail, skip)
PY
)
  if [ "${n:-0}" -eq 0 ]; then failed=$((failed + 1)); return; fi
  echo "$t: $n cases, $f failed, $s skipped"
  passed=$((passed + n - f - s)); failed=$((failed + f)); skipped=$((skipped + s))
}

for t in optimization_offsets_tests chain_model_tests poses_from_yaml_tests rotation_tests; do
  run_gtest "$t"
done
for t in chain_manager_tests error_block_tests error_block_tests2 optimization_param_tests; do
  run_gtest "$t" --ros-args -r __node:="$t" --params-file "$TESTDIR/$t.yaml"
done
# camera_info_tests_launch.py: publisher with z_offset_mm=2, z_scaling=1.1; the test node's
# test_manager.camera_driver points at it.
start_publisher -p z_offset_mm:=2 -p z_scaling:=1.1
run_gtest camera_info_tests --ros-args -r __node:=camera_info_tests \
  -p test_manager.camera_driver:=/camera_info_publisher
stop_publisher
# feature_finder_loader_tests_launch.py: publisher with default parameters.
# The test's rclcpp::Node outlives its FeatureFinderLoader, so pluginlib dlclose()s the finder plugin
# library while the node still holds callback groups its finders created, and ~Node segfaults after
# both assertions have passed (an upstream test-order bug; it crashes the same way under launch).
# Preloading the plugin library keeps it mapped until exit; the test still loads all three finders
# through pluginlib.
start_publisher
RUN_PRELOAD="$OUT/test/install/robot_calibration/lib/librobot_calibration_feature_finders.so" \
run_gtest feature_finder_loader_tests --ros-args -r __node:=feature_finder_loader_tests \
  --params-file "$TESTDIR/feature_finder_loader_tests.yaml"
stop_publisher
rm -rf "$XML"
emit_ctrf "gtest" "$passed" "$failed" "$skipped"
