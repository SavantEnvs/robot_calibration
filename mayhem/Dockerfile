# syntax=docker/dockerfile:1.7
#
# Commit-image Dockerfile, STANDALONE form. robot_calibration is a ROS 2 (jazzy) package: it links
# rclcpp, rosbag2, urdf, kdl_parser, geometric_shapes, cv_bridge and a dozen ROS message packages.
# ROS 2 jazzy binaries are published only for Ubuntu 24.04 (noble); Debian has no ROS 2 client
# libraries or message packages, so the project cannot build on ghcr.io/savantenvs/base (debian).
# This image therefore starts from the official ros:jazzy-ros-base image (pinned by digest) and
# replicates the base contract (SPEC §6.1) itself: the mayhem/agent/sandbox identities, clang with
# version-matched libFuzzer/ASan/UBSan runtimes, the build-contract ENV and
# /opt/mayhem/StandaloneFuzzTargetMain.c.
#
# Build (from the repo root):
#   DOCKER_BUILDKIT=1 docker build -f mayhem/Dockerfile --build-arg COMMIT=$(git rev-parse HEAD) -t t .
FROM ros:jazzy-ros-base@sha256:72ddfbf080e5aa3f12270626523dbfd8f38a2becb494ef19d40850196bf33adb

ARG COMMIT
ARG REPO_URL
# SOURCE_DATE_EPOCH stays an ARG (never ENV: an empty value breaks clang). Ubuntu/ROS apt has no
# snapshot service equivalent to snapshot.debian.org, so the base digest is the time anchor here.
ARG SOURCE_DATE_EPOCH
ARG SANITIZER_FLAGS
ARG COVERAGE_FLAGS=
ARG MAYHEM_JOBS=

USER root
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# Toolchain (clang 18 + its libFuzzer/sanitizer runtimes) and every build dependency of the two
# packages (what `rosdep install --from-paths . --ignore-src` resolves for jazzy), installed at image
# time so mayhem/build.sh never needs the network.
RUN apt-get update && apt-get install -yq --no-install-recommends \
        clang-18 libclang-rt-18-dev llvm-18 lld-18 \
        libboost-filesystem-dev libtinyxml2-dev libyaml-cpp-dev \
        libceres-dev libgflags-dev libsuitesparse-dev libprotobuf-dev protobuf-compiler libprotoc-dev \
        ros-jazzy-camera-calibration-parsers ros-jazzy-control-msgs ros-jazzy-cv-bridge \
        ros-jazzy-geometric-shapes ros-jazzy-moveit-msgs ros-jazzy-nav-msgs ros-jazzy-pluginlib \
        ros-jazzy-rclcpp-action ros-jazzy-rosbag2-cpp ros-jazzy-tf2-geometry-msgs ros-jazzy-tf2-ros \
        ros-jazzy-urdf ros-jazzy-kdl-parser ros-jazzy-visualization-msgs ros-jazzy-sensor-msgs \
        ros-jazzy-ament-cmake-gtest ros-jazzy-rosidl-default-generators \
 && for t in clang llvm-symbolizer llvm-ar llvm-nm llvm-ranlib llvm-profdata llvm-cov; do \
        ln -sf "/usr/bin/$t-18" "/usr/local/bin/$t"; done \
 && ln -sf /usr/bin/clang++-18 /usr/local/bin/clang++ \
 && rm -rf /var/lib/apt/lists/*

# ROS libraries live in /opt/ros/jazzy/lib and carry no RUNPATH; register them with the loader so the
# fuzz targets run without sourcing setup.bash (Mayhem executes them directly).
RUN echo /opt/ros/jazzy/lib > /etc/ld.so.conf.d/ros-jazzy.conf \
 && echo /opt/ros/jazzy/lib/x86_64-linux-gnu >> /etc/ld.so.conf.d/ros-jazzy.conf && ldconfig

# Identities (SPEC §4). The ros image ships an `ubuntu` user at 1000: it becomes `agent`.
RUN usermod -l agent -d /home/agent -m ubuntu && groupmod -n agent ubuntu \
 && groupadd -g 2000 mayhem && useradd -m -u 2000 -g 2000 -s /bin/bash mayhem \
 && groupadd -g 10000 sandbox && useradd -u 10000 -g 10000 -s /usr/sbin/nologin -M sandbox \
 && mkdir -p /mayhem /opt/mayhem /opt/toolchains && chown 2000:2000 /mayhem
COPY --chown=0:0 mayhem/StandaloneFuzzTargetMain.c /opt/mayhem/StandaloneFuzzTargetMain.c

ENV CC=clang CXX=clang++ \
    LIB_FUZZING_ENGINE=-fsanitize=fuzzer \
    STANDALONE_FUZZ_MAIN=/opt/mayhem/StandaloneFuzzTargetMain.c \
    SANITIZER_FLAGS="-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer -g" \
    SRC=/mayhem \
    ROS_DISTRO=jazzy \
    AMENT_PREFIX_PATH=/opt/ros/jazzy \
    CMAKE_PREFIX_PATH=/opt/ros/jazzy \
    PYTHONPATH=/opt/ros/jazzy/lib/python3.12/site-packages

# The full repo (incl. .git) lands in /mayhem as `mayhem`; build.sh builds in place.
USER mayhem
WORKDIR /mayhem
COPY --chown=2000:2000 . /mayhem
RUN bash mayhem/build.sh
RUN if [ -f mayhem/test.sh ]; then bash mayhem/test.sh; else echo "no mayhem/test.sh"; fi

LABEL org.opencontainers.image.source="${REPO_URL}" \
      org.opencontainers.image.revision="${COMMIT}" \
      rlenv.tier="commit" \
      rlenv.source_date_epoch="${SOURCE_DATE_EPOCH}" \
      rlenv.user="mayhem"

USER mayhem
WORKDIR /mayhem
