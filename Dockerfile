# Headless, reproducible build of "Resource-Aware Collaborative Monte Carlo
# Localization with Distribution Compression" (Zimmerman, Giusti, Guzzi, IROS 2024).
#
# The upstream HumbleDockerfile is kept untouched; this file is a pinned,
# CPU-only variant (mlpack 4.3.0 instead of git HEAD, goodpoints 0.2.5,
# robomaster_msgs fetched at a fixed commit) that also builds the ncore unit
# tests and a headless demo.
#
# Build:
#   docker build -t osrr/cmcl:demo .
# Run the demo (ncore unit tests + compression benchmark + two-robot
# collaborative MCL simulation on the bundled Env maps, all algorithms):
#   docker run --rm osrr/cmcl:demo
# Options (environment variables):
#   CMCL_ENV=Env1|Env2|Env3   map for the simulation (default Env3)
#   CMCL_RUNS=<n>             random seeds per algorithm (default 3)
#   CMCL_OUT=<dir>            where CSV/log outputs go (default: a temp dir)
#   CMCL_STEPS=<n>            simulation steps (default 300), CMCL_PARTICLES (2000)
#   CMCL_BENCH=1              also run ncore BenchmarkClustering (slow, 10k particles)
# Shell with ROS 2 Humble + the built cmcl_ros workspace:
#   docker run --rm -it osrr/cmcl:demo bash
FROM ros:humble-ros-base-jammy

ENV DEBIAN_FRONTEND=noninteractive
ARG MAKEFLAGS=-j3
ENV MAKEFLAGS=${MAKEFLAGS}

# hadolint ignore=DL3008
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git curl ca-certificates python3-pip python3-dev \
      nlohmann-json3-dev libgtest-dev libeigen3-dev libarmadillo-dev \
      libensmallen-dev libcereal-dev libstb-dev libopencv-dev \
      libboost-filesystem-dev libboost-serialization-dev libboost-system-dev \
      ros-humble-pcl-conversions ros-humble-pcl-ros ros-humble-cv-bridge \
      ros-humble-nav2-map-server ros-humble-tf2-ros ros-humble-launch-xml \
      ros-humble-rosbag2-storage-mcap \
    && rm -rf /var/lib/apt/lists/*

# mlpack 4 (header-only) for the DET baseline; upstream cloned git HEAD.
ARG MLPACK_VERSION=4.3.0
RUN curl -fsSL "https://github.com/mlpack/mlpack/archive/refs/tags/${MLPACK_VERSION}.tar.gz" -o /opt/mlpack.tgz \
    && mkdir -p /opt/mlpack && tar -xzf /opt/mlpack.tgz -C /opt/mlpack --strip-components=1 \
    && cmake -S /opt/mlpack -B /opt/mlpack/build -DBUILD_CLI_EXECUTABLES=OFF \
         -DBUILD_PYTHON_BINDINGS=OFF -DBUILD_TESTS=OFF -DDOWNLOAD_DEPENDENCIES=OFF \
    && cmake --build /opt/mlpack/build -j3 && cmake --install /opt/mlpack/build \
    && rm -rf /opt/mlpack /opt/mlpack.tgz

# Python side of Compress++ (goodpoints) embedded through pybind11.
# goodpoints 0.2.5 (Oct 2023) ships only an sdist: build it against numpy 1.x.
RUN python3 -m pip install --no-cache-dir numpy==1.26.4 cython==0.29.37 pybind11==2.11.1 \
    && python3 -m pip install --no-cache-dir --no-build-isolation goodpoints==0.2.5

# Upstream hard-codes /ros_ws paths (goodpoints module, test data), so keep them.
COPY ros_ws /ros_ws
ARG ROBOMASTER_ROS_COMMIT=971f3808ac36e8883839877c207f18c12e470c60
RUN git clone https://github.com/jeguzzi/robomaster_ros.git /ros_ws/src/robomaster_ros \
    && git -C /ros_ws/src/robomaster_ros checkout ${ROBOMASTER_ROS_COMMIT} \
    && rm -rf /ros_ws/src/robomaster_ros/.git

RUN ln -sf eigen3/Eigen /usr/include/Eigen

# ncore: the ROS-free C++ core (MCL + the 6 distribution exchange schemes)
RUN cmake -S /ros_ws/src/cmcl/cmcl_ros/ncore -B /ros_ws/src/cmcl/cmcl_ros/ncore/build \
      -DBUILD_TESTING=1 -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /ros_ws/src/cmcl/cmcl_ros/ncore/build -j3

# ROS 2 wrapper (MCLNode, EvalNode, ...) and messages
SHELL ["/bin/bash", "-c"]
RUN source /opt/ros/humble/setup.bash && cd /ros_ws \
    && colcon build --parallel-workers 3 \
         --packages-select robomaster_msgs cmcl_msgs cmcl_ros \
    && rm -rf build log

# Headless demo: standalone two-robot simulation driver linked against ncore
COPY docker /ros_ws/docker
RUN cmake -S /ros_ws/docker/sim -B /ros_ws/docker/sim/build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /ros_ws/docker/sim/build -j3 \
    && chmod +x /ros_ws/docker/run_demo.sh

RUN useradd -m -u 1000 cmcl && chown -R cmcl:cmcl /ros_ws
USER cmcl
WORKDIR /ros_ws
CMD ["/ros_ws/docker/run_demo.sh"]
