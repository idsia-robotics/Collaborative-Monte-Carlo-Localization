---
venue: IROS
year: 2024
repo: idsia-robotics__Collaborative-Monte-Carlo-Localization
url: https://github.com/idsia-robotics/Collaborative-Monte-Carlo-Localization
commit: 6509ccb
paper: Resource-Aware Collaborative Monte Carlo Localization with Distribution Compression
languages: C++, Python (goodpoints via pybind11)
ros: ROS 2 Humble
upstream_docker: "HumbleDockerfile broken (unpinned mlpack git HEAD = 4.8.1 needs C++17, ncore builds with -std=c++11/14: #error Need to enable C++17 mode; after a 31-min serial mlpack build)"
replication_files: Dockerfile, docker/run_demo.sh, docker/make_inputs.py, docker/sim/CMakeLists.txt, docker/sim/cmcl_sim.cpp
base_image: ros:humble-ros-base-jammy
gpu_required: "no"
data: bundled maps Env1/Env2/Env3; synthetic two-robot simulation (paper rosbag link expired)
demo: ncore GoogleTest suite, then a headless two-robot global-localization simulation on a bundled map running upstream MCL + all 5 distribution-exchange schemes (thinning, Fox DET, K-means, Prorok, Compress++) vs plain MCL; ROS 2 MCLNode starts
run_command: docker build -t osrr/cmcl:demo . && docker run --rm --cpus=3 osrr/cmcl:demo
result: partial
result_detail: "ncore UnitTests 21/21 passed; colcon build of cmcl_msgs/cmcl_ros/robomaster_msgs ok and MCLNode (Compress++ mode) starts; synthetic Env3 sim 3 seeds x 300 steps: localized robots MCL 4/6, Thin 2/6, DET 3/6, KMeans 3/6, Prorok 4/6, Compress++ 4/6 (46 exchanges; payload 1024/927/192/256/512 B); Env1: 5/6,5/6,3/6,4/6,5/6,5/6; paper rosbags (link expired) and success-rate numbers not reproduced"
fixes: mlpack pinned to 4.3.0 headers (upstream clones git HEAD, now 4.8.1, which requires C++17 and breaks the ncore build); goodpoints 0.2.5 built from sdist with --no-build-isolation against numpy 1.26.4; robomaster_ros (robomaster_msgs only) cloned at pinned commit 971f380; ROS deps reduced to headless set (no rviz/nav2 bringup); repo copied to /ros_ws because goodpoints module and benchmark data paths are hard-coded; BenchmarkClustering input CSVs (not shipped) generated synthetically and made optional (CMCL_BENCH=1) because the naive O(N^2) fuse at 10k particles x 100 iterations runs > 9 min; new ROS-free two-robot simulator replaces the expired rosbag
image_size: 3.45 GB
build_minutes: 6
work_minutes: 115
date: "2026-12-18"
---

## Summary

The repository implements collaborative 2D-lidar MCL for multi-robot teams in which a
robot that detects another sends a compressed version of its particle belief; the paper's
method uses Compress++ kernel thinning (`goodpoints`), baselines are standard thinning,
Fox et al. density trees (mlpack DET), K-means and Prorok et al. cluster abstractions.
The C++ core (`ncore`) and the ROS 2 Humble wrapper (`cmcl_ros`) build in a new pinned,
headless `Dockerfile`; the 21 GoogleTest unit tests pass, and `MCLNode` starts with the
Compress++ exchange (embedded Python). The paper's evaluation rosbag
(`drive.switch.ch` link) is expired ("Share not found"), so the demo instead runs a new
ROS-free two-robot simulator (`docker/sim/cmcl_sim.cpp`) that drives the upstream
`MCL` class (Predict/Correct/CreateDistribution/FuseDistribution) with ray-cast lidar,
noisy odometry and line-of-sight detections on the bundled maps. All six variants run and
exchange data; the success rates are not comparable to the paper's (different scenario,
3 seeds), hence `partial`.

## Repository

- `ros_ws/src/cmcl/cmcl_ros/ncore/` - ROS-free C++ library (MCL, FSR motion model, BeamEnd
  lidar model, DistributionExchange with the 5 compression schemes; Compress++ goes through
  pybind11 into `src/dist_compress.py` -> `goodpoints.compress.compresspp_kt`), GoogleTest
  `tst/UnitTests.cpp`, `tst/BenchmarkClustering.cpp` (expects CSVs under
  `/ros_ws/src/cmcl/cmcl_ros/ncore/tst/data/10000/1/`, not shipped).
- `ros_ws/src/cmcl/cmcl_ros/src/` - ROS 2 nodes (MCLNode, EvalNode, DetectionNoiseNode, ...),
  needs `robomaster_msgs` from jeguzzi/robomaster_ros.
- `ros_ws/data/` - maps Env1/2/3 and JSON configs; `ros_ws/Demo.sh` replays the rosbag.
- `HumbleDockerfile` + `Makefile` (upstream Docker, X11/rviz oriented). No GPU code.

## Steps

1. Read README, HumbleDockerfile, CMake files, MCLNode, MCL/DistributionExchange.
   Rosbag link: `curl https://drive.switch.ch/index.php/s/Of0l9iPzjmQ8CXc` -> HTTP 404,
   page text "Share not found / This share does not exist or is no longer available".
2. Wrote `Dockerfile` (root has no `Dockerfile`; upstream's is `HumbleDockerfile`, kept
   untouched): `ros:humble-ros-base-jammy`, apt deps (Eigen, OpenCV, Armadillo, ensmallen,
   cereal, nlohmann-json, GTest, pcl_ros, cv_bridge, nav2_map_server), mlpack 4.3.0,
   numpy 1.26.4 + cython 0.29.37 + goodpoints 0.2.5 (sdist only; `--no-build-isolation` so
   it is compiled against numpy 1.x), robomaster_ros @ 971f380, ncore with
   `-DBUILD_TESTING=1`, `colcon build --parallel-workers 3 --packages-select robomaster_msgs
   cmcl_msgs cmcl_ros`, demo driver; non-root user `cmcl`. All builds `-j3`, all containers
   `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void`.
3. First build: mlpack `cmake --install` failed (`file INSTALL cannot find
   ".../build/lib/pkgconfig/mlpack.pc"`) -> run `cmake --build` (only generates the .pc,
   CLI programs disabled) before install. Second build succeeded (ncore + 3 colcon
   packages, `Summary: 3 packages finished [1min 18s]`).
4. First demo: unit tests 21/21; `BenchmarkClustering` with 10 000 synthetic particles
   printed `Naive Compress: 0.0604 ms` and then spent > 9 min in the naive O(N x M) fuse
   loop (100 iterations of 10k x 10k Gaussian evaluations), Compress++ alone takes ~2 s per
   call at 10k points on 3 CPUs. Stopped it; the benchmark is now opt-in (`CMCL_BENCH=1`).
5. Wrote `docker/sim/cmcl_sim.cpp`: two robots wander a bundled map (0.15 m steps,
   collision avoidance), simulated 180-beam 360 deg lidar (12 m, 2 cm noise), odometry with
   3 % noise, detection within 5 m / 120 deg FOV / line of sight with 5 cm noise and
   MCLNode's 1 m / heading throttling; each robot runs an upstream `MCL` built from
   `cmcl_realA.config` (2000 particles, uniform init), detections call
   `CreateDistribution` on the observer and `FuseDistribution` on the detected robot.
   First version spawned robots anywhere -> 0 exchanges in 100 steps; robots now start
   1-4 m apart in line of sight.
6. Final runs (default 3 seeds x 300 steps): Env3 8 min, Env1 12 min (timings were taken
   while the upstream image build ran in parallel, so ms figures are noisy).
7. ROS 2 check: `ros2 run cmcl_ros MCLNode ... -p distType:=4 -p detection:=true` with
   `ROS_DOMAIN_ID=75` logs `distributionType 4 ... Localization engine running!`.
8. Upstream `HumbleDockerfile` tried in a scratch copy with robomaster_ros cloned into
   `ros_ws/src` (as the README asks): apt/pip steps pass; the mlpack git-HEAD step
   (mlpack 4.8.1) builds every CLI program serially and takes ~31 min; then the ncore step
   fails: `/usr/local/include/mlpack/base.hpp:83:4: error: #error "Need to enable C++17
   mode in your compiler"` (ncore's CMakeLists sets `-std=c++11` / `CMAKE_CXX_STANDARD 14`),
   followed by `'is_same_v' is not a member of 'std'` and DataOptions API errors.
   Pinning mlpack 4.3.0 (C++14) in our `Dockerfile` avoids this.

## Result

```
[  PASSED  ] 21 tests.
[demo] === 2. compression benchmark skipped (set CMCL_BENCH=1 to run it) ===
[demo] === 3. two-robot simulation on Env3 (2000 particles, 300 steps, 3 seeds) ===
...
GOODPOINTS_CMCL SUMMARY distType=4 seed=3 localized=2/2 final_err_m=0.0207572 converge_step=44,25 exchanges=20 bytes_per_exchange=512 compress_ms=134.494 fuse_ms=63.9983
[demo] === per-algorithm summary (robots localized in the last 25% of the run) ===
algorithm         localized  final_err_m  exchanges   bytes/exch  compress_ms
MCL                   4/6           2.84          0            0         0.00
THIN_CMCL             2/6           5.64         46         1024         0.22
FOX_DET_CMCL          3/6           4.24         46          927        11.88
KMEANS_CMCL           3/6           2.84         46          192        78.93
PROROK_CMCL           4/6           2.84         46          256        34.22
GOODPOINTS_CMCL       4/6           2.84         46          512       140.62
[demo] RESULT: PASS
```

Env1 (`CMCL_ENV=Env1`):

```
MCL                   5/6           0.05          0            0         0.00
THIN_CMCL             5/6           0.04         11         1024        40.11
FOX_DET_CMCL          3/6           4.18         11          803       157.60
KMEANS_CMCL           4/6           1.68         11          192       547.84
PROROK_CMCL           5/6           0.11         11          256        91.94
GOODPOINTS_CMCL       5/6           1.61         11          512       145.59
```

Paper (Fig. success rate, README `resources/Successrateenv.png`): Compress++ 0.6 / 1.0 /
1.0 / 0.88 on Env1 / Env2 / Env3 sim / Env3 real vs MCL 0.18 / 0.17 / 0 / 0. In the
synthetic scenario here, plain MCL already localizes most runs (perfect map, 180-beam
lidar), and seed 1 on Env3 fails for every method (the two robots stay in one of the
identical rooms), so the collaborative benefit the paper reports is not visible with 3 seeds.
Compress++ sends 32 particles (512 B) vs 64 for thinning (1024 B), as designed.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/idsia-robotics__Collaborative-Monte-Carlo-Localization.git
cd idsia-robotics__Collaborative-Monte-Carlo-Localization
docker build -t osrr/cmcl:demo .
docker run --rm --cpus=3 osrr/cmcl:demo                       # Env3, 3 seeds, 300 steps
docker run --rm --cpus=3 -e CMCL_ENV=Env1 osrr/cmcl:demo      # other bundled maps
docker run --rm --cpus=3 -e CMCL_BENCH=1 osrr/cmcl:demo       # + upstream BenchmarkClustering (slow)
docker run --rm -e CMCL_OUT=/out -v <out>:/out osrr/cmcl:demo # keep CSVs (uid 1000 must be able to write <out>)
```

## Limitations / notes

- The paper's real/simulated rosbags are unavailable (expired SWITCHdrive share), so
  `Demo.sh`, EvalNode-based evaluation and the paper's success-rate / bandwidth / runtime
  numbers could not be reproduced; the simulator is our own, not the authors'.
- Success here = both robots' particle-mean within 0.5 m / 0.5 rad of ground truth during
  the whole last 25 % of the run; only 3 seeds per method.
- Upstream `HumbleDockerfile` no longer builds: needs `robomaster_ros` cloned by hand into
  `ros_ws/src`, clones mlpack git HEAD (unpinned; 4.8.1 today, C++17-only) and builds all
  its CLI programs without `-j` (~31 min), then ncore fails to compile against it.
  It also does `rm -rf /tmp` inside a RUN. Our `Dockerfile` pins mlpack 4.3.0
  (header-only use is all ncore needs).
- The goodpoints module path and benchmark data path are hard-coded to `/ros_ws/...`, so
  the image keeps the workspace at `/ros_ws`.
- `MCLNode` sizes its scan mask to a fixed 666 beams (`o_scanMask = std::vector<double>(666, 1.0)`),
  which ties it to the authors' lidar; the simulator calls the ncore API directly instead.
- CPU only; no GPU code in the repository.

## Reviewer note (2026-12-18)

Checked in the source, logs and online:
- HumbleDockerfile:33 clones mlpack at HEAD with no pin. Our build log of the upstream Dockerfile (line 8714) shows `mlpack/base.hpp:83: #error "Need to enable C++17 mode in your compiler"`, so the upstream Dockerfile is broken today.
- The README:66 rosbag link (drive.switch.ch) returns "Share not found" when fetched now.
- `/ros_ws` paths are hard-coded, e.g. DistributionExchange.cpp:43 and :59 for the goodpoints module.
- Only untracked files were added to the repo; HumbleDockerfile is untouched.

The result stays partial: the paper's rosbag is gone, so the evaluation runs on the agent's own two-robot simulator that drives the upstream MCL class. The collaborative benefit the paper reports does not show in this simple setting, and the paper's success-rate, bandwidth and runtime numbers were not reproduced.
