// Headless two-robot collaborative MCL simulation driving the upstream ncore
// library (MCL + DistributionExchange) without ROS or the (no longer
// downloadable) rosbags.
//
// Two robots wander in one of the bundled maps (Env1/2/3). Each robot runs its
// own MCL instance (global localization, uniform init) fed by
//   - noisy wheel odometry           -> MCL::Predict (FSR motion model)
//   - a simulated 360 deg 2D lidar    -> MCL::Correct (BeamEnd model)
// When a robot sees the other one (range/field-of-view/line-of-sight check), it
// compresses its belief with the chosen scheme (MCL::CreateDistribution) and the
// detected robot fuses it (MCL::FuseDistribution), as MCLNode does in ROS.
//
// Usage: cmcl_sim <config.json> <distType> <seed> <steps> <out.csv>
//   distType: -1 = plain MCL (no exchange), 0 = particles/thinning,
//             1 = DET, 2 = K-means, 3 = Prorok, 4 = Compress++ (goodpoints)
// Prints one summary line starting with "SUMMARY".

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "MCL.h"
#include "SetStatistics.h"
#include "Utils.h"

namespace {

constexpr float kMaxRange = 11.99f;   // YDLIDAR T-mini Pro, as in the launch file
constexpr float kMinRange = 0.15f;
constexpr int kBeams = 180;
constexpr float kRobotRadius = 0.25f;
constexpr float kStep = 0.15f;        // forward motion per step [m]
constexpr float kDetectRange = 5.0f;  // camera-based robot detection
constexpr float kDetectFov = 120.0f * M_PI / 180.0f;
constexpr float kDetectNoise = 0.05f; // DetectionNoiseNode default (per axis) [m]
constexpr float kSuccessPos = 0.5f;   // localized if error below this ...
constexpr float kSuccessYaw = 0.5f;   // ... and yaw error below this

std::mt19937 rng;

float gauss(float s) { return std::normal_distribution<float>(0.0f, s)(rng); }
float unif(float a, float b) { return std::uniform_real_distribution<float>(a, b)(rng); }

float wrap(float a) { return std::atan2(std::sin(a), std::cos(a)); }

struct World {
  std::shared_ptr<GMap> map;
  // Map() is the inverted grayscale image: >127 occupied, <=1 free, else unknown
  bool occupied(const Eigen::Vector2f& xy) const {
    Eigen::Vector2f uv = map->World2Map(xy);
    const cv::Mat& m = map->Map();
    if (uv(0) < 0 || uv(1) < 0 || uv(0) >= m.cols || uv(1) >= m.rows) return true;
    return m.at<uchar>(int(uv(1)), int(uv(0))) > 127;
  }
  bool freeCell(const Eigen::Vector2f& xy) const {
    return map->IsValid(Eigen::Vector3f(xy(0), xy(1), 0));
  }
  // distance to first obstacle along a ray, or -1 if none within maxRange
  float raycast(const Eigen::Vector2f& o, float a, float maxRange) const {
    const float step = 0.5f * map->Resolution();
    Eigen::Vector2f d(std::cos(a), std::sin(a));
    for (float r = 0; r <= maxRange; r += step) {
      if (occupied(o + r * d)) return r;
    }
    return -1.0f;
  }
  bool clear(const Eigen::Vector2f& xy) const {
    for (float dx = -kRobotRadius; dx <= kRobotRadius; dx += 0.05f)
      for (float dy = -kRobotRadius; dy <= kRobotRadius; dy += 0.05f)
        if (dx * dx + dy * dy <= kRobotRadius * kRobotRadius && !freeCell(xy + Eigen::Vector2f(dx, dy)))
          return false;
    return true;
  }
  Eigen::Vector3f samplePose() const {
    Eigen::Vector2f tl = map->Map2World(map->TopLeft());
    Eigen::Vector2f br = map->Map2World(map->BottomRight());
    while (true) {
      Eigen::Vector2f xy(unif(std::min(tl(0), br(0)), std::max(tl(0), br(0))),
                         unif(std::min(tl(1), br(1)), std::max(tl(1), br(1))));
      if (clear(xy)) return Eigen::Vector3f(xy(0), xy(1), unif(-M_PI, M_PI));
    }
  }
};

struct Robot {
  Eigen::Vector3f gt;    // ground truth
  Eigen::Vector3f odom;  // integrated noisy odometry (yaw kept continuous)
  Eigen::Vector3f lastDetectOdom;
  std::shared_ptr<MCL> mcl;
  Eigen::Vector3f odomNoise;
  std::vector<float> posErr, yawErr;
};

void move(const World& w, Robot& r) {
  Eigen::Vector3f u(0, 0, 0);
  float ahead = w.raycast(r.gt.head(2), r.gt(2), 1.0f);
  Eigen::Vector2f next = r.gt.head(2) + kStep * Eigen::Vector2f(std::cos(r.gt(2)), std::sin(r.gt(2)));
  if ((ahead >= 0 && ahead < 0.6f) || !w.clear(next)) {
    float s = unif(0, 1) < 0.5f ? -1.0f : 1.0f;
    u = Eigen::Vector3f(0, 0, s * unif(0.3f, 1.0f));
  } else {
    u = Eigen::Vector3f(kStep, 0, gauss(0.1f));
  }
  // ground truth
  float c = std::cos(r.gt(2)), s = std::sin(r.gt(2));
  r.gt = Eigen::Vector3f(r.gt(0) + u(0) * c, r.gt(1) + u(0) * s, wrap(r.gt(2) + u(2)));
  // odometry with multiplicative noise
  Eigen::Vector3f un(u(0) * (1 + gauss(0.03f)), gauss(0.005f), u(2) * (1 + gauss(0.03f)) + gauss(0.005f));
  float oc = std::cos(r.odom(2)), os = std::sin(r.odom(2));
  r.odom = Eigen::Vector3f(r.odom(0) + un(0) * oc - un(1) * os, r.odom(1) + un(0) * os + un(1) * oc,
                           r.odom(2) + un(2));
}

std::shared_ptr<LidarData> scan(const World& w, const Robot& r) {
  std::vector<Eigen::Vector3f> pts(kBeams);
  std::vector<double> mask(kBeams, 1.0);
  for (int i = 0; i < kBeams; ++i) {
    float a = -M_PI + 2.0f * M_PI * i / kBeams;
    float d = w.raycast(r.gt.head(2), r.gt(2) + a, kMaxRange);
    if (d < 0) {
      d = kMaxRange + 1.0f;
    } else {
      d += gauss(0.02f);
    }
    if (d > kMaxRange || d < kMinRange) mask[i] = 0.0;
    pts[i] = Eigen::Vector3f(d * std::cos(a), d * std::sin(a), 1.0f);
  }
  return std::make_shared<LidarData>(pts, mask);
}

// relative position of `other` in `obs` frame if obs can see it
bool detect(const World& w, const Robot& obs, const Robot& other, Eigen::Vector3f& rel) {
  Eigen::Vector2f d = other.gt.head(2) - obs.gt.head(2);
  float r = d.norm();
  if (r < 0.3f || r > kDetectRange) return false;
  float bearing = wrap(std::atan2(d(1), d(0)) - obs.gt(2));
  if (std::fabs(bearing) > kDetectFov / 2) return false;
  float hit = w.raycast(obs.gt.head(2), obs.gt(2) + bearing, r);
  if (hit >= 0 && hit < r - kRobotRadius) return false;  // occluded
  float c = std::cos(obs.gt(2)), s = std::sin(obs.gt(2));
  rel = Eigen::Vector3f(c * d(0) + s * d(1) + gauss(kDetectNoise), -s * d(0) + c * d(1) + gauss(kDetectNoise),
                        wrap(other.gt(2) - obs.gt(2)));
  // same throttling as MCLNode::detectionCallback: send only after moving 1 m
  // or turning since the previous exchange
  Eigen::Vector3f delta = obs.odom - obs.lastDetectOdom;
  float sim = std::cos(obs.odom(2) - obs.lastDetectOdom(2));
  return delta.head(2).norm() > 1.0f || sim < 0.9f;
}

size_t payloadBytes(std::shared_ptr<DistributionData>& dd) {
  switch (dd->Type()) {
    case DISTRIBUTION::PARTICLES:
    case DISTRIBUTION::GOODPOINTS:
      return dd->Particles().size() * 4 * sizeof(float);  // x, y, yaw, w
    case DISTRIBUTION::DET:
      return dd->DET().size();
    case DISTRIBUTION::KMEANS:
      return dd->KMeans().size() * 6 * sizeof(float);  // mean(3), var(2), w
    case DISTRIBUTION::PROROK:
      return dd->Prorok().size() * 8 * sizeof(float);  // centroid(3), mu(2), var(2), w
  }
  return 0;
}

void evaluate(Robot& r) {
  SetStatistics st = SetStatistics::ComputeParticleSetStatistics(r.mcl->Particles());
  Eigen::Vector3d m = st.Mean();
  if (m.array().isNaN().any()) {
    r.mcl->Recover();
    r.posErr.push_back(1e3f);
    r.yawErr.push_back(M_PI);
    return;
  }
  r.posErr.push_back(std::hypot(float(m(0)) - r.gt(0), float(m(1)) - r.gt(1)));
  r.yawErr.push_back(std::fabs(wrap(float(m(2)) - r.gt(2))));
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 6) {
    std::cerr << "usage: cmcl_sim <config.json> <distType> <seed> <steps> <out.csv>" << std::endl;
    return 2;
  }
  const std::string config = argv[1];
  const int distType = std::atoi(argv[2]);
  const int seed = std::atoi(argv[3]);
  const int steps = std::atoi(argv[4]);
  const std::string outCsv = argv[5];

  rng.seed(seed);
  srand48(seed);
  srand(seed);

  Robot rob[2];
  rob[0].mcl = std::make_shared<MCL>(config);
  rob[1].mcl = std::make_shared<MCL>(config);
  rob[0].odomNoise = Eigen::Vector3f(0.1f, 0.1f, 0.1f);    // MCLNode1 in cmcl_real.launch
  rob[1].odomNoise = Eigen::Vector3f(0.05f, 0.05f, 0.05f); // MCLNode2
  World w{rob[0].mcl->Map()};

  // the robots start in the same area (1-4 m apart, in line of sight) so that
  // they meet repeatedly, as in the paper's two-robot scenarios
  rob[0].gt = w.samplePose();
  while (true) {
    rob[1].gt = w.samplePose();
    Eigen::Vector2f d = rob[1].gt.head(2) - rob[0].gt.head(2);
    float r = d.norm();
    if (r < 1.0f || r > 4.0f) continue;
    float hit = w.raycast(rob[0].gt.head(2), std::atan2(d(1), d(0)), r);
    if (hit < 0 || hit >= r - kRobotRadius) break;
  }
  for (auto& r : rob) {
    r.odom = Eigen::Vector3f(0, 0, 0);
    r.lastDetectOdom = Eigen::Vector3f(-100, -100, 0);
  }

  std::ofstream csv(outCsv);
  csv << "step,robot,gt_x,gt_y,gt_yaw,err_pos,err_yaw,exchange" << std::endl;

  int exchanges = 0;
  size_t bytes = 0;
  double compressMs = 0, fuseMs = 0;

  for (int t = 0; t < steps; ++t) {
    bool exch[2] = {false, false};
    for (auto& r : rob) {
      Eigen::Vector3f prev = r.odom;
      move(w, r);
      Eigen::Vector3f u = r.mcl->Backward(prev, r.odom);
      r.mcl->Predict({u}, {1.0f}, r.odomNoise);
      r.mcl->Correct(scan(w, r));
    }
    if (distType >= 0) {
      for (int o = 0; o < 2; ++o) {
        Robot& obs = rob[o];
        Robot& other = rob[1 - o];
        Eigen::Vector3f rel;
        if (!detect(w, obs, other, rel)) continue;
        auto t0 = std::chrono::steady_clock::now();
        auto dd = obs.mcl->CreateDistribution(static_cast<DISTRIBUTION>(distType), rel);
        auto t1 = std::chrono::steady_clock::now();
        other.mcl->FuseDistribution(dd);
        auto t2 = std::chrono::steady_clock::now();
        compressMs += std::chrono::duration<double, std::milli>(t1 - t0).count();
        fuseMs += std::chrono::duration<double, std::milli>(t2 - t1).count();
        bytes += payloadBytes(dd);
        obs.lastDetectOdom = obs.odom;
        exch[1 - o] = true;
        ++exchanges;
      }
    }
    for (int i = 0; i < 2; ++i) {
      evaluate(rob[i]);
      csv << t << "," << i << "," << rob[i].gt(0) << "," << rob[i].gt(1) << "," << rob[i].gt(2) << ","
          << rob[i].posErr.back() << "," << rob[i].yawErr.back() << "," << exch[i] << std::endl;
    }
  }

  // success: localized during the whole last quarter of the run (both robots counted)
  int localized = 0;
  double finalErr = 0;
  int firstLoc[2] = {-1, -1};
  for (int i = 0; i < 2; ++i) {
    bool ok = true;
    for (int t = steps - steps / 4; t < steps; ++t)
      if (rob[i].posErr[t] > kSuccessPos || rob[i].yawErr[t] > kSuccessYaw) ok = false;
    localized += ok;
    finalErr += rob[i].posErr.back() / 2.0;
    for (int t = steps - 1; t >= 0; --t) {
      if (rob[i].posErr[t] > kSuccessPos || rob[i].yawErr[t] > kSuccessYaw) break;
      firstLoc[i] = t;
    }
  }
  std::cout << "SUMMARY distType=" << distType << " seed=" << seed << " localized=" << localized << "/2"
            << " final_err_m=" << finalErr << " converge_step=" << firstLoc[0] << "," << firstLoc[1]
            << " exchanges=" << exchanges
            << " bytes_per_exchange=" << (exchanges ? bytes / exchanges : 0)
            << " compress_ms=" << (exchanges ? compressMs / exchanges : 0)
            << " fuse_ms=" << (exchanges ? fuseMs / exchanges : 0) << std::endl;
  return 0;
}
