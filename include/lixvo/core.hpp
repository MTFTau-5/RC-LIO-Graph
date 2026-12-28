#pragma once
#include <Eigen/Geometry>
#include <array>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <vector>

namespace lixvo {
using Time = int64_t; // sensor nanoseconds
constexpr Time second = 1000000000;
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
using Mat6 = Eigen::Matrix<double, 6, 6>;
using Pose = Eigen::Isometry3d;
using Cloud = std::vector<Vec>;
inline Mat skew(Vec v) {
  Mat m;
  m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return m;
}
inline Mat expSO3(Vec w) {
  const double a = w.norm();
  if (a < 1e-14)
    return Mat::Identity();
  return Eigen::AngleAxisd(a, w / a).toRotationMatrix();
}
inline double angle(const Pose &p) {
  return Eigen::AngleAxisd(p.linear()).angle();
}
struct Scan {
  Time t;
  Pose odom;
  Cloud points;
  // Sensor origin expressed in the deskewed scan's body frame.
  Vec sensorOrigin = Vec::Zero();
};
struct Submap {
  Time start{}, end{};
  Pose odom = Pose::Identity();
  std::vector<Time> frames;
  Cloud cloud;
};
struct RangeConfig {
  double maxRange = 13.;
  bool layered = false;
  std::array<double, 3> breaks{5., 12., 25.};
  std::array<double, 4> voxelScale{1., 2., 4., 6.};
  void validate(double baseVoxel) const;
  size_t band(const Vec &sensorPoint) const;
};
struct WindowConfig {
  Time width = 900000000, hop = 300000000, gap = 180000000;
  double path = 1.5, turn = 1.05, voxel = 0.07;
  RangeConfig range;
};
Cloud downsample(const Cloud &, double leaf);
class Windows {
  WindowConfig cfg;
  std::deque<Scan> frames;
  Time next{};

public:
  explicit Windows(WindowConfig c = {});
  std::vector<Submap> push(Scan);
  // Express queued scans in a new odometry frame without changing the window phase.
  void rebase(const Pose &transform) {
    for (auto &scan : frames)
      scan.odom = transform * scan.odom;
  }
  size_t gaps = 0, rejected = 0;
  size_t clippedPoints = 0, invalidPoints = 0;
  // Counts after voxel sampling, classified by the range in each scan frame.
  std::array<size_t, 4> bandPoints{};
};

struct Imu {
  Time t;
  Vec gyro, accel;
};
// Wheel rows are [cos(a), sin(a), x*sin(a)-y*cos(a)] in body coordinates.
struct Wheel {
  Time t;
  Vec speed;
  Mat geometry;
  double sigma;
  // Vector from the filter reference point to the wheel geometry origin, in body axes.
  Vec offset = Vec::Zero();
};
struct State {
  Time t{};
  Pose pose = Pose::Identity();
  Vec v = Vec::Zero(), bg = Vec::Zero(), ba = Vec::Zero();
  Eigen::MatrixXd cov = Eigen::MatrixXd::Identity(15, 15) * 0.01;
};
// Position in odom, right rotation perturbations in body axes.
inline Mat6 calibratedNoise() {
  Mat6 noise = Mat6::Zero();
  noise.diagonal() << .0025, .0025, .0025, .0009, .0009, .0009;
  return noise;
}
std::optional<Mat6> measurementNoise(const Mat6 &ros, const Mat &mount, const Mat &body,
                                     const Vec &lever);
Mat6 poseCovariance(const State &, const Mat &parent);
Mat6 twistCovariance(const State &);
struct Innovation {
  Time t = 0;
  double nis = 0;
  int dimensions = 0;
  unsigned rejectedRows = 0;
};
class Filter {
  struct Record {
    Imu imu;
    State x;
    std::optional<Pose> lio;
    std::optional<Wheel> wheel;
    Mat6 noise = calibratedNoise();
  };
  std::deque<Record> history;
  bool correct(Time, const Pose *, const Wheel *, const Mat6 &noise = calibratedNoise());
  std::optional<Innovation> lastLio, lastWheel;

public:
  void start(Time t, const Pose &pose, Imu first);
  bool predict(Imu);
  bool lio(Time t, const Pose &p, const Mat6 &noise = calibratedNoise()) {
    return correct(t, &p, nullptr, noise);
  }
  const auto &lioInnovation() const { return lastLio; }
  const auto &wheelInnovation() const { return lastWheel; }
  bool wheel(const Wheel &w);
  const State &current() const { return history.back().x; }
  Vec angularVelocity() const { return history.back().imu.gyro - current().bg; }
  std::optional<Vec> angularVelocityAt(Time t) const;
  std::optional<State> stateAt(Time t) const;
  std::optional<Pose> at(Time t) const;
};
} // namespace lixvo
