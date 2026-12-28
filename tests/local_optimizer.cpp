#include "lixvo/local_optimizer.hpp"

#include <iostream>
#include <stdexcept>

using namespace lixvo;

int main() {
  LocalOptimizer optimizer;
  State seed;
  seed.v = Vec(.8, 0, 0);
  std::deque<Time> retained;
  Time t = 0;
  try {
    // 200 Hz IMU and 10 Hz LIO. Skip four LIO observations so that a
    // single update must marginalize several consecutive states.
    for (int i = 0; i <= 2000; ++i) {
      t = i * (second / 200);
      optimizer.addImu({t, Vec::Zero(), Vec(0, 0, 9.80665)});
      if (i % 20 != 0 || (i > 800 && i < 900))
        continue;
      seed.t = t;
      Pose lio = Pose::Identity();
      lio.translation() = seed.v * (double(t) / second);
      seed.pose = lio;
      seed.pose.translation().y() += .01;
      State estimate;
      const auto result = optimizer.update(t, seed, lio, calibratedNoise(), &estimate);
      if (!result || estimate.t != t || !estimate.cov.allFinite() || estimate.cov.llt().info() != Eigen::Success ||
          !estimate.pose.isApprox(*result) || (estimate.v - seed.v).norm() > .001)
        throw std::runtime_error("invalid endpoint state or marginal covariance");
      if (!result || !result->matrix().allFinite() ||
          (result->translation() - lio.translation()).norm() > 1e-3)
        throw std::runtime_error("invalid optimized pose");
      retained.push_back(t);
      while (retained.front() < t - 2 * second)
        retained.pop_front();
      if (optimizer.size() != retained.size())
        throw std::runtime_error("wrong number of retained states");
    }
    for (int i = 0; i < 2000; ++i) {
      t += second / 200;
      optimizer.addImu({t, Vec::Zero(), Vec(0, 0, 9.80665)});
    }
    seed.t = t;
    if (optimizer.update(t, seed, seed.pose) || optimizer.size())
      throw std::runtime_error("expired IMU start retained a stale graph");
    if (!optimizer.update(t, seed, seed.pose) || optimizer.size() != 1)
      throw std::runtime_error("could not start a fresh graph");
  } catch (const std::exception &error) {
    std::cerr << "local_opt at " << double(t) / second << " s: " << error.what() << '\n';
    return 1;
  }
}
