#pragma once
#include "core.hpp"
#include <functional>

namespace lixvo {
// Only the worker owns the GTSAM window. Reset invalidates even an in-flight solve.
class AsyncOptimizer {
  struct Impl;
  std::unique_ptr<Impl> impl;

public:
  struct Result {
    uint64_t session;
    Time t, completed;
    Pose reference;
    std::optional<State> solution;
    Time received = 0;
  };
  explicit AsyncOptimizer(std::function<Time()> clock);
  ~AsyncOptimizer();
  void addImu(const Imu &);
  void submit(const State &, const Pose &lio, const Mat6 &noise = calibratedNoise(), Time received = 0);
  void reset();
  std::deque<Result> take();
  size_t depth() const;
  size_t dropped() const;
  uint64_t session() const;
};

struct OptimizerGate {
  unsigned required = 3, good = 0;
  double maxPosition = .15, maxRotation = .08;
  Time maxAge = 300000000;
  std::optional<Time> last;
  void invalidate() { good = 0; }
  bool accept(const AsyncOptimizer::Result &r, Time current, uint64_t session) {
    if (r.session != session || (last && r.t <= *last))
      return false;
    if (last && r.t - *last > maxAge)
      invalidate();
    last = r.t;
    if (!r.solution || r.t != r.solution->t || current < r.t || current - r.t > maxAge ||
        !r.solution->pose.matrix().allFinite() || !r.reference.matrix().allFinite() ||
        !r.solution->v.allFinite() || !r.solution->ba.allFinite() || !r.solution->bg.allFinite() || !r.solution->cov.allFinite()) {
      invalidate();
      return false;
    }
    const Pose jump = r.reference.inverse() * r.solution->pose;
    if (jump.translation().norm() > maxPosition || angle(jump) > maxRotation) {
      invalidate();
      return false;
    }
    return ++good >= required;
  }
};
} // namespace lixvo
