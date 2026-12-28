#include "lixvo/async_optimizer.hpp"
#include "lixvo/imu_monitor.hpp"
#include "lixvo/localization.hpp"
#include <Eigen/Cholesky>
#include <cmath>
#include <future>
#include <iostream>
#include <stdexcept>

using namespace lixvo;
#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while (0)

void transforms() {
  Pose local = Pose::Identity(), graph = Pose::Identity(), map = Pose::Identity();
  local.linear() = expSO3(Vec(.1, .2, -.3));
  local.translation() << 12., -4., 2.;
  graph.linear() = expSO3(Vec(-.1, .15, .7));
  graph.translation() << 11., -3., 2.5;
  map.linear() = expSO3(Vec(0., 0., 1.));
  map.translation() << 1., 2., 3.;
  CHECK((mapFromLocal(map, graph, local) * local).isApprox(map * graph));
  CHECK(mapFromLocal(map, local, local).isApprox(map));
  Windows windows;
  const auto transform = graph * local.inverse();
  for (int i = 0; i <= 9; ++i) {
    if (i == 2)
      windows.rebase(transform);
    auto output = windows.push({i * 100000000LL, i < 2 ? local : graph, {Vec(1.01, .01, .01)}});
    if (i == 9) {
      CHECK(output.size() == 1 && output[0].frames.size() == 9);
      CHECK(output[0].odom.isApprox(graph) && output[0].cloud.size() == 1);
      CHECK(output[0].cloud.front().isApprox(Vec(1.01, .01, .01)));
    }
  }
  MeasurementTime t{second, 100 * second};
  CHECK(t.age(3 * second, 101 * second) == 2 * second);
  CHECK(t.age(second, 103 * second) == 3 * second);
}
void transitions() {
  FrontendHealth health(0);
  auto state = [&](Time age, Time global, bool prior = false, bool timeout = false) {
    return localizationStatus(health.status(), true, false, age, global, false, prior, timeout,
                              false, false, 2 * second);
  };
  CHECK(!state(-1, -1).localValid);
  health.observe(0, 0, Pose::Identity());
  CHECK(state(0, -1).localValid && !state(0, -1).globalValid);
  CHECK(state(0, 0).globalValid && !state(0, 3 * second).globalValid);
  CHECK(!state(0, 0, true).globalValid && state(0, 0, true).localValid);
  CHECK(std::string(state(0, -1, true, true).state) == "LOST");
  CHECK(state(second / 2, 0).motionScale < 1. && !state(second, 0).localValid);
  health.timeout(second, "imu_gap");
  CHECK(!state(0, 0).localValid);
  for (int i = 1; i <= 5; ++i) {
    health.observe(second + i, i, Pose::Identity());
    CHECK(state(0, 0).localValid == (i == 5));
  }
}
void optimizer() {
  OptimizerGate gate;
  AsyncOptimizer::Result r{1, 0, 0, Pose::Identity(), State{}};
  auto accept = [&](Time t, Time age = 0) {
    r.solution->t = r.t = t;
    return gate.accept(r, t + age, 1);
  };
  CHECK(!accept(1) && !accept(2) && accept(3));
  CHECK(!accept(3) && !accept(2));
  r.solution->pose.translation().x() = .16;
  CHECK(!accept(4) && !gate.good);
  r.solution->pose = Pose::Identity();
  CHECK(!accept(5, gate.maxAge + 1));
  r.session = 2;
  CHECK(!accept(6));
  // Hold an in-flight completion across overflow and reset. No old results survive.
  std::promise<void> entered, resume;
  auto release = resume.get_future();
  AsyncOptimizer worker([&] {
    entered.set_value();
    release.wait();
    return Time(42);
  });
  State seed;
  worker.addImu({0, Vec::Zero(), Vec(0, 0, 9.80665)});
  worker.submit(seed, seed.pose);
  entered.get_future().wait();
  for (int i = 1; i <= 5; ++i) {
    seed.t = i;
    worker.addImu({i, Vec::Zero(), Vec(0, 0, 9.80665)});
    worker.submit(seed, seed.pose);
  }
  const auto depth = worker.depth();
  worker.reset();
  resume.set_value();
  CHECK(depth <= 4 && worker.dropped() >= 5 && worker.session() > 1 && worker.take().empty());
}
void uncertainty() {
  Mat6 noise = calibratedNoise();
  const Mat identity = Mat::Identity();
  auto transform = [&](Mat6 m) { return measurementNoise(m, identity, identity, Vec::UnitX()); };
  CHECK(!transform(Mat6::Zero()));
  Mat6 bad = noise;
  bad(2, 3) = .01;
  CHECK(!transform(bad));
  bad(3, 2) = .01;
  CHECK(!transform(bad));
  const auto shifted = transform(noise);
  CHECK(shifted && std::abs((*shifted)(1, 5) - .0009) < 1e-10);
  Filter filter;
  Imu m{0, Vec::Zero(), Vec(0, 0, 9.80665)};
  filter.start(0, Pose::Identity(), m);
  m.t = 5000000;
  CHECK(filter.predict(m));
  Pose p = Pose::Identity();
  p.translation() << .1, .1, 0.;
  noise(1, 1) = .5;
  const auto cov = poseCovariance(filter.current(), identity);
  const Eigen::VectorXd d = (Eigen::VectorXd(6) << .1, .1, 0., 0., 0., 0.).finished();
  CHECK(filter.lio(m.t, p, noise));
  CHECK(std::abs(filter.lioInnovation()->nis - d.dot((cov + noise).ldlt().solve(d))) < 1e-9);
  CHECK(filter.current().pose.translation().x() > 10 * filter.current().pose.translation().y());
  CHECK(twistCovariance(filter.current()).llt().info() == Eigen::Success);
  Mat rows;
  rows << 1, 0, .2, 0, 1, .2, -1, 0, .2;
  for (int i = 0; i < 3; ++i) {
    m.t += 5000000;
    CHECK(filter.predict(m));
    CHECK(filter.wheel({m.t, 3. * Vec::Unit(i), rows, .05}));
    const auto &info = *filter.wheelInnovation();
    CHECK(info.dimensions == 2 && info.rejectedRows == (1u << i));
    CHECK(filter.current().v.norm() < .01);
  }
  m.t += 5000000;
  CHECK(filter.predict(m));
  const auto before = filter.current();
  CHECK(filter.wheel({m.t, Vec::Constant(4.), rows, .05}));
  CHECK(filter.wheelInnovation()->dimensions == 0 && filter.current().cov.isApprox(before.cov));
}
void dualImu() {
  ImuMonitor monitor;
  monitor.lever = Vec::UnitX();
  monitor.gyroLimit = 1.01;
  monitor.push({0, Vec::UnitZ(), Vec::Zero()}, false);
  // w = 1.005 rad/s, alpha = 1 rad/s², including tangential and centripetal acceleration.
  monitor.push({5000000, 1.005 * Vec::UnitZ(), Vec(-1.005 * 1.005, 1., 0.)}, true);
  monitor.push({10000000, 1.01 * Vec::UnitZ(), Vec::Zero()}, false);
  CHECK(monitor.comparisons == 1 && monitor.saturations == 1);
  CHECK(monitor.gyroResidual.norm() < 1e-9 && monitor.accelResidual.norm() < 1e-9);
}
int main() try {
  transforms();
  transitions();
  optimizer();
  uncertainty();
  dualImu();
} catch (const std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
