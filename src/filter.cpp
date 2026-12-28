#include "lixvo/core.hpp"
#include <Eigen/Cholesky>
#include <Eigen/LU>
#include <stdexcept>

namespace lixvo {
namespace {
using Matrix = Eigen::MatrixXd;
Imu interpolate(const Imu &a, const Imu &b, Time t) {
  const double u = double(t - a.t) / (b.t - a.t);
  return {t, a.gyro + u * (b.gyro - a.gyro), a.accel + u * (b.accel - a.accel)};
}
State propagate(State x, const Imu &prev, const Imu &m) {
  const double dt = (m.t - x.t) * 1e-9;
  const Vec a = .5 * (prev.accel + m.accel) - x.ba;
  const Vec w = .5 * (prev.gyro + m.gyro) - x.bg;
  const Mat r = x.pose.linear() * expSO3(w * dt * 0.5);
  const Vec acc = r * a - Vec(0, 0, 9.80665);
  x.pose.translation() += dt * x.v + 0.5 * dt * dt * acc;
  x.v += dt * acc;
  x.pose.linear() = x.pose.linear() * expSO3(w * dt);
  x.t = m.t;
  // Right perturbation, [position, velocity, rotation, gyro bias, accel bias].
  Matrix f = Matrix::Identity(15, 15);
  f.block<3, 3>(0, 3) = Mat::Identity() * dt;
  f.block<3, 3>(3, 6) = -r * skew(a) * dt;
  f.block<3, 3>(3, 12) = -r * dt;
  f.block<3, 3>(0, 6) = .5 * dt * f.block<3, 3>(3, 6);
  f.block<3, 3>(0, 12) = .5 * dt * f.block<3, 3>(3, 12);
  f.block<3, 3>(6, 6) = expSO3(-w * dt);
  f.block<3, 3>(6, 9) = -Mat::Identity() * dt;
  x.cov = f * x.cov * f.transpose();
  const double noise[] = {0, 0.12, 0.01, 0.0001, 0.001};
  for (int k = 0; k < 15; k++)
    x.cov(k, k) += noise[k / 3] * noise[k / 3] * dt;
  return x;
}
double update(State &x, const Matrix &h, const Eigen::VectorXd &residual, Matrix noise,
              double gate) {
  Matrix s = h * x.cov * h.transpose() + noise;
  auto factor = s.ldlt();
  const double nis = residual.dot(factor.solve(residual));
  if (nis > gate) {
    noise *= nis / gate;
    factor.compute(h * x.cov * h.transpose() + noise);
  }
  Matrix k = factor.solve(h * x.cov).transpose();
  Eigen::VectorXd d = k * residual;
  x.pose.translation() += d.head<3>();
  x.v += d.segment<3>(3);
  x.pose.linear() = x.pose.linear() * expSO3(d.segment<3>(6));
  x.bg += d.segment<3>(9);
  x.ba += d.tail<3>();
  Matrix a = Matrix::Identity(15, 15) - k * h;
  x.cov = a * x.cov * a.transpose() + k * noise * k.transpose();
  Matrix reset = Matrix::Identity(15, 15);
  reset.block<3, 3>(6, 6) -= 0.5 * skew(d.segment<3>(6));
  x.cov = reset * x.cov * reset.transpose();
  return nis;
}
} // namespace
std::optional<Mat6> measurementNoise(const Mat6 &ros, const Mat &mount, const Mat &body,
                                     const Vec &lever) {
  // ROS fixed axes [m,rad]. Reject missing, nonsymmetric and non-SPD reports.
  if (!ros.allFinite() || !ros.isApprox(ros.transpose(), 1e-7) ||
      ros.diagonal().minCoeff() < 1e-10 || ros.diagonal().head<3>().maxCoeff() > 100. ||
      ros.diagonal().tail<3>().maxCoeff() > 10. || ros.llt().info() != Eigen::Success)
    return {};
  Mat6 j = Mat6::Zero();
  j.topLeftCorner<3, 3>() = mount;
  j.topRightCorner<3, 3>() = -skew(body * lever) * mount;
  j.bottomRightCorner<3, 3>() = body.transpose() * mount;
  return j * ros * j.transpose();
}
Mat6 poseCovariance(const State &x, const Mat &parent) {
  Matrix h = Matrix::Zero(6, 15);
  h.block<3, 3>(0, 0) = parent;
  h.block<3, 3>(3, 6) = parent * x.pose.linear();
  return h * x.cov * h.transpose();
}
Mat6 twistCovariance(const State &x) {
  Matrix h = Matrix::Zero(6, 15);
  h.block<3, 3>(0, 3) = x.pose.linear().transpose();
  h.block<3, 3>(0, 6) = skew(x.pose.linear().transpose() * x.v);
  h.block<3, 3>(3, 9) = -Mat::Identity();
  Mat6 out = h * x.cov * h.transpose();
  out.diagonal().tail<3>().array() += .01 * .01;
  return out;
}
void Filter::start(Time t, const Pose &pose, Imu first) {
  history.clear();
  lastLio.reset();
  lastWheel.reset();
  first.t = t;
  State x;
  x.t = t;
  x.pose = pose;
  history.push_back({first, x, {}, {}});
}
bool Filter::predict(Imu m) {
  if (history.empty() || m.t <= current().t || m.t - current().t > 30000000 || !m.gyro.allFinite() ||
      !m.accel.allFinite())
    return false;
  history.push_back({m, propagate(current(), history.back().imu, m), {}, {}});
  while (history.size() > 1 && history[1].x.t < m.t - 2 * second)
    history.pop_front();
  return true;
}
std::optional<State> Filter::stateAt(Time t) const {
  if (history.empty() || t < history.front().x.t || t > current().t)
    return {};
  auto i =
      std::lower_bound(history.begin(), history.end(), t, [](auto &a, Time b) { return a.x.t < b; });
  if (i->x.t == t)
    return i->x;
  const auto &prev = *(i - 1);
  return propagate(prev.x, prev.imu, interpolate(prev.imu, i->imu, t));
}
std::optional<Vec> Filter::angularVelocityAt(Time t) const {
  const auto it = std::lower_bound(history.begin(), history.end(), t,
                                   [](const Record &r, Time t) { return r.x.t < t; });
  if (it == history.end() || it->x.t != t)
    return {};
  return it->imu.gyro - it->x.bg;
}
std::optional<Pose> Filter::at(Time t) const {
  auto state = stateAt(t);
  if (!state)
    return {};
  return state->pose;
}
bool Filter::wheel(const Wheel &w) {
  if (!(w.sigma > 0) || !std::isfinite(w.sigma) || !w.geometry.allFinite() ||
      !w.offset.allFinite() || !w.speed.allFinite() ||
      w.geometry.fullPivLu().rcond() < 1e-4 || !w.geometry.fullPivLu().isInvertible())
    return false;
  return correct(w.t, nullptr, &w);
}
bool Filter::correct(Time t, const Pose *pose, const Wheel *wheel, const Mat6 &noise) {
  if (history.empty() || t <= history.front().x.t || t > current().t)
    return false;
  if (pose) {
    if (!pose->matrix().allFinite() || !noise.allFinite() || !noise.isApprox(noise.transpose()) ||
        noise.llt().info() != Eigen::Success)
      return false;
    const auto prior = stateAt(t);
    if (!prior)
      return false;
    Eigen::AngleAxisd rotation(prior->pose.linear().transpose() * pose->linear());
    const Vec dp = pose->translation() - prior->pose.translation();
    const Vec dr = rotation.axis() * rotation.angle();
    // FAST-LIO outliers must not be replayed through the full IMU history.
    if (!dp.allFinite() || !dr.allFinite() || dp.norm() > 1.0 || dr.norm() > .44)
      return false;
  }
  auto it =
      std::lower_bound(history.begin(), history.end(), t, [](auto &a, Time b) { return a.x.t < b; });
  if (it->x.t != t) {
    Imu m = interpolate((it - 1)->imu, it->imu, t);
    it = history.insert(it, Record{m, State{}, {}, {}});
  }
  if ((pose && it->lio) || (wheel && it->wheel))
    return false;
  if (pose) {
    it->lio = *pose;
    it->noise = noise;
  }
  if (wheel)
    it->wheel = *wheel;
  // Replay later observations as well as all intervening IMU intervals.
  for (; it != history.end(); ++it) {
    auto &x = it->x;
    x = propagate((it - 1)->x, (it - 1)->imu, it->imu);
    if (it->lio) {
      Matrix h = Matrix::Zero(6, 15);
      h.block<3, 3>(0, 0) = h.block<3, 3>(3, 6) = Mat::Identity();
      Eigen::AngleAxisd a(x.pose.linear().transpose() * it->lio->linear());
      Eigen::VectorXd d(6);
      d << it->lio->translation() - x.pose.translation(), a.axis() * a.angle();
      const double nis = update(x, h, d, it->noise, 25.);
      if (!lastLio || x.t >= lastLio->t)
        lastLio = Innovation{x.t, nis, 6};
    }
    if (it->wheel) {
      auto &w = *it->wheel;
      Vec v = x.pose.linear().transpose() * x.v;
      Matrix h = Matrix::Zero(3, 15);
      h.block<2, 3>(0, 3) = x.pose.linear().transpose().topRows<2>();
      h.block<2, 3>(0, 6) = skew(v).topRows<2>();
      const Vec omega = it->imu.gyro - x.bg;
      v += omega.cross(w.offset);
      h.block<2, 3>(0, 9) = skew(w.offset).topRows<2>();
      h(2, 11) = -1;
      v.z() = omega.z();
      // Keep observable rows only. No inversion of a partial wheel geometry.
      const Matrix model = w.geometry * h;
      const Vec residual = w.speed - w.geometry * v;
      const double variance = w.sigma * w.sigma;
      const Matrix s = model * x.cov * model.transpose();
      Matrix rows(3, 15);
      Eigen::VectorXd values(3);
      Innovation info{x.t};
      for (int i = 0; i < 3; ++i) {
        if (std::abs(residual[i]) > 2. || residual[i] * residual[i] > 25 * (s(i, i) + variance)) {
          info.rejectedRows |= 1u << i;
          continue;
        }
        rows.row(info.dimensions) = model.row(i);
        values[info.dimensions++] = residual[i];
      }
      const int n = info.dimensions;
      if (n)
        info.nis = update(x, rows.topRows(n), values.head(n), Matrix::Identity(n, n) * variance,
                          n == 3 ? 16.3 : n == 2 ? 13.8 : 10.8);
      if (!lastWheel || x.t >= lastWheel->t)
        lastWheel = info;
    }
  }
  return true;
}
} // namespace lixvo
