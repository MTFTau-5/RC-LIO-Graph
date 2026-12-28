#pragma once
#include "core.hpp"

namespace lixvo {
// Both input streams are in body axes and SI units. No feedback into the ESKF.
class ImuMonitor {
  std::deque<Imu> reference, external;
  void match() {
    while (reference.size() >= 2 && !external.empty()) {
      const auto &a = reference[0], &b = reference[1], &m = external.front();
      if (b.t < m.t) {
        reference.pop_front();
        continue;
      }
      if (a.t <= m.t && b.t - a.t <= 30000000) {
        const double u = double(m.t - a.t) / (b.t - a.t);
        const Vec w = a.gyro + u * (b.gyro - a.gyro);
        const Vec alpha = (b.gyro - a.gyro) * (double(second) / (b.t - a.t));
        const Vec acc = a.accel + u * (b.accel - a.accel) + alpha.cross(lever) + w.cross(w.cross(lever));
        gyroResidual = m.gyro - w;
        accelResidual = m.accel - acc;
        stamp = m.t;
        ++comparisons;
        if (previous && (m.accel - *previous).norm() > vibrationThreshold)
          ++vibrations;
        previous = m.accel;
      }
      external.pop_front();
    }
  }
  std::optional<Vec> previous;

public:
  Vec lever = Vec::Zero(), gyroResidual = Vec::Zero(), accelResidual = Vec::Zero();
  std::optional<Time> stamp;
  double gyroLimit = 0., accelLimit = 0., vibrationThreshold = 5.;
  size_t saturations = 0, vibrations = 0, comparisons = 0;
  void push(const Imu &m, bool isExternal) {
    auto &samples = isExternal ? external : reference;
    if ((!samples.empty() && samples.back().t >= m.t) || !m.accel.allFinite() || !m.gyro.allFinite())
      return;
    if ((gyroLimit > 0 && m.gyro.cwiseAbs().maxCoeff() >= gyroLimit) ||
        (accelLimit > 0 && m.accel.cwiseAbs().maxCoeff() >= accelLimit))
      ++saturations;
    samples.push_back(m);
    if (samples.size() > 400)
      samples.pop_front();
    match();
  }
};
} // namespace lixvo
