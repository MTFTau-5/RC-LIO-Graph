#pragma once
#include "frontend_health.hpp"

namespace lixvo {
// Elapsed time since receipt and elapsed sensor time are independent lower
// bounds. Recorded sensors can have an arbitrary epoch relative to ROS time.
struct MeasurementTime {
  std::optional<Time> stamp;
  Time received = 0;
  Time age(Time sensor, Time now) const {
    return stamp ? std::max<Time>({0, sensor - *stamp, now - received}) : -1;
  }
};
struct LocalizationStatus {
  const char *state, *reason;
  bool localValid = false, globalValid = false;
  double motionScale = 0.;
};
inline LocalizationStatus localizationStatus(const FrontendHealth::Status &health, bool initialized,
                                             bool imuLost, Time lioAge, Time globalAge,
                                             bool geometryFault, bool seekingMap, bool timedOut,
                                             bool fallback, bool slipping, Time globalTimeout) {
  using Level = FrontendHealth::Level;
  if (imuLost)
    return {"LOST", "imu_timeout"};
  if (health.level == Level::Lost || lioAge >= second) {
    if (health.good && lioAge >= 0 && lioAge < 300000000)
      return {"RELOCALIZING", "confirming_local"};
    return {"LOST", lioAge >= second ? "lio_timeout" : health.reason};
  }
  if (!initialized || lioAge < 0)
    return {"INIT", "waiting_for_sensors"};
  const bool aligned = globalAge >= 0 && globalAge <= globalTimeout && !seekingMap;
  if (health.level == Level::Degraded || lioAge > 300000000 || geometryFault || slipping)
    return {"DEGRADED", health.level == Level::Degraded ? health.reason :
                        lioAge > 300000000 ? "lio_stale" : geometryFault ? "weak_geometry" : "wheel_slip",
            true, false, .25};
  if (seekingMap)
    return {timedOut ? "LOST" : "RELOCALIZING", timedOut ? "alignment_timeout" : "awaiting_map",
            true, false, .25};
  if (globalAge > globalTimeout)
    return {"DEGRADED", "global_stale", true, false, .25};
  return {"TRACKING", fallback ? "optimizer_fallback" : aligned ? "tracking" : "initializing_map",
          true, aligned, 1.};
}
// Use two poses interpolated at the same window end. Store the composed
// transform with the backend update so later optimizer results cannot alter it.
inline Pose mapFromLocal(const Pose &mapFromGraph, const Pose &graphPose, const Pose &localPose) {
  return mapFromGraph * graphPose * localPose.inverse();
}
} // namespace lixvo
