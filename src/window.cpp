#include "lixvo/core.hpp"
#include <stdexcept>
#include <unordered_map>

namespace lixvo {
namespace {
struct Cell {
  Vec sum = Vec::Zero();
  int count = 0;
};
} // namespace
Cloud downsample(const Cloud &cloud, double leaf) {
  if (!(leaf >= 0.005 && leaf <= 5))
    throw std::invalid_argument("voxel size");
  std::unordered_map<uint64_t, Cell> cells;
  cells.reserve(cloud.size() / 2);
  for (const Vec &p : cloud) {
    if (!p.allFinite() || p.cwiseAbs().maxCoeff() >= 5000)
      continue;
    uint64_t key = 0;
    for (int i = 0; i < 3; i++)
      key = (key << 21) | (uint64_t(std::floor(p[i] / leaf) + 1048576));
    auto &c = cells[key];
    c.sum += p;
    ++c.count;
  }
  Cloud out;
  out.reserve(cells.size());
  for (auto &[key, c] : cells)
    out.emplace_back(c.sum / c.count);
  return out;
}
void RangeConfig::validate(double baseVoxel) const {
  if (!(maxRange > 0 && maxRange <= 500 && baseVoxel >= .005 && baseVoxel <= 1))
    throw std::invalid_argument("point cloud range or base voxel");
  double previous = 0.;
  for (double distance : breaks) {
    if (!(std::isfinite(distance) && distance > previous && distance <= 500))
      throw std::invalid_argument("range_breakpoints_m must contain three increasing distances");
    previous = distance;
  }
  previous = 1.;
  for (double scale : voxelScale) {
    if (!(std::isfinite(scale) && scale >= previous && (!layered || baseVoxel * scale <= 5.)))
      throw std::invalid_argument("range_voxel_scale must be nondecreasing, >= 1, with voxel <= 5m");
    previous = scale;
  }
}
size_t RangeConfig::band(const Vec &p) const {
  const double squared = p.squaredNorm();
  for (size_t i = 0; i < breaks.size(); ++i)
    if (squared < breaks[i] * breaks[i])
      return i;
  return breaks.size();
}
Windows::Windows(WindowConfig c) : cfg(c) {
  if (c.hop <= 0 || c.width < c.hop || c.gap <= 0 || c.width > 10 * second || c.hop < 1000000 ||
      !(c.voxel >= 0.005 && c.voxel <= 1) || !(c.path > 0 && c.turn > 0))
    throw std::invalid_argument("window parameters");
  cfg.range.validate(cfg.voxel);
}
std::vector<Submap> Windows::push(Scan scan) {
  std::vector<Submap> out;
  if (!frames.empty() && scan.t <= frames.back().t) {
    ++rejected;
    return out;
  }
  if (!scan.sensorOrigin.allFinite())
    throw std::invalid_argument("nonfinite point cloud sensor origin");
  // Gate in the deskewed scan frame, before inter-scan motion compensation.
  // A valid point can lie beyond maxRange in the later window frame.
  scan.points.erase(std::remove_if(scan.points.begin(), scan.points.end(), [&](const Vec &p) {
    if (!p.allFinite()) {
      ++invalidPoints;
      return true;
    }
    if ((p - scan.sensorOrigin).squaredNorm() > cfg.range.maxRange * cfg.range.maxRange) {
      ++clippedPoints;
      return true;
    }
    return false;
  }), scan.points.end());
  if (!frames.empty() && scan.t - frames.back().t > cfg.gap) {
    frames.clear();
    ++gaps;
  }
  if (frames.empty())
    next = scan.t + cfg.width;
  frames.push_back(std::move(scan));
  while (frames.back().t >= next) {
    // Last scan brackets the endpoint and is excluded at exact equality.
    const auto &a = frames[frames.size() - 2];
    const auto &b = frames.back();
    double u = double(next - a.t) / (b.t - a.t);
    Submap s;
    std::array<Cloud, 4> layers;
    s.end = next;
    s.start = next - cfg.width;
    s.odom.translation() = (1 - u) * a.odom.translation() + u * b.odom.translation();
    s.odom.linear() = Eigen::Quaterniond(a.odom.linear())
                          .slerp(u, Eigen::Quaterniond(b.odom.linear()))
                          .toRotationMatrix();
    double path = 0, turn = 0;
    Pose prev = s.odom;
    for (auto it = frames.rbegin() + 1; it != frames.rend() && it->t >= s.start; ++it) {
      Pose d = prev.inverse() * it->odom;
      path += d.translation().norm();
      turn += angle(d);
      if (path > cfg.path || turn > cfg.turn)
        break;
      prev = it->odom;
      s.frames.push_back(it->t);
      const Pose relative = s.odom.inverse() * it->odom;
      for (const auto &p : it->points) {
        if (cfg.range.layered)
          layers[cfg.range.band(p - it->sensorOrigin)].push_back(relative * p);
        else
          s.cloud.push_back(relative * p);
      }
    }
    std::reverse(s.frames.begin(), s.frames.end());
    bandPoints.fill(0);
    if (cfg.range.layered)
      for (size_t i = 0; i < layers.size(); ++i) {
        auto sampled = downsample(layers[i], cfg.voxel * cfg.range.voxelScale[i]);
        bandPoints[i] = sampled.size();
        s.cloud.insert(s.cloud.end(), sampled.begin(), sampled.end());
      }
    if (s.frames.size() >= 2 && !s.cloud.empty()) {
      s.start = s.frames.front();
      if (!cfg.range.layered) {
        s.cloud = downsample(s.cloud, cfg.voxel);
        bandPoints[0] = s.cloud.size();
      }
      if (!s.cloud.empty())
        out.push_back(std::move(s));
    } else
      ++rejected;
    next += cfg.hop;
    while (frames.size() > 1 && frames[1].t < next - cfg.width)
      frames.pop_front();
  }
  return out;
}
} // namespace lixvo
