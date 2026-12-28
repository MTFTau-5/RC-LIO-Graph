// Replay local odometry and body scans without reading any ground-truth files.
#include "lixvo/slam.hpp"
#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace fs = std::filesystem;
using namespace lixvo;
namespace {
Scan readScan(std::ifstream &file, int frame) {
  uint32_t count;
  double odom[3];
  if (!file.read(reinterpret_cast<char *>(&count), sizeof(count)) || count > 20000 ||
      !file.read(reinterpret_cast<char *>(odom), sizeof(odom)))
    throw std::runtime_error("bad frame header");
  std::vector<float> points(3 * count);
  if (!file.read(reinterpret_cast<char *>(points.data()), points.size() * sizeof(float)))
    throw std::runtime_error("truncated point data");
  Scan scan{(frame + 10) * (second / 10), Pose::Identity(), {}};
  scan.odom.translation() = Vec(odom[0], odom[1], 0);
  scan.odom.linear() = expSO3(Vec(0, 0, odom[2]));
  scan.points.reserve(count);
  for (size_t i = 0; i < points.size(); i += 3)
    scan.points.emplace_back(points[i], points[i + 1], points[i + 2]);
  return scan;
}
// Blind start benchmark. Only the scorer sees the reference trajectory.
void stress(const fs::path &dir, const std::string &name, int start, int stop) {
  const auto map = Snapshot::load((dir / "reference.map").string());
  std::ifstream input(dir / (name + ".bin"), std::ios::binary);
  constexpr int lap = 430;
  std::vector<Scan> route;
  for (int i = 0; i <= lap; ++i)
    route.push_back(readScan(input, i));
  // Each closed lap has a measured drift. Carry it through the wrap point.
  const Vec drift = route.back().odom.translation() - route.front().odom.translation();
  const Mat turn = route.back().odom.linear() * route.front().odom.linear().transpose();
  for (int i = start; i < stop; ++i) {
    const int offset = i * lap / 200;
    const Pose origin = route.at(offset).odom.inverse();
    Slam slam(map, {}, {true, true, true, true});
    Windows windows(map.windows);
    int fixes = 0;
    for (int k = 0; k <= lap && fixes < 3; ++k) {
      const int frame = (offset + k) % lap;
      auto scan = route[frame];
      scan.t = (10 + k) * (second / 10);
      if (offset + k >= lap) {
        scan.odom.translation() += drift;
        scan.odom.linear() = turn * scan.odom.linear();
      }
      scan.odom = origin * scan.odom;
      for (auto &window : windows.push(std::move(scan))) {
        const Pose pose = window.odom;
        slam.process(std::move(window));
        if (auto c = slam.correction()) {
          const Pose x = *c * pose;
          std::cout << offset << ',' << k << ',' << frame << ',' << x(0, 3) << ',' << x(1, 3)
                    << ',' << std::atan2(x(1, 0), x(0, 0)) << '\n';
          ++fixes;
        }
      }
    }
  }
}
void replay(const fs::path &dir, const std::string &name, Slam &slam, int limit = 0) {
  std::ifstream file(dir / (name + ".bin"), std::ios::binary);
  if (!file)
    throw std::runtime_error("missing input " + name);
  std::ofstream out(dir / (name + "_est.csv"));
  out.exceptions(std::ios::badbit | std::ios::failbit);
  out << "frame,points,nodes,loops,backend_ms,x,y,z,yaw\n" << std::setprecision(12);
  std::ofstream audit(dir / (name + "_audit.csv"));
  audit << "frame,searched,forward,reciprocal,ambiguous,gated,pending,far_in,far_kept,rank1,rank2,rank3,rank4,rank5\n";
  size_t farIn = 0, farKept = 0;
  const auto &map = slam.snapshot();
  Windows windows(map.windows);
  auto first = map.nodes.size();
  size_t edge = map.edges.size();
  int loops = 0, outputs = 0, localized = 0, start = -1;
  for (int frame = 0; file.peek() != EOF && (!limit || frame < limit); ++frame) {
    Scan scan = readScan(file, frame);
    for (const auto &point : scan.points)
      if (point.norm() > 13.) {
        ++farIn;
        farKept += point.norm() <= map.windows.range.maxRange;
      }
    for (auto &s : windows.push(std::move(scan))) {
      auto t = std::chrono::steady_clock::now();
      const auto local = s.odom;
      const auto size = s.cloud.size();
      slam.process(std::move(s));
      double ms =
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count();
      const auto &stats = slam.retrievalStats();
      audit << frame << ',' << stats.searched << ',' << stats.forwardRejected << ','
            << stats.reciprocalRejected << ',' << stats.ambiguous << ',' << stats.gated << ','
            << stats.pending << ',' << farIn << ',' << farKept;
      for (size_t k = 0; k < 5; ++k)
        audit << ',' << (k < stats.ranked.size() ? stats.ranked[k] / (second / 10) - 10 : -1);
      audit << '\n';
      while (edge < map.edges.size())
        loops += map.edges[edge++].loop;
      out << frame << ',' << size << ',' << map.nodes.size() - first << ',' << loops << ',' << ms;
      ++outputs;
      if (auto transform = slam.correction()) {
        ++localized;
        if (start < 0)
          start = frame;
        Pose est = *transform * local;
        out << ',' << est(0, 3) << ',' << est(1, 3) << ',' << est(2, 3) << ','
            << std::atan2(est(1, 0), est(0, 0));
      } else
        out << ",,,,";
      out << '\n';
    }
  }
  if (!outputs || map.nodes.size() == first)
    throw std::runtime_error("no usable submaps: " + name);
  size_t keys = 0, triangles = 0;
  for (size_t i = first; i < map.nodes.size(); ++i) {
    keys += map.nodes[i].features.keys.size();
    triangles += map.nodes[i].features.triangles.size();
  }
  auto n = map.nodes.size() - first;
  std::cout << name << " nodes=" << n << " average keys=" << double(keys) / n
            << " triangles=" << double(triangles) / n << " loops=" << loops << " outputs=" << localized
            << '/' << outputs << " first frame=" << start << std::endl;
}
} // namespace
int main(int argc, char **argv) try {
  if (argc == 6 && std::string(argv[1]) == "--stress") {
    std::cout << std::setprecision(12);
    stress(argv[2], argv[3], std::stoi(argv[4]), std::stoi(argv[5]));
    return 0;
  }
  if (argc < 2 || argc > 13)
    throw std::invalid_argument(
        "usage: lixvo_field DIRECTORY [summary resolution nms min_overlap candidates sc_height window_ms range_m mapping_frames adaptive guard]");
  fs::path dir(argv[1]);
  Config cfg;
  if (argc > 2)
    cfg.btcSummary = std::stoi(argv[2]);
  if (argc > 3)
    cfg.btcResolution = std::stod(argv[3]);
  if (argc > 4)
    cfg.btcNms = std::stod(argv[4]);
  if (argc > 5)
    cfg.minOverlap = std::stod(argv[5]);
  if (argc > 6)
    cfg.candidates = std::stoi(argv[6]);
  if (argc > 7)
    cfg.context.height = std::stod(argv[7]);
  WindowConfig window;
  if (argc > 8)
    window.width = std::stoi(argv[8]) * 1000000LL;
  if (argc > 9) {
    window.range.maxRange = std::stod(argv[9]);
    if (window.range.maxRange > 13) {
      window.range.layered = true;
      cfg.context.range = window.range.maxRange;
      cfg.context.rings = int(cfg.context.range);
      cfg.context.longitudinal = cfg.context.lateral = 2 * cfg.context.rings;
    }
  }
  const SlamOptions options{true, true, argc <= 11 || std::stoi(argv[11]) != 0,
                            argc <= 12 || std::stoi(argv[12]) != 0};
  Slam build(cfg, {}, window, true, options);
  replay(dir, "mapping", build, argc > 10 ? std::stoi(argv[10]) : 0);
  auto path = (dir / "reference.map").string();
  build.snapshot().save(path);
  for (auto name : {"north", "south", "east", "west", "holdout"}) {
    if (std::string(name) == "holdout" && !fs::exists(dir / "holdout.bin"))
      continue;
    Slam session(Snapshot::load(path), {}, options);
    replay(dir, name, session);
  }
} catch (std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
