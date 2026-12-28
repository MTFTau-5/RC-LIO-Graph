#include "lixvo/slam.hpp"
#include "lixvo/frontend_health.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <unistd.h>
using namespace lixvo;
#define CHECK(x) do { if (!(x)) throw std::runtime_error( \
    std::string(#x) + " at line " + std::to_string(__LINE__)); } while (0)

WindowConfig settings() {
  WindowConfig c;
  c.width = c.hop = 200000000;
  c.voxel = .1;
  c.range.maxRange = 30.;
  c.range.layered = true;
  return c;
}
Submap integrate(Windows &w, const Cloud &cloud, const Vec &origin = Vec::Zero()) {
  Submap result;
  for (int i = 0; i <= 2; ++i)
    for (auto &s : w.push({i * 100000000LL, Pose::Identity(), cloud, origin}))
      result = std::move(s);
  CHECK(result.frames.size() == 2);
  return result;
}
void layers() {
  auto c = settings();
  const Cloud points{{2.01, 0, 0}, {2.12, 0, 0}, {6.01, 0, 0}, {6.12, 0, 0},
                     {16.01, 0, 0}, {16.12, 0, 0}, {27.01, 0, 0}, {27.12, 0, 0}};
  Windows w(c);
  CHECK(integrate(w, points).cloud.size() == 5);
  const std::array<size_t, 4> expected{2, 1, 1, 1};
  CHECK(w.bandPoints == expected);
  c.range.layered = false;
  Windows uniform(c);
  CHECK(integrate(uniform, points).cloud.size() == 8);
  c.range.layered = true;
  c.range.maxRange = 25.;
  Windows limited(c);
  auto bad = points;
  bad.emplace_back(std::numeric_limits<double>::quiet_NaN(), 0, 0);
  CHECK(integrate(limited, bad).cloud.size() == 4);
  CHECK(limited.clippedPoints == 6 && limited.invalidPoints == 3);
  CHECK(limited.bandPoints[3] == 0);
  CHECK(c.range.band(Vec(4.999, 0, 0)) == 0 && c.range.band(Vec(5, 0, 0)) == 1);
  CHECK(c.range.band(Vec(0, 0, 12)) == 2 && c.range.band(Vec(0, 0, 25)) == 3);
  c.range.layered = false;
  Windows boundary(c);
  CHECK(integrate(boundary, {{25, 0, 0}, {25.001, 0, 0}}).cloud.size() == 1);
}
void scanReferenceFrame() {
  auto c = settings();
  c.range.maxRange = 25.;
  const Vec origin(30, -5, 2);
  const Mat tilt = expSO3(Vec(.6, -.2, .3));
  Windows shifted(c);
  auto s = integrate(shifted, {origin + tilt * Vec(20, 0, 0)}, origin);
  CHECK(s.cloud.size() == 1 && shifted.bandPoints[2] == 1 && !shifted.clippedPoints);
  CHECK((s.cloud.front() - origin - tilt * Vec(20, 0, 0)).norm() < 1e-9);
  Windows moving(c);
  for (int i = 0; i <= 2; ++i) {
    Pose p = Pose::Identity();
    p.translation().x() = -.1 * i;
    for (const auto &map : moving.push({i * 100000000LL, p, {{24.99, 0, 0}}})) {
      CHECK(!map.cloud.empty());
      for (const auto &point : map.cloud)
        CHECK(point.norm() > 25.);
    }
  }
  CHECK(!moving.clippedPoints);
}
void validation() {
  auto rejects = [](const WindowConfig &c) {
    try { Windows w(c); } catch (const std::invalid_argument &) { return true; }
    return false;
  };
  for (double bad : {0., -1., 501., std::numeric_limits<double>::infinity(),
                     std::numeric_limits<double>::quiet_NaN()}) {
    auto c = settings();
    c.range.maxRange = bad;
    CHECK(rejects(c));
  }
  auto c = settings();
  c.range.breaks = {12, 5, 25};
  CHECK(rejects(c));
  c = settings();
  c.range.voxelScale = {1, 2, 1, 6};
  CHECK(rejects(c));
  c.range.voxelScale = {1, 2, 4, 51};
  CHECK(rejects(c));
  c = settings();
  c.voxel = 1.;
  CHECK(rejects(c));
  c.range.layered = false;
  CHECK(!rejects(c));
}
Submap farScene() {
  Submap m;
  m.start = second;
  m.end = 2 * second;
  m.frames = {second, second + 100000000};
  for (int x = -55; x <= 55; ++x)
    for (int y = -55; y <= 55; ++y)
      m.cloud.emplace_back(20. + .07 * x, .07 * y, 0.);
  for (int i = -1; i <= 1; ++i)
    for (int j = -1; j <= 1; ++j)
      for (int k = 1; k <= 38; ++k)
        m.cloud.emplace_back(20. + 1.81 * i + .2, 1.83 * j + .2, k * .1);
  for (int u = -40; u <= 40; ++u)
    for (int v = 0; v <= 40; ++v) {
      m.cloud.emplace_back(23., u * .07, v * .075);
      m.cloud.emplace_back(20. + u * .07, 3., v * .075);
    }
  const Cloud patch = m.cloud;
  for (double yaw : {M_PI / 2., M_PI})
    for (const auto &p : patch)
      m.cloud.push_back(expSO3(Vec(0, 0, yaw)) * p);
  // Exercise the production 0.07/0.14/0.28/0.42 metre sampling policy.
  auto cfg = settings();
  cfg.voxel = .07;
  cfg.range.maxRange = 25.;
  Windows production(cfg);
  return integrate(production, m.cloud);
}
void descriptorsAndStorage() {
  auto m = farScene();
  CHECK(!m.cloud.empty());
  for (const auto &p : m.cloud)
    CHECK(p.norm() > 13.);
  Config c;
#if LIXVO_HAS_RESTRICTED_DESCRIPTORS
  c.context.range = 25.;
  c.context.rings = 25;
  c.context.longitudinal = c.context.lateral = 50;
  c.btcPlanes = 1;
  c.sparsePlaneSupport = true;
#endif
  auto f = extract(m, c);
#if LIXVO_HAS_RESTRICTED_DESCRIPTORS
  CHECK(!f.keys.empty() && !f.triangles.empty());
  CHECK(f.keys.size() <= size_t(c.keys) && f.triangles.size() <= size_t(c.triangles));
  CHECK(std::any_of(f.context.cc[0].bins.begin(), f.context.cc[0].bins.end(),
                    [](float h) { return h != 0; }));
  CHECK(std::any_of(f.context.pc[0].bins.begin(), f.context.pc[0].bins.end(),
                    [](float h) { return h != 0; }));
  CHECK(!geometryHealth(m, true).degraded());
  CHECK(geometryHealth(m, true).planes > geometryHealth(m, false).planes);
  Cloud floor;
  for (const auto &p : m.cloud)
    if (std::abs(p.z()) < .01)
      floor.push_back(p);
  CHECK(!verify({}, floor, {}, floor, c, Pose::Identity()));
  Pose known = Pose::Identity();
  known.translation() = Vec(.2, -.1, .05);
  known.linear() = expSO3(Vec(0, 0, .02));
  auto query = m;
  query.odom = known;
  for (auto &p : query.cloud)
    p = known.inverse() * p;
  const auto g = extract(query, c);
  const auto match = verify(f, m.cloud, g, query.cloud, c, known);
  CHECK(match && (match->z.translation() - known.translation()).norm() < .05 &&
        angle(known.inverse() * match->z) < .01);
  std::cout << "Distant scene after sampling: " << m.cloud.size() << " points, "
            << f.keys.size() << " BTC corners, " << f.triangles.size() << " triangles\n";
#endif
  Snapshot s;
  s.config = c;
  s.windows = settings();
  s.windows.range.breaks = {4., 11., 23.};
  s.windows.range.voxelScale = {1., 3., 5., 7.};
  s.nodes.push_back({0, m, f, Pose::Identity()});
  auto path = (std::filesystem::temp_directory_path() /
               ("lixvo-range-" + std::to_string(getpid()) + ".map")).string();
  s.save(path);
  char magic[6]{};
  std::ifstream(path, std::ios::binary).read(magic, sizeof magic);
  CHECK(std::string(magic, sizeof magic) == "LIXVO3");
  const auto loaded = Snapshot::load(path);
  std::filesystem::remove(path);
  CHECK(loaded.windows.range.maxRange == s.windows.range.maxRange);
  CHECK(loaded.windows.range.layered == s.windows.range.layered);
  CHECK(loaded.windows.range.breaks == s.windows.range.breaks);
  CHECK(loaded.windows.range.voxelScale == s.windows.range.voxelScale);
  CHECK(loaded.nodes.front().map.cloud == s.nodes.front().map.cloud);
  CHECK(loaded.config.context.range == c.context.range);
  CHECK(loaded.config.sparsePlaneSupport == c.sparsePlaneSupport);
}
void legacyMap(const char *path) {
  // Fixture written using the previous Config v2 / WindowConfig v0 serializers.
  const auto s = Snapshot::load(path);
  CHECK(s.version == 7 && s.nodes.size() == 1 && !s.config.legacy);
  CHECK(s.windows.range.maxRange == 13. && !s.windows.range.layered);
  CHECK(!s.config.sparsePlaneSupport && s.config.context.range == 12.);
  CHECK(s.config.context.rings == 12 && s.config.context.longitudinal == 24);
  CHECK(s.config.btcAdaptiveCorners && s.config.btcPostIcpInliers);
  CHECK(s.nodes.front().map.cloud.front().isApprox(Vec(2, 3, 4)));
}
int main(int argc, char **argv) try {
  CHECK(argc == 2);
  layers();
  scanReferenceFrame();
  validation();
  descriptorsAndStorage();
  legacyMap(argv[1]);
  std::cout << "Range sampling checks passed\n";
} catch (const std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
