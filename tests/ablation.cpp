// Section 13.2. This executable never opens ground truth. Full arms build
// a new survey from frozen scans. Query-only controls reuse a named survey.
#include "lixvo/frontend_health.hpp"
#include <tuple>
#include "lixvo/slam.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace lixvo;
namespace fs = std::filesystem;
namespace {
struct Arm {
  std::string name;
  SlamOptions opts{true, true, true, true};
  Config cfg;
  bool aided = false;
  explicit Arm(const std::string &id) : name(id) {
    cfg.keyDistance = .30;
    cfg.roi = id != "no_roi" && id != "cap_no_roi";
    cfg.btcAdaptiveCorners = id != "no_fill";
    cfg.btcPostIcpInliers = id != "no_recount";
    opts.localIcpRegularization = id != "no_reg";
    opts.btcCoarseRegistration = id != "no_coarse" && id != "sparse_off";
    opts.loopAdaptiveCovariance = id != "loop00" && id != "loop01";
    opts.loopLongBaselineGuard = id != "loop00" && id != "loop10";
    aided = id == "sparse_on" || id == "sparse_off" || id == "sparse_query_off";
    if (id == "split" || id == "sparse_split" || id == "tuned")
      opts.btcCoarseMapping = false;
    if (id == "guarded")
      opts.coarseMappingAgreement = .10;
    if (id == "strict" || id == "sparse_strict")
      opts.coarseMappingAgreement = .07;
    aided = aided || id == "sparse_split" || id == "sparse_strict";
    if (aided)
      cfg.triangles = 2;
    if (id == "cap_roi" || id == "cap_no_roi")
      cfg.keys = 16;
  }
};

// A separate incremental graph per weighting rule. Copy only the baseline's
// topology, measurements and initialization. Never call retrieval or ICP here.
struct Fixed {
  Arm arm;
  Graph graph;
  std::vector<Node> nodes;
  std::vector<Edge> edges;
  size_t first = 0;
  explicit Fixed(const std::string &name) : arm(name) {}
  void load(const Fixed &survey, const Fixed &baseline) {
    edges = survey.edges;
    nodes = survey.nodes;
    first = nodes.size();
    for (size_t i = 0; i < first; ++i)
      nodes[i].global = baseline.nodes.at(i).global;
    graph.update(nodes, edges, true);
  }
  LoopNoise append(const Slam &slam, const WindowAudit &audit, const Pose &seed,
                   const std::vector<Pose> &before, bool rebuild) {
    const auto &map = slam.snapshot();
    const auto &last = map.nodes.back();
    if (nodes.size()+1 != map.nodes.size())
      throw std::logic_error("missing frozen keyframe");
    nodes.push_back({last.session, {}, {}, seed});
    nodes.back().map.odom = last.map.odom;
    LoopNoise noise;
    for (size_t k = edges.size(); k < map.edges.size(); ++k) {
      Edge e = map.edges[k];
      if (e.loop || e.localRegistration()) {
        e.covariance = audit.rawCovariance;
        if (e.loop)
          noise = adjustLoopCovariance(e, last.map.odom, slam.loopSupport(), map.config, arm.opts);
        else if (arm.opts.localIcpRegularization)
          e.covariance.diagonal().array() += 1.;
        if (arm.name == "all" && !e.covariance.isApprox(map.edges[k].covariance))
          throw std::logic_error("baseline covariance mismatch");
      }
      edges.push_back(e);
    }
    if (rebuild) {
      // The first cross-session loop replaces the temporary prior. Use the
      // identical pre-solve baseline poses in every arm, also on this rebuild.
      const Edge &loop = edges.back();
      const Pose align = before.at(loop.i) * loop.z * seed.inverse();
      for (size_t k = 0; k < before.size(); ++k)
        nodes[k].global = before[k];
      for (size_t k = first; k < nodes.size(); ++k)
        nodes[k].global = align * nodes[k].global;
      for (size_t k = 0; k < edges.size(); ++k)
        edges[k].active = map.edges[k].active;
    }
    graph.update(nodes, edges, rebuild);
    if (arm.name == "all" && !nodes.back().global.isApprox(last.global, 1e-8))
      throw std::logic_error("baseline trajectory mismatch");
    return noise;
  }
};

std::ofstream output(const fs::path &folder, const char *file, const char *header) {
  std::ofstream out(folder/file);
  out.exceptions(std::ios::failbit | std::ios::badbit);
  out << std::setprecision(16) << header << '\n';
  return out;
}
struct Logs {
  std::ofstream poses, features, candidates, corners;
  explicit Logs(const fs::path &dir)
      : poses(output(dir, "poses.csv", "route,weight,t,valid,x,y,z,yaw,key,kind,i,j,baseline,rho,support_add,direction_add,pull_xy,pull_yaw,zx,zy,zyaw,coarse_pair,agreement_m,innovation_m")),
        features(output(dir, "features.csv", "route,t,key,strong,added,attempts,seeds,proposed,confirmed,rank1,rank2,rank3,rank4,rank5")),
        candidates(output(dir, "candidates.csv", "route,t,target,coarse,overlap,seed_f,seed_r,post_f,post_r,distributed,accepted")),
        corners(output(dir, "corners.csv", "route,t,x,y,z,bits,added")) {}
};
Scan readScan(std::ifstream &stream) {
  Scan scan;
  uint32_t n;
  double x[7];
  stream.read(reinterpret_cast<char *>(&scan.t), sizeof(scan.t));
  stream.read(reinterpret_cast<char *>(&n), sizeof(n));
  stream.read(reinterpret_cast<char *>(x), sizeof(x));
  if (!stream || !n || n > 1000000)
    throw std::runtime_error("invalid scan header");
  scan.odom.translation() = Eigen::Map<Vec>(x);
  scan.odom.linear() = Eigen::Quaterniond(x[3], x[4], x[5], x[6]).normalized().toRotationMatrix();
  std::vector<float> points(3*n);
  if (!stream.read(reinterpret_cast<char *>(points.data()), points.size()*sizeof(float)))
    throw std::runtime_error("truncated scan");
  for (size_t i = 0; i < points.size(); i += 3)
    scan.points.emplace_back(points[i], points[i+1], points[i+2]);
  return scan;
}
using Variants = std::vector<std::unique_ptr<Fixed>>;
Variants replay(const fs::path &dir, const std::string &route, Slam &slam, Logs &log,
                const std::string &arm, const Variants &survey = {}) {
  const auto &map = slam.snapshot();
  const size_t first = map.nodes.size();
  Variants variants;
  if (arm == "all" || arm == "grid" || arm == "split" || arm == "strict") {
    auto add = [&](const std::string &id, double support, double direction) {
      auto test = std::make_unique<Fixed>(id);
      test->arm.opts.loopSupportScale = support;
      test->arm.opts.loopDirectionScale = direction;
      if (first)
        test->load(*survey.at(variants.size()), *survey.front());
      variants.push_back(std::move(test));
    };
    add("all", 1., 1.);
    if (arm == "all") {
      for (const char *id : {"no_reg", "loop00", "loop01", "loop10"})
        add(id, 1., 1.);
    } else {
      // Names encode percent of the original normalized variance additions.
      for (int a : {0, 25, 100, 400})
        for (int b : {0, 25, 100, 400})
          if (a != 100 || b != 100)
            add(std::to_string(a) + "_" + std::to_string(b), a / 100., b / 100.);
    }
  }
  Windows windows(map.windows);
  std::ifstream file(dir/(route+".scans"), std::ios::binary);
  if (!file)
    throw std::runtime_error("missing input " + route);
  unsigned weak = 0;
  while (file.peek() != EOF) {
    for (auto &s : windows.push(readScan(file))) {
      weak = geometryHealth(s).degraded() ? weak+1 : 0;
      if (weak >= 3 || s.cloud.size() < 60)
        continue;
      const Time t = s.end;
      const Pose odom = s.odom;
      const bool unaligned = first && !slam.correction();
      Pose seed = odom;
      if (map.nodes.size() > first) {
        const auto &prev = map.nodes.back();
        Pose d = prev.map.odom.inverse() * odom;
        seed = prev.global * d;
      }
      std::vector<Pose> before;
      if (unaligned && !variants.empty())
        for (const auto &node : map.nodes)
          before.push_back(node.global);
      WindowAudit a;
      const bool key = slam.process(std::move(s), &a);
      const auto &e = map.edges.back();
      const bool loop = key && e.loop;
      const auto &c = slam.coarseStats();
      log.features << route << ',' << t << ',' << key << ',' << a.strong << ','
                   << a.corners.size()-a.strong << ',' << c.attempts << ',' << c.seeds << ','
                   << c.proposed << ',' << c.confirmed;
      for (size_t i = 0; i < 5; ++i)
        log.features << ',' << (i < a.blindRanking.size() ? a.blindRanking[i] : -1);
      log.features << '\n';
      for (size_t k = 0; k < a.corners.size(); ++k) {
        const auto &p = a.corners[k];
        log.corners << route << ',' << t << ',' << p.p.x() << ',' << p.p.y() << ',' << p.p.z()
                    << ',' << p.bits << ',' << (k >= a.strong) << '\n';
      }
      for (const auto &m : a.candidates) {
        const auto &v = m.support;
        log.candidates << route << ',' << t << ',' << m.target << ',' << m.coarse << ',' << m.overlap
                       << ',' << v.forwardSeed << ',' << v.reverseSeed << ',' << v.forward << ',' << v.reverse
                       << ',' << v.distributed << ',' << (loop && m.target == e.i && m.coarse == c.proposed) << '\n';
      }
      auto record = [&](const std::string &id, const Pose &x, const LoopNoise &noise, const Pose &prediction) {
        const char *kind = loop ? "loop" : key && e.localRegistration() ? "local" : "other";
        const Pose delta = prediction.inverse()*x;
        log.poses << route << ',' << id << ',' << t << ',' << bool(slam.correction()) << ','
                  << x(0,3) << ',' << x(1,3) << ',' << x(2,3) << ',' << std::atan2(x(1,0),x(0,0))
                  << ',' << key << ',' << kind << ',' << (key ? e.i : -1) << ',' << (key ? e.j : -1)
                  << ',' << noise.baseline << ',' << noise.yawLateralCorrelation << ','
                  << noise.supportVariance << ',' << noise.directionVariance << ','
                  << delta.translation().head<2>().norm() << ',' << std::atan2(delta(1,0),delta(0,0))
                  << ',' << e.z(0,3) << ',' << e.z(1,3) << ',' << std::atan2(e.z(1,0),e.z(0,0))
                  << ',' << (loop && c.confirmed) << ',' << a.agreement << ',' << a.innovation << '\n';
      };
      record("full", key ? map.nodes.back().global : seed, slam.loopNoise(), seed);
      for (auto &test : variants) {
        Pose predicted = odom;
        if (test->nodes.size() > first) {
          const auto &prev = test->nodes.back();
          predicted = prev.global * (prev.map.odom.inverse()*odom);
        }
        LoopNoise noise;
        if (key)
          noise = test->append(slam, a, seed, before, unaligned && loop);
        const auto &last = test->nodes.back();
        record(test->arm.name, last.global * (last.map.odom.inverse()*odom), noise, predicted);
      }
    }
  }
  if (map.nodes.size() <= first)
    throw std::runtime_error("no usable windows");
  return variants;
}
} // namespace
int main(int argc, char **argv) try {
  if (argc != 4 && argc != 6)
    throw std::invalid_argument("usage: lixvo_ablation INPUT OUTPUT ARM [SUPPORT DIRECTION]");
  const fs::path dir(argv[1]), out(argv[2]);
  fs::create_directories(out);
  Arm arm(argv[3]);
  if (argc == 6) {
    if (arm.name != "tuned" && arm.name != "sparse_split" && arm.name != "weighted")
      throw std::invalid_argument("use tuned, sparse_split or weighted for explicit scales");
    arm.opts.loopSupportScale = std::stod(argv[4]);
    arm.opts.loopDirectionScale = std::stod(argv[5]);
  }
  Logs logs(out);
  WindowConfig windows;
  windows.path = 3.;
  const bool shared = arm.name == "coarse_query_off" || arm.name == "sparse_query_off";
  const auto file = (shared ? out.parent_path()/(arm.aided ? "sparse_on" : "all")/"reference.map"
                            : out/"reference.map").string();
  Variants survey;
  if (shared) {
    arm.opts.btcCoarseRegistration = false;
  } else {
    Slam build(arm.cfg, {}, windows, true, arm.opts);
    survey = replay(dir, "mapping", build, logs, arm.name);
    build.snapshot().save(file);
  }
  // Nominal zone priors deliberately offset by about 1 m and 10 degrees.
  for (auto [route, x, y, yaw] : {std::tuple{"north", .7, 8.7, 190.}, {"south", .7, 0., 190.},
                                  {"east", 5.6, 4.5, 100.}, {"west", -3.6, 4.6, 100.}}) {
    Relocalization prior;
    if (arm.aided) {
      Pose p = Pose::Identity();
      p.translation() << x, y, 0.;
      p.linear() = expSO3(Vec(0., 0., yaw*M_PI/180.));
      prior.mapFromOdom = p;
    }
    Slam session(Snapshot::load(file), prior, arm.opts);
    replay(dir, route, session, logs, arm.name, survey);
  }
} catch (const std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
