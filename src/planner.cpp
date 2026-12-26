#include "kinetra/planner.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <random>

namespace kinetra {
namespace {

double pointAabbDist2(const Vec3& p, const Vec3& h) {
  const Vec3 c = p.cwiseMax(-h).cwiseMin(h);
  return (p - c).squaredNorm();
}

double segmentAabbDist2(const Vec3& a, const Vec3& b, const Vec3& h) {
  auto f = [&](double t) { return pointAabbDist2(a + t * (b - a), h); };
  double lo = 0.0, hi = 1.0;
  for (int k = 0; k < 40; ++k) {
    const double m1 = lo + (hi - lo) / 3.0;
    const double m2 = hi - (hi - lo) / 3.0;
    if (f(m1) < f(m2)) hi = m2;
    else lo = m1;
  }
  return std::min({f(0.0), f(1.0), f(0.5 * (lo + hi))});
}

double segmentPointDist(const Vec3& a, const Vec3& b, const Vec3& p) {
  const Vec3 ab = b - a;
  const double l2 = ab.squaredNorm();
  const double t = l2 > 1e-18 ? std::max(0.0, std::min(1.0, (p - a).dot(ab) / l2)) : 0.0;
  return (a + t * ab - p).norm();
}

struct Tree {
  std::vector<VecN> q;
  std::vector<int> parent;
  int nearest(const VecN& x) const {
    int best = 0;
    double bd = std::numeric_limits<double>::infinity();
    for (int i = 0; i < static_cast<int>(q.size()); ++i) {
      const double d = (q[i] - x).squaredNorm();
      if (d < bd) { bd = d; best = i; }
    }
    return best;
  }
};

enum class ExtendStatus { Trapped, Advanced, Reached };

}  // namespace

CollisionChecker::CollisionChecker(const RobotSpec& robot, const SceneSpec& scene, double tool_radius)
    : robot_(robot), scene_(scene), kin_(robot), tool_radius_(tool_radius) {}

double CollisionChecker::clearance(const VecN& q, std::string* culprit) const {
  if (!q.allFinite()) {
    if (culprit) *culprit = "nonfinite_configuration";
    return -std::numeric_limits<double>::infinity();
  }
  const FkResult fk = kin_.forward(q);
  double best = std::numeric_limits<double>::infinity();
  auto note = [&](double d, const std::string& name) {
    if (d < best) {
      best = d;
      if (culprit) *culprit = name;
    }
  };
  for (int i = 0; i < kDof; ++i) {
    for (const Capsule& c : robot_.joints[i].capsules) {
      const Vec3 a = fk.link[i].act(c.a), b = fk.link[i].act(c.b);
      for (const auto& box : scene_.boxes) {
        if (box.name == "floor") continue;
        const Pose inv = box.pose.inverse();
        const Vec3 al = inv.act(a), bl = inv.act(b);
        const double dist = std::sqrt(segmentAabbDist2(al, bl, box.half)) - c.radius;
        note(dist, box.name);
      }
      for (const auto& s : scene_.spheres) {
        const double dist = segmentPointDist(a, b, s.center) - c.radius - s.radius;
        note(dist, s.name);
      }
    }
  }
  const Vec3 tc = fk.tcp.p;
  for (const auto& box : scene_.boxes) {
    if (box.name == "floor") continue;
    const Pose inv = box.pose.inverse();
    const Vec3 tl = inv.act(tc);
    note(std::sqrt(pointAabbDist2(tl, box.half)) - tool_radius_, box.name);
  }
  for (const auto& s : scene_.spheres) {
    note((tc - s.center).norm() - tool_radius_ - s.radius, s.name);
  }
  return best;
}

Planner::Planner(const RobotSpec& robot, const SceneSpec& scene, const PlannerConfig& cfg)
    : collision_(robot, scene), kin_(robot), cfg_(cfg) {}

bool Planner::segmentFree(const VecN& a, const VecN& b) const {
  if (!a.allFinite() || !b.allFinite()) return false;
  double max_dq = (b - a).cwiseAbs().maxCoeff();
  const int n = std::max(1, static_cast<int>(std::ceil(max_dq / cfg_.edge_resolution)));
  for (int k = 0; k <= n; ++k) {
    const double s = static_cast<double>(k) / n;
    if (collision_.colliding(a + s * (b - a), cfg_.safety_margin)) return false;
  }
  return true;
}

PlanResult Planner::plan(const VecN& q_start, const VecN& q_goal, const JointLimits& limits) const {
  using clock = std::chrono::steady_clock;
  const auto t0 = clock::now();
  PlanResult out;
  if (!q_start.allFinite() || !q_goal.allFinite()) {
    out.reason = "non-finite start or goal";
    return out;
  }
  const double cs = collision_.clearance(q_start), cg = collision_.clearance(q_goal);
  if (cs < cfg_.safety_margin) {
    out.reason = "start configuration in collision or within margin";
    return out;
  }
  if (cg < cfg_.safety_margin) {
    out.reason = "goal configuration in collision or within margin";
    return out;
  }
  auto finish = [&] {
    out.planning_ms = std::chrono::duration<double, std::milli>(clock::now() - t0).count();
    return out;
  };
  auto clamp = [&](const VecN& q) { return q.cwiseMax(limits.q_min).cwiseMin(limits.q_max); };
  const VecN qs = clamp(q_start), qg = clamp(q_goal);
  if ((qs - q_start).cwiseAbs().maxCoeff() > 1e-9 ||
      (qg - q_goal).cwiseAbs().maxCoeff() > 1e-9) {
    out.reason = "start or goal outside joint limits";
    return finish();
  }

  auto steer = [&](const VecN& from, const VecN& to, bool& reached) -> VecN {
    const VecN d = to - from;
    const double n = d.norm();
    if (n <= cfg_.step_size) { reached = true; return to; }
    reached = false;
    return VecN(from + (cfg_.step_size / n) * d);
  };
  auto extend = [&](Tree& tr, const VecN& target, int& added_idx) -> ExtendStatus {
    const int ni = tr.nearest(target);
    bool reached = false;
    const VecN qn = clamp(steer(tr.q[ni], target, reached));
    if (!segmentFree(tr.q[ni], qn)) { added_idx = -1; return ExtendStatus::Trapped; }
    tr.q.push_back(qn);
    tr.parent.push_back(ni);
    added_idx = static_cast<int>(tr.q.size()) - 1;
    return reached ? ExtendStatus::Reached : ExtendStatus::Advanced;
  };
  auto connect = [&](Tree& tr, const VecN& target, int& last_idx) -> bool {
    for (int k = 0; k < 200; ++k) {
      int idx = -1;
      const ExtendStatus st = extend(tr, target, idx);
      if (st == ExtendStatus::Trapped) { last_idx = -1; return false; }
      last_idx = idx;
      if (st == ExtendStatus::Reached) return true;
    }
    last_idx = -1;
    return false;
  };

  Tree ts, tg;
  ts.q.push_back(qs); ts.parent.push_back(-1);
  tg.q.push_back(qg); tg.parent.push_back(-1);
  std::mt19937_64 rng(cfg_.seed);
  std::uniform_real_distribution<double> uni(0.0, 1.0);
  bool found = false;
  int idx_s_connect = -1, idx_g_connect = -1;

  for (int it = 0; it < cfg_.max_iterations && !found; ++it) {
    out.iterations = it + 1;
    VecN sample;
    for (int i = 0; i < kDof; ++i) sample[i] = limits.q_min[i] + uni(rng) * (limits.q_max[i] - limits.q_min[i]);
    if (it % 2 == 0) {
      int is = -1;
      const ExtendStatus st = extend(ts, sample, is);
      if (st != ExtendStatus::Trapped) {
        int ig = -1;
        if (connect(tg, ts.q[is], ig)) {
          idx_s_connect = is; idx_g_connect = ig; found = true;
        }
      }
    } else {
      int ig = -1;
      const ExtendStatus st = extend(tg, sample, ig);
      if (st != ExtendStatus::Trapped) {
        int is = -1;
        if (connect(ts, tg.q[ig], is)) {
          idx_s_connect = is; idx_g_connect = ig; found = true;
        }
      }
    }
  }
  out.nodes = static_cast<int>(ts.q.size() + tg.q.size());
  if (!found) {
    out.reason = "RRT-Connect did not find a path within iteration budget";
    return finish();
  }

  std::vector<VecN> raw;
  for (int i = idx_s_connect; i >= 0; i = ts.parent[i]) raw.push_back(ts.q[i]);
  std::reverse(raw.begin(), raw.end());
  std::vector<VecN> tail;
  for (int i = idx_g_connect; i >= 0; i = tg.parent[i]) tail.push_back(tg.q[i]);
  for (const VecN& q : tail) {
    if ((q - raw.back()).norm() > 1e-9) raw.push_back(q);
  }

  // Deterministic shortcut smoothing while preserving collision freedom.
  std::vector<VecN> path = raw;
  std::mt19937_64 srng(cfg_.seed + 0x9e3779b97f4a7c15ULL);
  for (int k = 0; k < cfg_.shortcut_iterations && path.size() > 2; ++k) {
    const int n = static_cast<int>(path.size());
    std::uniform_int_distribution<int> pick(0, n - 1);
    int i = pick(srng), j = pick(srng);
    if (i > j) std::swap(i, j);
    if (j <= i + 1) continue;
    if (segmentFree(path[i], path[j])) path.erase(path.begin() + i + 1, path.begin() + j);
  }
  out.path = std::move(path);
  out.metrics = evaluate(out.path, limits);
  out.success = out.metrics.valid;
  if (!out.metrics.valid) out.reason = "planned path failed trajectory validation";
  return finish();
}

PathMetrics Planner::evaluate(const std::vector<VecN>& path, const JointLimits& limits) const {
  PathMetrics m;
  if (path.size() < 2) return m;
  JointTrajectory tr = JointTrajectory::fromPath(path, limits, 1.05);
  const double dt = 0.002;
  const TrajectoryReport rep = validate(tr, limits, dt, [&](const VecN& q) {
    return collision_.colliding(q, cfg_.safety_margin);
  });
  m.valid = rep.ok;
  m.max_vel_ratio = rep.max_vel_ratio;
  m.max_acc_ratio = rep.max_acc_ratio;
  m.min_joint_margin = std::max(0.0, rep.min_pos_margin);
  m.duration = tr.duration();
  m.min_clearance = std::numeric_limits<double>::infinity();
  m.min_manipulability = std::numeric_limits<double>::infinity();
  double sum_acc2 = 0.0;
  int n = 0;
  Vec3 prev_p;
  bool first = true;
  const int steps = std::max(1, static_cast<int>(std::ceil(tr.duration() / dt)));
  for (int k = 0; k <= steps; ++k) {
    const double t = std::min(k * dt, tr.duration());
    const JointSample s = tr.sample(t);
    m.min_clearance = std::min(m.min_clearance, collision_.clearance(s.q));
    m.min_manipulability = std::min(m.min_manipulability, kin_.manipulability(s.q));
    sum_acc2 += s.qdd.squaredNorm();
    m.joint_path_length += k == 0 ? 0.0 : (s.q - tr.sample(std::max(0.0, t - dt)).q).norm();
    const Vec3 p = kin_.tcpPose(s.q).p;
    if (!first) m.tcp_path_length += (p - prev_p).norm();
    prev_p = p;
    first = false;
    ++n;
  }
  m.smoothness_rms_accel = n > 0 ? std::sqrt(sum_acc2 / n) : 0.0;
  return m;
}

}  // namespace kinetra
