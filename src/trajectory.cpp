#include "kinetra/trajectory.hpp"

namespace kinetra {

JointLimits JointLimits::fromSpec(const RobotSpec& s, double vel_scale, double acc_scale) {
  JointLimits l;
  l.q_min = s.qMin(); l.q_max = s.qMax();
  l.qd_max = s.qdMax() * vel_scale;
  l.qdd_max = s.qdMax() * acc_scale;
  return l;
}

void minJerk(double tau, double& s, double& sd, double& sdd) {
  tau = std::max(0.0, std::min(1.0, tau));
  const double t2 = tau * tau, t3 = t2 * tau;
  s = 10 * t3 - 15 * t3 * tau + 6 * t3 * t2;
  sd = 30 * t2 - 60 * t3 + 30 * t3 * tau;
  sdd = 60 * tau - 180 * t2 + 120 * t3;
}

JointTrajectory JointTrajectory::fromPath(const std::vector<VecN>& path, const JointLimits& lim, double margin) {
  JointTrajectory tr;
  if (path.size() < 2) return tr;
  tr.wp_ = path;
  tr.times_.assign(1, 0.0);
  for (size_t k = 0; k + 1 < path.size(); ++k) {
    const VecN d = (path[k + 1] - path[k]).cwiseAbs();
    double T = 0.05;
    for (int i = 0; i < kDof; ++i) {
      // quintic min-jerk peak velocity 1.875 d/T, peak acceleration 5.7735 d/T^2
      T = std::max(T, margin * 1.875 * d[i] / lim.qd_max[i]);
      T = std::max(T, std::sqrt(margin * 5.7735 * d[i] / lim.qdd_max[i]));
    }
    tr.times_.push_back(tr.times_.back() + T);
  }
  return tr;
}

JointSample JointTrajectory::sample(double t) const {
  JointSample out;
  if (wp_.empty()) { out.q = out.qd = out.qdd = VecN::Zero(); return out; }
  if (wp_.size() < 2 || t <= 0) { out.q = wp_.front(); out.qd = out.qdd = VecN::Zero(); return out; }
  if (t >= times_.back()) { out.q = wp_.back(); out.qd = out.qdd = VecN::Zero(); return out; }
  size_t k = std::upper_bound(times_.begin(), times_.end(), t) - times_.begin() - 1;
  const double T = times_[k + 1] - times_[k];
  double s, sd, sdd;
  minJerk((t - times_[k]) / T, s, sd, sdd);
  const VecN d = wp_[k + 1] - wp_[k];
  out.q = wp_[k] + s * d;
  out.qd = sd / T * d;
  out.qdd = sdd / (T * T) * d;
  return out;
}

TrajectoryReport validate(const JointTrajectory& tr, const JointLimits& lim, double dt,
                          const std::function<bool(const VecN&)>& in_collision) {
  TrajectoryReport r;
  if (tr.empty()) { r.ok = false; r.reason = "empty trajectory"; return r; }
  JointSample prev = tr.sample(0);
  const int n = static_cast<int>(std::ceil(tr.duration() / dt));
  for (int k = 0; k <= n; ++k) {
    const double t = std::min(k * dt, tr.duration());
    const JointSample s = tr.sample(t);
    if (!s.q.allFinite() || !s.qd.allFinite() || !s.qdd.allFinite()) { r.ok = false; r.reason = "non-finite sample"; return r; }
    for (int i = 0; i < kDof; ++i) {
      r.max_vel_ratio = std::max(r.max_vel_ratio, std::abs(s.qd[i]) / lim.qd_max[i]);
      r.max_acc_ratio = std::max(r.max_acc_ratio, std::abs(s.qdd[i]) / lim.qdd_max[i]);
      r.min_pos_margin = std::min(r.min_pos_margin, std::min(s.q[i] - lim.q_min[i], lim.q_max[i] - s.q[i]));
    }
    if (k > 0) {
      r.max_dq_step = std::max(r.max_dq_step, (s.q - prev.q).cwiseAbs().maxCoeff());
      r.max_dqd_step = std::max(r.max_dqd_step, (s.qd - prev.qd).cwiseAbs().maxCoeff());
      r.max_dqdd_step = std::max(r.max_dqdd_step, (s.qdd - prev.qdd).cwiseAbs().maxCoeff());
    }
    prev = s;
    if (in_collision && in_collision(s.q)) { r.ok = false; r.reason = "collision at t=" + std::to_string(t); return r; }
  }
  if (r.max_vel_ratio > 1.0 + 1e-9) { r.ok = false; r.reason = "velocity limit exceeded"; }
  else if (r.max_acc_ratio > 1.0 + 1e-9) { r.ok = false; r.reason = "acceleration limit exceeded"; }
  else if (r.min_pos_margin < 0) { r.ok = false; r.reason = "joint position limit exceeded"; }
  return r;
}

CartesianTrajectory CartesianTrajectory::fromWaypoints(const std::vector<Pose>& w, double lin_speed, double ang_speed) {
  std::vector<double> T;
  double tot = 0;
  for (size_t k = 0; k + 1 < w.size(); ++k) {
    const double dl = (w[k + 1].p - w[k].p).norm();
    const double da = so3Log(w[k].R.transpose() * w[k + 1].R).norm();
    // quintic: peak speed = 1.875 * mean
    const double t = std::max(0.1, 1.875 * std::max(dl / lin_speed, da / ang_speed));
    T.push_back(t);
    tot += t;
  }
  auto f = [w, T, tot](double s) {
    double t = s * tot;
    size_t k = 0;
    double acc = 0;
    while (k + 1 < T.size() && t > acc + T[k]) { acc += T[k]; ++k; }
    const double tau = std::max(0.0, std::min(1.0, (t - acc) / T[k]));
    double ss, sd, sdd;
    minJerk(tau, ss, sd, sdd);
    return interpolate(w[k], w[k + 1], ss);
  };
  // time scaling applied inside f already (segment-wise), so outer scaling must be linear:
  CartesianTrajectory c(f, tot);
  c.linear_time_ = true;
  return c;
}

Pose CartesianTrajectory::poseAt(double t) const {
  t = std::max(0.0, std::min(T_, t));
  if (linear_time_) return path_(t / T_);
  double s, sd, sdd;
  minJerk(t / T_, s, sd, sdd);
  return path_(s);
}

CartesianSample CartesianTrajectory::sample(double t) const {
  CartesianSample o;
  const double h = 1e-4;
  const double tm = std::max(0.0, t - h), tp = std::min(T_, t + h);
  o.x = poseAt(t);
  auto vel = [&](double tc) {
    const double a = std::max(0.0, tc - h), b = std::min(T_, tc + h);
    const Pose A = poseAt(a), B = poseAt(b);
    Vec6 v;
    v << (B.p - A.p) / (b - a), so3Log(B.R * A.R.transpose()) / (b - a);
    return v;
  };
  o.v = vel(t);
  const Vec6 vm = vel(tm), vp = vel(tp);
  o.a = (vp - vm) / std::max(tp - tm, 1e-9);
  return o;
}

JointSample ReferenceTable::jointAt(double t) const {
  if (joint.empty()) return JointSample{VecN::Zero(), VecN::Zero(), VecN::Zero()};
  const double u = std::max(0.0, t) / dt;
  size_t i = std::min(static_cast<size_t>(u), joint.size() - 1);
  if (i + 1 >= joint.size()) return joint.back();
  const double f = u - i;
  JointSample s;
  s.q = (1 - f) * joint[i].q + f * joint[i + 1].q;
  s.qd = (1 - f) * joint[i].qd + f * joint[i + 1].qd;
  s.qdd = (1 - f) * joint[i].qdd + f * joint[i + 1].qdd;
  return s;
}

CartesianSample ReferenceTable::cartAt(double t) const {
  if (cart.empty()) return CartesianSample();
  const double u = std::max(0.0, t) / dt;
  size_t i = std::min(static_cast<size_t>(u), cart.size() - 1);
  if (i + 1 >= cart.size()) return cart.back();
  const double f = u - i;
  CartesianSample s;
  s.x = interpolate(cart[i].x, cart[i + 1].x, f);
  s.v = (1 - f) * cart[i].v + f * cart[i + 1].v;
  s.a = (1 - f) * cart[i].a + f * cart[i + 1].a;
  return s;
}

ReferenceTable buildReferenceTable(const CartesianTrajectory& tr, const Kinematics& kin, const VecN& q_start,
                                   const VecN& q_posture, double dt) {
  ReferenceTable tab;
  tab.dt = dt;
  InverseKinematics ik(kin);
  const int n = static_cast<int>(std::ceil(tr.duration() / dt)) + 1;
  std::vector<VecN> q(n);
  tab.cart.resize(n);
  VecN qc = q_start;
  IkOptions o;
  o.pos_tol = 1e-10; o.rot_tol = 1e-10; o.max_iter = 100;
  o.w_posture = 1.0; o.q_ref = q_posture; o.w_limit = 0.2; o.nullspace_gain = 0.2;
  for (int k = 0; k < n; ++k) {
    tab.cart[k] = tr.sample(k * dt);
    IkResult r = ik.solve(tab.cart[k].x, qc, o);
    if (!r.ok()) {
      tab.ok = false;
      tab.failure = std::string("IK ") + ikStatusName(r.status) + " at t=" + std::to_string(k * dt);
      return tab;
    }
    qc = r.q;
    q[k] = r.q;
  }
  tab.joint.resize(n);
  for (int k = 0; k < n; ++k) {
    auto at = [&](int i) { return q[std::max(0, std::min(n - 1, i))]; };
    const int s = 5;  // 11 ms baseline: smooth derivative estimates
    tab.joint[k].q = q[k];
    tab.joint[k].qd = (at(k + s) - at(k - s)) / (2 * s * dt);
    tab.joint[k].qdd = (at(k + s) - 2 * q[k] + at(k - s)) / (s * s * dt * dt);
  }
  return tab;
}

}  // namespace kinetra
