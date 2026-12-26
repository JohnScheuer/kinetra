#include "kinetra/ik.hpp"
#include <random>

namespace kinetra {

const char* ikStatusName(IkStatus s) {
  switch (s) {
    case IkStatus::Converged: return "Converged";
    case IkStatus::MaxIterations: return "MaxIterations";
    case IkStatus::UnreachableTarget: return "UnreachableTarget";
    case IkStatus::JointLimitStall: return "JointLimitStall";
    case IkStatus::LocalMinimum: return "LocalMinimum";
    case IkStatus::Singular: return "Singular";
    case IkStatus::NumericalFailure: return "NumericalFailure";
  }
  return "?";
}

VecN jointLimitGradient(const RobotSpec& spec, const VecN& q) {
  VecN g;
  for (int i = 0; i < kDof; ++i) {
    const double mid = 0.5 * (spec.joints[i].q_min + spec.joints[i].q_max);
    const double half = 0.5 * (spec.joints[i].q_max - spec.joints[i].q_min);
    const double x = (q[i] - mid) / half;
    g[i] = 4.0 * x * x * x / half;  // d/dq of x^4
  }
  return g;
}

namespace {
double weightedErr(const Vec6& e) { return std::sqrt(e.head<3>().squaredNorm() + e.tail<3>().squaredNorm()); }
}  // namespace

IkResult InverseKinematics::solve(const Pose& target, const VecN& q0, const IkOptions& opt) const {
  const RobotSpec& spec = kin_.spec();
  IkResult r;
  r.q = q0;
  if (!q0.allFinite() || !target.p.allFinite() || !target.R.allFinite()) {
    r.status = IkStatus::NumericalFailure;
    return r;
  }
  const VecN qmin = spec.qMin(), qmax = spec.qMax();
  r.q = r.q.cwiseMax(qmin).cwiseMin(qmax);

  // Reach pre-check: the TCP can never be farther than the sum of link offsets from the base origin.
  if ((target.p - spec.base.p).norm() > spec.maxReach() + 1e-9) {
    const Vec6 e = poseError(target, kin_.tcpPose(r.q));
    r.pos_err = e.head<3>().norm(); r.rot_err = e.tail<3>().norm();
    r.status = IkStatus::UnreachableTarget;
    return r;
  }

  int stall = 0;
  bool limit_active_at_stall = false;
  Vec6 e = poseError(target, kin_.tcpPose(r.q));
  for (r.iterations = 0; r.iterations < opt.max_iter; ++r.iterations) {
    r.pos_err = e.head<3>().norm();
    r.rot_err = e.tail<3>().norm();
    if (r.pos_err < opt.pos_tol && r.rot_err < opt.rot_tol) { r.status = IkStatus::Converged; return r; }

    const FkResult fk = kin_.forward(r.q);
    Jac6N J = kin_.jacobian(fk);
    e = poseError(target, fk.tcp);

    // Active set: freeze joints at a limit whose motion would go further outward.
    std::array<bool, kDof> frozen{};
    VecN dq = VecN::Zero();
    Eigen::Matrix<double, 6, Eigen::Dynamic> Ja;
    double sigma_min = 0;
    for (int pass = 0; pass < 4; ++pass) {
      Jac6N Jm = J;
      for (int i = 0; i < kDof; ++i) if (frozen[i]) Jm.col(i).setZero();
      Eigen::JacobiSVD<Jac6N> svd(Jm, Eigen::ComputeFullV | Eigen::ComputeFullU);
      const auto& s = svd.singularValues();
      sigma_min = s.minCoeff();
      // Singular value of the *free* subspace matters; for frozen columns the smallest values are 0.
      const int nfree = kDof - static_cast<int>(std::count(frozen.begin(), frozen.end(), true));
      const double smin_eff = (nfree >= 6) ? s[5] : s[std::max(0, nfree - 1)];
      sigma_min = smin_eff;
      // Adaptive damping, additionally relaxed when the residual is small (steps are then inherently short)
      const double relax = std::min(1.0, weightedErr(e) / 1e-2);
      const double lam2 = smin_eff < opt.sigma_eps
          ? (1.0 - (smin_eff / opt.sigma_eps) * (smin_eff / opt.sigma_eps)) * opt.lambda_max * opt.lambda_max * relax * relax
          : 0.0;
      VecN dq_task = VecN::Zero();
      const auto& U = svd.matrixU();
      const auto& V = svd.matrixV();
      for (int k = 0; k < 6; ++k) {
        if (s[k] < 1e-9 && lam2 == 0.0) continue;
        const double f = s[k] / (s[k] * s[k] + lam2 + 1e-12);
        dq_task += f * U.col(k).dot(e) * V.col(k);
      }
      // Null space of Jm (true null space: right singular vectors with ~zero singular value)
      VecN dq_null = VecN::Zero();
      if (opt.w_posture > 0 || opt.w_limit > 0 || opt.custom_gradient) {
        VecN grad = VecN::Zero();
        if (opt.w_posture > 0) grad += opt.w_posture * (r.q - opt.q_ref);
        if (opt.w_limit > 0) grad += opt.w_limit * jointLimitGradient(spec, r.q);
        if (opt.custom_gradient) grad += opt.custom_gradient(r.q);
        MatN N = MatN::Identity();
        for (int k = 0; k < 6; ++k) if (s[k] > 1e-6) N -= V.col(k) * V.col(k).transpose();
        dq_null = -opt.nullspace_gain * (N * grad);
        for (int i = 0; i < kDof; ++i) if (frozen[i]) dq_null[i] = 0;
      }
      dq = dq_task + dq_null;
      bool changed = false;
      for (int i = 0; i < kDof; ++i) {
        if (frozen[i]) continue;
        if ((r.q[i] <= qmin[i] + opt.limit_margin && dq[i] < 0) || (r.q[i] >= qmax[i] - opt.limit_margin && dq[i] > 0)) {
          frozen[i] = true; changed = true;
        }
      }
      if (!changed) break;
    }
    r.min_sigma = sigma_min;
    if (!dq.allFinite()) { r.status = IkStatus::NumericalFailure; return r; }
    const double m = dq.cwiseAbs().maxCoeff();
    if (m > opt.step_max) dq *= opt.step_max / m;

    // Backtracking on task error
    const double e0 = weightedErr(e);
    double alpha = 1.0;
    bool accepted = false;
    VecN qn = r.q;
    Vec6 en = e;
    for (int bt = 0; bt < 8; ++bt) {
      qn = (r.q + alpha * dq).cwiseMax(qmin).cwiseMin(qmax);
      en = poseError(target, kin_.tcpPose(qn));
      // Accept if task error not increased (null-space motion keeps task error flat, allow tiny slack)
      if (weightedErr(en) <= e0 * (1.0 + 1e-9) + 1e-12) { accepted = true; break; }
      alpha *= 0.5;
    }
    limit_active_at_stall = std::count(frozen.begin(), frozen.end(), true) > 0;
    const double progress = e0 - (accepted ? weightedErr(en) : e0);
    if (!accepted || progress < 1e-10 * std::max(1.0, e0)) {
      if (accepted) { r.q = qn; e = en; }
      if (++stall >= 6) break;
    } else {
      stall = 0;
      r.q = qn;
      e = en;
    }
  }
  r.pos_err = e.head<3>().norm();
  r.rot_err = e.tail<3>().norm();
  if (r.pos_err < opt.pos_tol && r.rot_err < opt.rot_tol) { r.status = IkStatus::Converged; return r; }
  if (stall >= 6) {
    if (limit_active_at_stall) r.status = IkStatus::JointLimitStall;
    else if (r.min_sigma < opt.sigma_eps) r.status = IkStatus::Singular;
    else r.status = IkStatus::LocalMinimum;
  } else {
    r.status = IkStatus::MaxIterations;
  }
  return r;
}

std::vector<IkResult> InverseKinematics::solveMany(const Pose& target, const VecN& q_hint, int n_starts,
                                                   uint64_t seed, const IkOptions& opt) const {
  const RobotSpec& spec = kin_.spec();
  std::mt19937_64 g(seed);
  std::uniform_real_distribution<double> u(-1, 1);
  std::vector<IkResult> out;
  for (int k = 0; k < n_starts; ++k) {
    VecN q0 = q_hint;
    if (k > 0) {
      for (int i = 0; i < kDof; ++i) {
        const double mid = 0.5 * (spec.joints[i].q_min + spec.joints[i].q_max), h = 0.5 * (spec.joints[i].q_max - spec.joints[i].q_min);
        q0[i] = mid + 0.85 * h * u(g);
      }
    }
    IkResult r = solve(target, q0, opt);
    if (!r.ok()) continue;
    bool dup = false;
    for (const auto& o : out) if ((o.q - r.q).norm() < 0.05) { dup = true; break; }
    if (!dup) out.push_back(r);
  }
  return out;
}

}  // namespace kinetra
