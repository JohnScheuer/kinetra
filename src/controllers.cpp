#include "kinetra/controllers.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>
#include "kinetra/ik.hpp"

namespace kinetra {

JointGains defaultJointGains() {
  JointGains g;
  g.kp << 900, 900, 450, 450, 220, 140, 70;
  g.kd << 70, 70, 40, 40, 22, 14, 8;
  return g;
}

const char* controllerKindName(ControllerKind k) {
  switch (k) {
    case ControllerKind::PdGravity: return "pd_gravity";
    case ControllerKind::ComputedTorque: return "computed_torque";
    case ControllerKind::CartesianImpedance: return "cartesian_impedance";
    case ControllerKind::HybridForcePosition: return "hybrid_force_position";
    case ControllerKind::AdaptiveContact: return "adaptive_contact";
  }
  return "?";
}

std::unique_ptr<Controller> makeController(ControllerKind k, const Dynamics& dyn, const ControllerParams& p) {
  switch (k) {
    case ControllerKind::PdGravity: return std::make_unique<PdGravityController>(dyn, p.pd);
    case ControllerKind::ComputedTorque: return std::make_unique<ComputedTorqueController>(dyn, p.ct_wn);
    case ControllerKind::CartesianImpedance: return std::make_unique<CartesianImpedanceController>(dyn, p.imp);
    case ControllerKind::HybridForcePosition: return std::make_unique<HybridForcePositionController>(dyn, p.hyb);
    case ControllerKind::AdaptiveContact: return std::make_unique<AdaptiveContactController>(dyn, p.adp);
  }
  return nullptr;
}

namespace {
// Both helpers below need M^{-1}; the controllers call them back-to-back with
// the same M, so they share one LDLT solve per tick instead of doing two.
Mat6 operationalInertiaFromInverse(const MatN& Minv, const Jac6N& J, double mu) {
  if (!Minv.allFinite() || !J.allFinite() || !std::isfinite(mu)) return Mat6::Constant(std::numeric_limits<double>::quiet_NaN());
  Mat6 A = J * Minv * J.transpose();
  A += mu * Mat6::Identity();
  if (!A.allFinite()) return Mat6::Constant(std::numeric_limits<double>::quiet_NaN());
  Eigen::LDLT<Mat6> ldlt(A);
  if (ldlt.info() != Eigen::Success) return Mat6::Constant(std::numeric_limits<double>::quiet_NaN());
  const auto& d = ldlt.vectorD();
  for (int i = 0; i < d.size(); ++i) if (!std::isfinite(d[i]) || d[i] <= 0.0) return Mat6::Constant(std::numeric_limits<double>::quiet_NaN());
  const Mat6 L = ldlt.solve(Mat6::Identity());
  if (!L.allFinite()) return Mat6::Constant(std::numeric_limits<double>::quiet_NaN());
  return L;
}

MatN dynamicNullProjectorFromInverse(const MatN& Minv, const Jac6N& J, const Mat6& Lambda) {
  const Eigen::Matrix<double, kDof, 6> Jbar = Minv * J.transpose() * Lambda;
  return MatN::Identity() - J.transpose() * Jbar.transpose();
}
}  // namespace

static MatN validatedMassInverse(const MatN& M) {
  if (!M.allFinite()) return MatN::Constant(std::numeric_limits<double>::quiet_NaN());
  Eigen::LDLT<MatN> ldlt(M);
  if (ldlt.info() != Eigen::Success) return MatN::Constant(std::numeric_limits<double>::quiet_NaN());
  const auto& d = ldlt.vectorD();
  for (int i = 0; i < d.size(); ++i) if (!std::isfinite(d[i]) || d[i] <= 0.0) return MatN::Constant(std::numeric_limits<double>::quiet_NaN());
  const MatN Minv = ldlt.solve(MatN::Identity());
  if (!Minv.allFinite()) return MatN::Constant(std::numeric_limits<double>::quiet_NaN());
  return Minv;
}

Mat6 operationalInertia(const MatN& M, const Jac6N& J, double mu) {
  return operationalInertiaFromInverse(validatedMassInverse(M), J, mu);
}

MatN dynamicNullProjector(const MatN& M, const Jac6N& J, const Mat6& Lambda) {
  return dynamicNullProjectorFromInverse(validatedMassInverse(M), J, Lambda);
}

VecN PdGravityController::compute(const Observation& obs, const Reference& ref, double) {
  const VecN e = ref.q - obs.js.q, ed = ref.qd - obs.js.qd;
  diag_.pose_err.setZero();
  return g_.kp.cwiseProduct(e) + g_.kd.cwiseProduct(ed) + dyn_.gravity(obs.js.q);
}

VecN ComputedTorqueController::compute(const Observation& obs, const Reference& ref, double) {
  const VecN e = ref.q - obs.js.q, ed = ref.qd - obs.js.qd;
  const VecN a = ref.qdd + 2.0 * wn_ * ed + wn_ * wn_ * e;
  const MatN M = dyn_.massMatrix(obs.js.q);
  // M a + C qd + g (bias computed once: no double counting)
  return M * a + dyn_.bias(obs.js.q, obs.js.qd);
}

namespace {
VecN nullspaceTorque(const Dynamics& dyn, const Observation& obs, const Reference& ref, double kp, double kd, double klim) {
  const RobotSpec& spec = dyn.kinematics().spec();
  VecN t = kp * (ref.q_null - obs.js.q) - kd * obs.js.qd;
  t -= klim * jointLimitGradient(spec, obs.js.q);
  return t;
}
}  // namespace

VecN CartesianImpedanceController::compute(const Observation& obs, const Reference& ref, double) {
  const VecN& q = obs.js.q;
  const FkResult fk = dyn_.kinematics().forward(q);
  const Jac6N J = dyn_.kinematics().jacobian(fk);
  const Jac6N Jd = dyn_.kinematics().jacobianDot(fk, obs.js.qd);
  const MatN M = dyn_.massMatrix(q);
  const MatN Minv = validatedMassInverse(M);
  const Mat6 L = operationalInertiaFromInverse(Minv, J, g_.lambda_damping);
  const Vec6 v = J * obs.js.qd;
  const Vec6 e = poseError(ref.x, fk.tcp);
  const Vec6 ed = ref.v - v;
  Vec6 K = Vec6::Zero();
  K.head<3>() = g_.kp_lin;
  K.tail<3>() = g_.kp_rot;
  Vec6 D;
  for (int i = 0; i < 6; ++i) D[i] = 2.0 * g_.zeta * std::sqrt(K[i] * std::max(L(i, i), 1e-3));
  const Vec6 F = L * (ref.a - Jd * obs.js.qd) + K.cwiseProduct(e) + D.cwiseProduct(ed);
  const VecN tau_null = nullspaceTorque(dyn_, obs, ref, g_.null_kp, g_.null_kd, g_.null_limit_gain);
  const MatN N = dynamicNullProjectorFromInverse(Minv, J, L);
  diag_.pose_err = e;
  diag_.manip_sigma_min = 0;
  return dyn_.bias(fk, obs.js.qd) + J.transpose() * F + N * tau_null;
}

VecN HybridForcePositionController::compute(const Observation& obs, const Reference& ref, double dt) {
  const VecN& q = obs.js.q;
  const FkResult fk = dyn_.kinematics().forward(q);
  const Jac6N J = dyn_.kinematics().jacobian(fk);
  const Jac6N Jd = dyn_.kinematics().jacobianDot(fk, obs.js.qd);
  const MatN M = dyn_.massMatrix(q);
  const MatN Minv = validatedMassInverse(M);
  const Mat6 L = operationalInertiaFromInverse(Minv, J, g_.lambda_damping);
  const Vec6 v = J * obs.js.qd;

  // --- task-space frames: selection in contact frame C, mapped to world
  Mat6 Rc = Mat6::Zero();
  Rc.topLeftCorner<3, 3>() = ref.R_c;
  Rc.bottomRightCorner<3, 3>() = ref.R_c;
  const Mat6 S = Rc * ref.select.asDiagonal() * Rc.transpose();
  const Mat6 Ifm = Mat6::Identity() - S;

  // --- position-controlled subspace: desired acceleration a_cmd = a_d + Kd ed + Kp e
  const Vec6 e = poseError(ref.x, fk.tcp);
  const Vec6 ed = ref.v - v;
  Vec6 kp, kd;
  for (int i = 0; i < 6; ++i) {
    const double wn = (i < 3 ? g_.wn_lin : g_.wn_rot);
    kp[i] = wn * wn;
    kd[i] = 2.0 * wn;
  }
  // stiffness scaling expressed in C
  const Vec6 sc_c = ref.stiffness_scale;
  Mat6 Sc = Rc * sc_c.asDiagonal() * Rc.transpose();
  Mat6 Sd = Rc * sc_c.cwiseSqrt().asDiagonal() * Rc.transpose();  // damping scales with sqrt so zeta is preserved
  const Vec6 a_cmd = ref.a + kd.cwiseProduct(Sd * ed) + kp.cwiseProduct(Sc * e);
  const Vec6 F_pos = L * (S * (a_cmd - Jd * obs.js.qd));

  // --- force-controlled subspace (wrench exerted by env on robot, measured, in C)
  const Vec6 w_meas_w = obs.contact.vec();
  Vec6 w_meas_c;
  w_meas_c << ref.R_c.transpose() * w_meas_w.head<3>(), ref.R_c.transpose() * w_meas_w.tail<3>();
  const Vec6 fweight = Vec6::Ones() - ref.select;  // continuous blending weight of the force loop
  const Vec6 e_f = fweight.cwiseProduct(ref.f_des - w_meas_c);

  // integrator with clamping + conditional integration anti-windup (frozen while torque saturated)
  if (!obs.torque_saturated) {
    int_ += e_f * dt;
    for (int i = 0; i < 6; ++i) {
      const double lim = (g_.i_max / std::max(g_.kfi, 1e-9));
      int_[i] = std::max(-lim, std::min(lim, int_[i]));
    }
  }
  const Vec6 f_cmd_env_c = fweight.cwiseProduct(ref.f_des) + g_.kfp * e_f + g_.kfi * int_;  // wanted env-on-robot
  Vec6 F_force_c = -f_cmd_env_c;  // actuator-generated wrench balancing it in static contact
  Vec6 F_force;
  F_force << ref.R_c * F_force_c.head<3>(), ref.R_c * F_force_c.tail<3>();
  Vec6 D = Vec6::Zero();
  D.head<3>().setConstant(g_.d_force_lin);
  D.tail<3>().setConstant(g_.d_force_rot);
  F_force -= Ifm * D.cwiseProduct(v);
  Vec6 F = F_pos + F_force;
  const double fn = F.head<3>().norm();
  if (fn > g_.max_force_cmd) F.head<3>() *= g_.max_force_cmd / fn;

  const MatN N = dynamicNullProjectorFromInverse(Minv, J, L);
  const VecN tau_null = [&] {
    VecN t = g_.null_kp * (ref.q_null - q) - g_.null_kd * obs.js.qd;
    t -= g_.null_limit_gain * jointLimitGradient(dyn_.kinematics().spec(), q);
    return t;
  }();
  diag_.pose_err = e;
  diag_.force_err_c = e_f;
  diag_.force_int = int_;
  return dyn_.bias(fk, obs.js.qd) + J.transpose() * F + N * tau_null;
}

void AdaptiveContactController::reset() {
  int_.setZero();
  f_mean_lp_ = f_base_lp_ = f_var_lp_ = osc_ = s_ = 0.0;
  primed_ = false;
  below_n_ = 0.0;
  gate_in_ = false;
}

VecN AdaptiveContactController::compute(const Observation& obs, const Reference& ref, double dt) {
  const HybridGains& g = g_.base;
  const VecN& q = obs.js.q;
  const FkResult fk = dyn_.kinematics().forward(q);
  const Jac6N J = dyn_.kinematics().jacobian(fk);
  const Jac6N Jd = dyn_.kinematics().jacobianDot(fk, obs.js.qd);
  const MatN M = dyn_.massMatrix(q);
  const MatN Minv = validatedMassInverse(M);
  const Mat6 L = operationalInertiaFromInverse(Minv, J, g.lambda_damping);
  const Vec6 v = J * obs.js.qd;

  // --- measured wrench in the contact frame C (same quantity the force loop below uses)
  const Vec6 w_meas_w = obs.contact.vec();
  Vec6 w_meas_c;
  w_meas_c << ref.R_c.transpose() * w_meas_w.head<3>(), ref.R_c.transpose() * w_meas_w.tail<3>();

  // --- bounded oscillation detector on the measured NORMAL force in the contact frame: the normal
  // is C's z axis, which coincides with world z only for an untilted contact.
  // Band-pass: the fast mean tracks the signal, the slow mean tracks its baseline; the difference is
  // the oscillation component (a sustained contact step decays out of the baseline within ~1 s
  // instead of lingering). osc = sqrt(2 * lp(d^2)) is the amplitude of an equivalent sinusoid, and
  // the square makes it non-negative by construction, so noise can only raise it.
  const double f_n = w_meas_c[2];
  // Contact gate: the measured normal-force level in C stands in for a contact flag (Observation
  // carries none). Enter at 0.8 N (the estimator's release threshold, so free motion never
  // adapts); release only after 30 ms below it (the estimator's off_dwell), so a force that
  // crosses zero momentarily inside a real contact does not reset the state twice per cycle.
  constexpr double kRelease = 0.8;   // [N]
  constexpr double kOffDwell = 0.03; // [s]
  if (std::abs(f_n) >= kRelease) { gate_in_ = true; below_n_ = 0.0; }
  else if (gate_in_) {
    below_n_ += dt;
    if (below_n_ >= kOffDwell) gate_in_ = false;
  }
  const bool in_contact = gate_in_;
  if (in_contact) {
    if (dt > 0 && dt < 1.0) {
      const double a_fast = 1.0 - std::exp(-2.0 * M_PI * g_.osc_lp_hz * dt);
      const double a_slow = 1.0 - std::exp(-2.0 * M_PI * g_.osc_lp_hz / 5.0 * dt);
      if (!primed_) {
        // (re)prime on contact onset: the step itself is not oscillation
        f_mean_lp_ = f_base_lp_ = f_n; f_var_lp_ = 0.0; primed_ = true;
      } else {
        f_mean_lp_ += a_fast * (f_n - f_mean_lp_);
        f_base_lp_ += a_slow * (f_n - f_base_lp_);
        const double osc_dev = f_mean_lp_ - f_base_lp_;
        f_var_lp_ += a_fast * (osc_dev * osc_dev - f_var_lp_);
      }
    }
    const double osc_raw = std::sqrt(2.0 * std::max(f_var_lp_, 0.0));
    // rise fast, recover at a moderate rate: the band-pass rejects steps, so the hold-down only
    // needs to be slow enough not to dither between modes, not to latch for seconds
    const double rate = osc_raw > osc_ ? 20.0 : g_.recover_rate;
    osc_ += std::min(1.0, rate * dt) * (osc_raw - osc_);
  } else {
    // Contact lost. Only the DETECTOR MEMORY (means, variance, priming, raw amplitude) is cleared:
    // it describes a contact that no longer exists, and re-priming on the next onset keeps the
    // re-engagement step out of the estimate. The EFFECTIVE scheduler state s_ is NOT cleared here;
    // it is slew-limited below and converges to nominal. A step from s=1 to s=0 multiplies the
    // linear stiffness by (wn_lin/wn_lin_min)^2 (36x at the defaults) in one tick, which the arm
    // cannot follow: in the surface task it produced a 265 Nm torque request on a single tick and a
    // 311 N impact with the surface (a latched contact-force fault). Continuity is the safety
    // requirement; the nominal-gains-outside-contact contract is met in the limit, not instantly.
    f_mean_lp_ = f_base_lp_ = f_var_lp_ = 0.0;
    primed_ = false;
    osc_ = 0.0;
  }
  osc_ = std::max(0.0, std::min(osc_, 10.0 * g_.osc_full));
  const double s_target = std::max(0.0, std::min(osc_ / std::max(g_.osc_full, 1e-9), 1.0));
  // Slew-limited effective state: rise fast (de-rating must engage promptly when oscillation
  // appears), fall at settle_rate (no impulse when it subsides or contact is lost).
  {
    const double rate = s_target > s_ ? 20.0 : g_.settle_rate;
    s_ += std::min(1.0, rate * dt) * (s_target - s_);
    s_ = std::max(0.0, std::min(s_, 1.0));
  }

  // --- scheduled gains (fixed bounds; continuous in s)
  const double wn_lin = g.wn_lin * std::pow(g_.wn_lin_min / g.wn_lin, s_);  // geometric blend, clamped
  const double kfp = std::min(g_.kfp_max, g.kfp * (1.0 + (g_.kfp_boost - 1.0) * s_));

  // --- task-space frames
  Mat6 Rc = Mat6::Zero();
  Rc.topLeftCorner<3, 3>() = ref.R_c;
  Rc.bottomRightCorner<3, 3>() = ref.R_c;
  const Mat6 S = Rc * ref.select.asDiagonal() * Rc.transpose();
  const Mat6 Ifm = Mat6::Identity() - S;

  // --- position-controlled subspace
  const Vec6 e = poseError(ref.x, fk.tcp);
  const Vec6 ed = ref.v - v;
  Vec6 kp, kd;
  for (int i = 0; i < 6; ++i) {
    const double wn = (i < 3 ? wn_lin : g.wn_rot);
    kp[i] = wn * wn;
    kd[i] = 2.0 * wn;
  }
  const Vec6 sc_c = ref.stiffness_scale;
  Mat6 Sc = Rc * sc_c.asDiagonal() * Rc.transpose();
  Mat6 Sd = Rc * sc_c.cwiseSqrt().asDiagonal() * Rc.transpose();
  const Vec6 a_cmd = ref.a + kd.cwiseProduct(Sd * ed) + kp.cwiseProduct(Sc * e);
  const Vec6 F_pos = L * (S * (a_cmd - Jd * obs.js.qd));

  // --- force-controlled subspace (w_meas_c computed above, shared with the detector)
  const Vec6 fweight = Vec6::Ones() - ref.select;
  const Vec6 e_f = fweight.cwiseProduct(ref.f_des - w_meas_c);

  if (!obs.torque_saturated) {
    int_ += e_f * dt;
    for (int i = 0; i < 6; ++i) {
      const double lim = (g.i_max / std::max(g.kfi, 1e-9));
      int_[i] = std::max(-lim, std::min(lim, int_[i]));
    }
  }
  const Vec6 f_cmd_env_c = fweight.cwiseProduct(ref.f_des) + kfp * e_f + g.kfi * int_;
  Vec6 F_force_c = -f_cmd_env_c;
  Vec6 F_force;
  F_force << ref.R_c * F_force_c.head<3>(), ref.R_c * F_force_c.tail<3>();
  Vec6 D = Vec6::Zero();
  D.head<3>().setConstant(g.d_force_lin);
  D.tail<3>().setConstant(g.d_force_rot);
  F_force -= Ifm * D.cwiseProduct(v);
  Vec6 F = F_pos + F_force;
  const double fn = F.head<3>().norm();
  if (fn > g.max_force_cmd) F.head<3>() *= g.max_force_cmd / fn;

  const MatN N = dynamicNullProjectorFromInverse(Minv, J, L);
  const VecN tau_null = [&] {
    VecN t = g.null_kp * (ref.q_null - q) - g.null_kd * obs.js.qd;
    t -= g.null_limit_gain * jointLimitGradient(dyn_.kinematics().spec(), q);
    return t;
  }();
  diag_.pose_err = e;
  diag_.force_err_c = e_f;
  diag_.force_int = int_;
  diag_.adapt_osc = osc_;
  diag_.adapt_s = s_;
  diag_.adapt_wn = wn_lin;
  diag_.adapt_kfp = kfp;
  return dyn_.bias(fk, obs.js.qd) + J.transpose() * F + N * tau_null;
}

}  // namespace kinetra
