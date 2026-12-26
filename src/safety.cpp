#include "kinetra/safety.hpp"
#include <string>

namespace kinetra {

std::string faultNames(FaultCode f) {
  if (f == FaultCode::None) return "none";
  std::string s;
  auto add = [&](FaultCode c, const char* n) { if (hasFault(f, c)) { if (!s.empty()) s += "|"; s += n; } };
  add(FaultCode::JointPosition, "joint_position"); add(FaultCode::JointVelocity, "joint_velocity");
  add(FaultCode::NonFiniteState, "nonfinite_state"); add(FaultCode::NonFiniteCommand, "nonfinite_command");
  add(FaultCode::ContactForce, "contact_force"); add(FaultCode::Collision, "collision");
  add(FaultCode::Watchdog, "watchdog"); add(FaultCode::EStop, "estop");
  add(FaultCode::TorqueSaturationPersistent, "torque_saturation");
  return s;
}

SupervisorConfig defaultSupervisorConfig(const RobotSpec& spec) {
  SupervisorConfig c;
  c.q_min = spec.qMin(); c.q_max = spec.qMax(); c.qd_max = spec.qdMax(); c.tau_max = spec.tauMax();
  return c;
}

SafetySupervisor::SafetySupervisor(const RobotSpec& spec, const SupervisorConfig& cfg) : cfg_(cfg), dyn_(spec) {}

FaultCode SafetySupervisor::violations(const SupervisorInput& in, bool update_timers, double dt) {
  FaultCode f = FaultCode::None;
  if (!in.js.q.allFinite() || !in.js.qd.allFinite() || !in.contact.vec().allFinite()) f = f | FaultCode::NonFiniteState;
  else {
    for (int i = 0; i < kDof; ++i) {
      if (in.js.q[i] < cfg_.q_min[i] - cfg_.hard_margin || in.js.q[i] > cfg_.q_max[i] + cfg_.hard_margin) f = f | FaultCode::JointPosition;
      if (std::abs(in.js.qd[i]) > cfg_.velocity_fault_ratio * cfg_.qd_max[i]) f = f | FaultCode::JointVelocity;
    }
    const bool over = in.contact.f.norm() > cfg_.contact_force_limit;
    if (update_timers) force_over_t_ = over ? force_over_t_ + dt : 0.0;
    if (over && (!update_timers || force_over_t_ >= cfg_.contact_force_debounce)) f = f | FaultCode::ContactForce;
  }
  if (in.collision) f = f | FaultCode::Collision;
  return f;
}

SupervisorOutput SafetySupervisor::filter(const SupervisorInput& in, double dt) {
  SupervisorOutput out{make(VecN::Zero())};
  const FaultCode before = fault_;
  FaultCode v = violations(in, true, dt);
  if (in.t - in.controller_heartbeat > cfg_.watchdog_timeout) v = v | FaultCode::Watchdog;
  if (!in.tau_request.allFinite()) v = v | FaultCode::NonFiniteCommand;
  if (v != FaultCode::None) latch(v);

  VecN tau;
  if (fault_ != FaultCode::None || estop_ || in.brake_request) {
    // Stop behaviour: gravity compensation (independent model) + joint damping, within torque limits.
    out.braking = true;
    if (in.js.q.allFinite() && in.js.qd.allFinite()) {
      tau = dyn_.gravity(in.js.q) - cfg_.brake_kd * in.js.qd;
    } else {
      tau = VecN::Zero();
    }
  } else {
    tau = in.tau_request;
    // Soft limit fade: remove torque that pushes further into a joint limit inside the soft margin.
    for (int i = 0; i < kDof; ++i) {
      const double dlo = in.js.q[i] - cfg_.q_min[i], dhi = cfg_.q_max[i] - in.js.q[i];
      if (dlo < cfg_.soft_margin && tau[i] < 0) { tau[i] *= std::max(0.0, dlo / cfg_.soft_margin); out.saturated = true; }
      if (dhi < cfg_.soft_margin && tau[i] > 0) { tau[i] *= std::max(0.0, dhi / cfg_.soft_margin); out.saturated = true; }
    }
  }
  bool full_sat = false;
  for (int i = 0; i < kDof; ++i) {
    if (std::abs(tau[i]) > cfg_.tau_max[i]) {
      tau[i] = std::max(-cfg_.tau_max[i], std::min(cfg_.tau_max[i], tau[i]));
      out.clamped = true;
      full_sat = true;
    }
  }
  if (out.clamped) { out.saturated = true; ++clamp_count_; }
  sat_t_ = full_sat ? sat_t_ + dt : 0.0;
  // Threshold semantics: the fault latches strictly AFTER the saturated time exceeds the configured
  // limit, so it appears on the first tick whose accumulated saturation is greater than the limit,
  // i.e. tick floor(limit / dt) + 1 counted from 1. The accumulation is floating point (0.001 is not
  // exactly representable), so an accumulation that lands within a few ULPs of the limit is treated
  // as not exceeding it rather than latching a tick early or late by rounding noise.
  const double sat_eps = 1e-9;
  if (sat_t_ > cfg_.saturation_fault_time + sat_eps) latch(FaultCode::TorqueSaturationPersistent);
  // A fault latched by this tick must brake in this tick: the stop command is the output of the tick
  // that observed the hazard, not of the next one (no window in which the requested torque is applied).
  // This is evaluated after the persistent-saturation latch above, so a saturation fault that crosses
  // its threshold on this tick is still "fresh" here and brakes in the same tick.
  const bool freshly_latched = fault_ != before;
  if (!out.braking && freshly_latched && (fault_ != FaultCode::None || estop_)) {
    // The command just computed above was produced while the fault was latched: replace it.
    out.braking = true;
    VecN stop;
    if (in.js.q.allFinite() && in.js.qd.allFinite()) stop = dyn_.gravity(in.js.q) - cfg_.brake_kd * in.js.qd;
    for (int i = 0; i < kDof; ++i) stop[i] = std::max(-cfg_.tau_max[i], std::min(cfg_.tau_max[i], stop[i]));
    tau = stop;
  }
  out.tau = make(tau);
  out.state = state();
  out.fault = fault_;
  return out;
}

ResetResult SafetySupervisor::reset(const ResetRequest& req, const SupervisorInput& cur) {
  if (fault_ == FaultCode::None && !estop_) return ResetResult::NotFaulted;
  if (!req.operator_ack) return ResetResult::RejectedNoAck;
  if (estop_) return ResetResult::RejectedEStopActive;
  FaultCode v = violations(cur, false, 0);
  if (v != FaultCode::None || cur.js.qd.cwiseAbs().maxCoeff() > cfg_.reset_max_speed) return ResetResult::RejectedStillUnsafe;
  fault_ = FaultCode::None;
  force_over_t_ = sat_t_ = 0;
  return ResetResult::Accepted;
}

}  // namespace kinetra
