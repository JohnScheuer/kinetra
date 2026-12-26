#include "kinetra/contact.hpp"

namespace kinetra {

void SimulatedFtSensor::reset() {
  rng_.seed(cfg_.seed);
  held_ = Wrench();
  next_sample_t_ = 0;
}

Wrench SimulatedFtSensor::measure(const Wrench& raw, double t) {
  if (t + 1e-12 >= next_sample_t_) {
    held_ = raw;
    for (int i = 0; i < 3; ++i) {
      held_.f[i] += cfg_.bias_force[i] + cfg_.noise_force_std * n_(rng_);
      held_.n[i] += cfg_.bias_torque[i] + cfg_.noise_torque_std * n_(rng_);
    }
    next_sample_t_ += 1.0 / cfg_.sample_rate_hz;
    if (next_sample_t_ < t) next_sample_t_ = t + 1.0 / cfg_.sample_rate_hz;
  }
  return held_;
}

ContactEstimator::ContactEstimator(const RobotSpec& spec, const EstimatorConfig& c) : cfg_(c), spec_(spec) {
  cfg_.tool_mass = c.tool_mass;
  reset();
}

void ContactEstimator::reset() {
  est_ = ContactEstimate();
  tared_ = false; tare_n_ = 0;
  offset_sum_.setZero(); offset_.setZero();
  filt_init_ = false;
  next_update_t_ = 0; above_t_ = below_t_ = 0; last_t_ = 0;
  // 2nd-order Butterworth, bilinear transform at the estimator update rate
  const double fs = cfg_.update_rate_hz, fc = std::min(cfg_.lowpass_hz, 0.45 * fs);
  const double K = std::tan(kPi * fc / fs);
  const double sq2 = std::sqrt(2.0);
  const double norm = 1.0 / (1.0 + sq2 * K + K * K);
  for (auto& b : bq_) {
    b = Biquad{K * K * norm, 2 * K * K * norm, K * K * norm, 2 * (K * K - 1) * norm, (1 - sq2 * K + K * K) * norm, 0, 0};
  }
}

Wrench ContactEstimator::compensate(const Wrench& meas, const Pose& flange) const {
  // Simulator F/T convention: reading r = force of parent on tool (sensor frame). Newton, quasi-static:
  //   r + f_env + m g = 0  =>  f_env = -r - m g   (g = (0,0,-9.81) in world)
  // Sensor-frame gravity wrench about the sensor origin: f_g = m g, n_g = c x f_g.
  const Vec3 g_s = flange.R.transpose() * Vec3(0, 0, -kGravity);
  const Vec3 fg = cfg_.tool_mass * g_s;
  const Vec3 ng = cfg_.tool_com_in_sensor.cross(fg);
  Wrench e;
  e.f = -meas.f - fg;
  e.n = -meas.n - ng;
  return e;
}

bool ContactEstimator::tare(const Wrench& m, const Pose& flange) {
  if (tared_) return true;
  const Wrench e = compensate(m, flange);
  offset_sum_ += e.vec();
  if (++tare_n_ >= cfg_.tare_samples) {
    offset_ = offset_sum_ / tare_n_;
    tared_ = true;
    est_.valid = true;
  }
  return tared_;
}

const ContactEstimate& ContactEstimator::update(const Wrench& m, const Pose& flange, const Pose& tcp, double t) {
  const double dt_est = 1.0 / cfg_.update_rate_hz;
  if (t + 1e-12 < next_update_t_) return est_;  // zero-order hold between estimator updates
  next_update_t_ = t + dt_est;
  Wrench e_s = compensate(m, flange);
  Vec6 v = e_s.vec() - offset_;
  if (!filt_init_) {
    // initialise filter states at steady-state of the first sample
    for (int i = 0; i < 6; ++i) {
      auto& b = bq_[i];
      b.z1 = v[i] * (1 - b.b0);
      b.z2 = v[i] * (b.b2 - b.a2);
    }
    filt_init_ = true;
  }
  Vec6 vf;
  for (int i = 0; i < 6; ++i) vf[i] = bq_[i].step(v[i]);
  // express in world, about TCP
  const Vec3 f_w = flange.R * vf.head<3>();
  const Vec3 n_w = flange.R * vf.tail<3>();
  est_.wrench.f = f_w;
  est_.wrench.n = n_w + (flange.p - tcp.p).cross(f_w);
  est_.f_unfiltered = flange.R * v.head<3>();
  est_.force_norm = f_w.norm();
  // contact detection with hysteresis and dwell
  const double dt = (last_t_ > 0 || t > 0) ? std::max(0.0, t - last_t_) : dt_est;
  last_t_ = t;
  if (!est_.in_contact) {
    above_t_ = (est_.force_norm > cfg_.on_threshold) ? above_t_ + dt : 0.0;
    if (above_t_ >= cfg_.on_dwell) { est_.in_contact = true; below_t_ = 0; }
  } else {
    below_t_ = (est_.force_norm < cfg_.off_threshold) ? below_t_ + dt : 0.0;
    if (below_t_ >= cfg_.off_dwell) { est_.in_contact = false; above_t_ = 0; }
  }
  est_.valid = tared_;
  return est_;
}

const char* contactStateName(ContactState s) {
  switch (s) {
    case ContactState::FreeMotion: return "FreeMotion";
    case ContactState::Approach: return "Approach";
    case ContactState::ContactAcquisition: return "ContactAcquisition";
    case ContactState::StableContact: return "StableContact";
    case ContactState::ContactLoss: return "ContactLoss";
    case ContactState::Recovery: return "Recovery";
    case ContactState::Fault: return "Fault";
  }
  return "?";
}

void ContactStateMachine::reset() {
  out_ = ContactSmOutput();
  state_t0_ = last_t_ = 0;
  settled_since_ = contact_lost_since_ = -1;
}

void ContactStateMachine::enter(ContactState s, double t) {
  out_.state = s;
  state_t0_ = t;
  settled_since_ = -1;
  contact_lost_since_ = -1;
}

namespace {
double slew(double cur, double target, double rate, double dt) {
  const double d = target - cur, m = rate * dt;
  return cur + std::max(-m, std::min(m, d));
}
}  // namespace

const ContactSmOutput& ContactStateMachine::update(const ContactSmInput& in, double dt) {
  last_t_ = in.t;
  const double t = in.t;
  switch (out_.state) {
    case ContactState::FreeMotion:
      if (in.request_contact) enter(ContactState::Approach, t);
      break;
    case ContactState::Approach:
      if (!in.request_contact) enter(ContactState::FreeMotion, t);
      else if (in.in_contact) enter(ContactState::ContactAcquisition, t);
      else if (t - state_t0_ > cfg_.approach_timeout) enter(ContactState::Fault, t);
      break;
    case ContactState::ContactAcquisition:
      if (in.normal_force > cfg_.force_limit) enter(ContactState::Fault, t);
      else if (!in.request_contact) enter(ContactState::FreeMotion, t);
      else if (!in.in_contact) {
        if (contact_lost_since_ < 0) contact_lost_since_ = t;
        if (t - contact_lost_since_ > 0.05) enter(ContactState::ContactLoss, t);
      } else {
        contact_lost_since_ = -1;
        if (out_.force_weight > 0.99 && std::abs(in.normal_force - in.f_des) <= cfg_.settle_band * std::max(in.f_des, 1.0)) {
          if (settled_since_ < 0) settled_since_ = t;
          if (t - settled_since_ >= cfg_.settle_time) enter(ContactState::StableContact, t);
        } else settled_since_ = -1;
      }
      break;
    case ContactState::StableContact:
      if (in.normal_force > cfg_.force_limit) enter(ContactState::Fault, t);
      else if (!in.request_contact) enter(ContactState::FreeMotion, t);
      else if (!in.in_contact) enter(ContactState::ContactLoss, t);
      break;
    case ContactState::ContactLoss:
      if (in.in_contact) enter(ContactState::ContactAcquisition, t);
      else if (t - state_t0_ > cfg_.reacquire_window) {
        if (out_.recoveries >= cfg_.max_recoveries) enter(ContactState::Fault, t);
        else { ++out_.recoveries; enter(ContactState::Recovery, t); }
      }
      break;
    case ContactState::Recovery:
      if (t - state_t0_ > cfg_.recovery_time) enter(ContactState::Approach, t);
      break;
    case ContactState::Fault:
      break;
  }
  // Outputs: rate-limited blend towards the value implied by the state (no command discontinuities)
  double w_target = 0, f_target = 0;
  switch (out_.state) {
    case ContactState::ContactAcquisition:
    case ContactState::StableContact: w_target = 1; f_target = 1; break;
    case ContactState::ContactLoss: w_target = 1; f_target = 0.6; break;  // keep a reduced push to re-establish
    default: w_target = 0; f_target = 0; break;
  }
  out_.force_weight = slew(out_.force_weight, w_target, 1.0 / cfg_.blend_time, dt);
  out_.f_scale = slew(out_.f_scale, f_target, 1.0 / cfg_.blend_time, dt);
  out_.retreat = (out_.state == ContactState::Recovery);
  return out_;
}

}  // namespace kinetra
