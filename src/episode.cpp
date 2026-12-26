#include "kinetra/episode.hpp"
#include <cmath>
#include <stdexcept>

namespace kinetra {
namespace {
void validateEpisodeTimingConfig(const EpisodeConfig& cfg) {
  const double control_dt = cfg.control_dt;
  const double physics_dt = cfg.phys.timestep;
  if (!std::isfinite(control_dt) || control_dt <= 0.0) throw std::invalid_argument("EpisodeConfig::control_dt must be finite and strictly positive");
  if (!std::isfinite(physics_dt) || physics_dt <= 0.0) throw std::invalid_argument("simulator physics timestep must be finite and strictly positive");
  const double timing_ratio = control_dt / physics_dt;
  if (!std::isfinite(timing_ratio) || timing_ratio < 1.0) throw std::invalid_argument("control period must be >= physics period");
  // Documented implementation policy: support up to 1,000,000 control substeps.
  if (timing_ratio > 1000000.0) throw std::invalid_argument("control/physics substep count exceeds supported range");
  const long substeps_ll = std::lround(timing_ratio);
  if (substeps_ll < 1 || substeps_ll > 1000000) throw std::invalid_argument("control/physics substep count is not representable");
  if (std::abs(timing_ratio - static_cast<double>(substeps_ll)) > 1e-9) throw std::invalid_argument("control/physics period ratio must be an integer");
  const double estimator_rate = cfg.est.update_rate_hz;
  if (!std::isfinite(estimator_rate) || estimator_rate <= 0.0) throw std::invalid_argument("EstimatorConfig::update_rate_hz must be finite and strictly positive");
  if (std::abs(estimator_rate * control_dt - 1.0) > 1e-9) throw std::invalid_argument("estimator update rate must equal 1/control_dt");
}

Simulator makeValidatedSimulator(const EpisodeConfig& cfg) {
  validateEpisodeTimingConfig(cfg);
  return Simulator(cfg.plant, cfg.scene, cfg.phys);
}
}  // namespace


EpisodeConfig makeEpisodeConfig(const RobotSpec& robot, const SceneSpec& scene) {
  EpisodeConfig c;
  c.nominal = robot;
  c.plant = robot;
  c.scene = scene;
  c.sup = defaultSupervisorConfig(robot);
  c.q0 = robot.q_home;
  c.est.tool_mass = robot.tool.mass;
  c.est.tool_com_in_sensor = Vec3(0, 0, 0.5 * robot.tool.ft_to_tcp);
  return c;
}

Episode::Episode(const EpisodeConfig& cfg, std::unique_ptr<Task> task)
    : cfg_(cfg),
      kin_(cfg.nominal),
      dyn_(cfg.nominal),
      sim_(makeValidatedSimulator(cfg)),
      ft_([&] { FtSensorConfig f = cfg.ft; f.seed = cfg.seed; return f; }()),
      estimator_(cfg.nominal, [&] { EstimatorConfig e = cfg.est; e.update_rate_hz = e.update_rate_hz; return e; }()),
      sup_(cfg.nominal, cfg.sup),
      ctrl_(makeController(cfg.controller, dyn_, cfg.ctrl_params)),
      task_(std::move(task)) {
  // AUD-002: explicit construction-time validation of the timing contract.
  const double control_dt = cfg.control_dt;
  const double physics_dt = sim_.timestep();
  if (!std::isfinite(control_dt) || control_dt <= 0.0) throw std::invalid_argument("EpisodeConfig::control_dt must be finite and strictly positive");
  if (!std::isfinite(physics_dt) || physics_dt <= 0.0) throw std::invalid_argument("simulator physics timestep must be finite and strictly positive");
  const double timing_ratio = control_dt / physics_dt;
  if (!std::isfinite(timing_ratio) || timing_ratio < 1.0) throw std::invalid_argument("control period must be >= physics period");
  // AUD-002: enforce the documented substep policy before converting the ratio to an integer.
  if (timing_ratio > 1000000.0) throw std::invalid_argument("control/physics substep count exceeds supported range");
  const long substeps_ll = std::lround(timing_ratio);
  if (substeps_ll < 1 || substeps_ll > 1000000) throw std::invalid_argument("control/physics substep count is not representable");
  if (std::abs(timing_ratio - static_cast<double>(substeps_ll)) > 1e-9) throw std::invalid_argument("control/physics period ratio must be an integer");
  // Estimator timing contract: the estimator is invoked once per control tick, so its
  // configured rate must match one update per control period.
  const double estimator_rate = cfg.est.update_rate_hz;
  if (!std::isfinite(estimator_rate) || estimator_rate <= 0.0) throw std::invalid_argument("EstimatorConfig::update_rate_hz must be finite and strictly positive");
  if (std::abs(estimator_rate * control_dt - 1.0) > 1e-9) throw std::invalid_argument("estimator update rate must equal 1/control_dt");
  substeps_ = std::max(1, static_cast<int>(substeps_ll));
  sim_.reset(cfg.q0);
  const FkResult fk = kin_.forward(cfg.q0);
  hold_ref_.q = cfg.q0;
  hold_ref_.x = fk.tcp;
  hold_ref_.q_null = cfg.q0;
}

ResetResult Episode::requestReset(bool operator_ack) {
  // SupervisorInput carries the current observation snapshot to SafetySupervisor::reset.
  // Reset validates the current kinematic/contact/collision safety state and speed limit;
  // controller heartbeat and pending torque are not reset criteria. Recovery braking therefore
  // remains pending until a fresh finite controller command arrives in a later tick.
  SupervisorInput in;
  in.t = sim_.time();
  in.js = sim_.encoders();
  in.contact = estimator_.estimate().wrench;
  in.collision = sim_.groundTruth().link_world_contacts > 0;
  in.controller_heartbeat = last_heartbeat_;
  in.tau_request = last_tau_req_;
  const ResetResult r = sup_.reset(ResetRequest{operator_ack}, in);
  if (r == ResetResult::Accepted) {
    finished_ = false;
    ctrl_->reset();
    // AUD-001: an acknowledged reset is not proof of controller liveness and must not
    // resurrect a previously requested torque. Controller-driven actuation resumes only
    // after a genuinely fresh controller command in a later tick.
    last_tau_req_ = VecN::Zero();
    reset_recovery_pending_ = true;
  }
  return r;
}

bool Episode::tick(bool alive) {
  using clk = std::chrono::steady_clock;
  const auto t_tick0 = clk::now();
  const double t = sim_.time();
  const double dt = cfg_.control_dt;

  // ---- sensor level -------------------------------------------------------------------------------
  Observation obs;
  obs.t = t;
  obs.js = sim_.encoders();
  const FkResult fk = kin_.forward(obs.js.q);
  const Wrench meas = ft_.measure(sim_.rawForceTorque(), t);
  const bool tared_before = estimator_.tared();
  if (!tared_before) estimator_.tare(meas, fk.flange);
  const ContactEstimate& est = estimator_.update(meas, fk.flange, fk.tcp, t);
  obs.contact = est.valid ? est.wrench : Wrench();
  obs.torque_saturated = last_saturated_;

  // ---- reference ----------------------------------------------------------------------------------
  Reference ref = hold_ref_;
  Phase phase = Phase::Tare;
  ContactState cs = ContactState::FreeMotion;
  Vec3 normal = Vec3::UnitZ();
  double fdes_n = 0;
  const bool ready = estimator_.tared() && t >= cfg_.tare_time;
  if (ready) {
    TaskContext ctx;
    ctx.dt = dt;
    ctx.js = obs.js;
    ctx.tcp = fk.tcp;
    ctx.est = &est;
    ctx.kin = &kin_;
    ctx.controller = cfg_.controller;
    if (!task_started_) { task_t0_ = t; task_started_ = true; ctx.t = 0; task_->begin(ctx); }
    ctx.t = t - task_t0_;
    ref = task_->update(ctx);
    phase = task_->phase();
    cs = task_->contactState();
    normal = task_->contactNormal();
    fdes_n = task_->desiredNormalForce();
    if (task_->status() != TaskStatus::Running) finished_ = true;
    if (ctx.t > cfg_.max_time) { timed_out_ = true; finished_ = true; }
  }

  // ---- controller (timed) ---------------------------------------------------------------------------
  const auto t_c0 = clk::now();
  VecN tau_req = last_tau_req_;
  if (alive) {
    tau_req = ctrl_->compute(obs, ref, dt);
    if (tau_req.allFinite()) {
      last_heartbeat_ = t;
      reset_recovery_pending_ = false;
    }
  }
  // A stalled controller must use the supervisor's existing safe braking policy,
  // never replay a historical or reset-cleared command.
  if (reset_recovery_pending_ && !alive) tau_req = VecN::Zero();
  const double ctrl_us = std::chrono::duration<double, std::micro>(clk::now() - t_c0).count();
  last_tau_req_ = tau_req;

  // ---- supervisor ----------------------------------------------------------------------------------
  const GroundTruth gt0 = sim_.groundTruth();
  SupervisorInput sin;
  sin.t = t;
  sin.js = obs.js;
  sin.contact = obs.contact;
  sin.collision = gt0.link_world_contacts > 0;  // simulated collision detector (documented simulator dependency)
  sin.controller_heartbeat = last_heartbeat_;
  sin.tau_request = tau_req;
  // AUD-001: while recovery is pending, explicitly request the supervisor's braking policy.
  // Zero requested torque is not itself a braking command.
  sin.brake_request = reset_recovery_pending_;
  sup_out_.emplace(sup_.filter(sin, dt));
  const SupervisorOutput& so = *sup_out_;
  last_saturated_ = so.saturated;

  // ---- telemetry (evaluation uses ground truth; controller did not) ------------------------------------
  TelemetryFrame& f = frame_;
  f = TelemetryFrame();
  f.t = t;
  for (int i = 0; i < kDof; ++i) {
    f.q[i] = obs.js.q[i]; f.qd[i] = obs.js.qd[i];
    f.tau_req[i] = tau_req[i]; f.tau_cmd[i] = so.tau.value()[i];
  }
  for (int i = 0; i < 3; ++i) {
    f.tcp[i] = fk.tcp.p[i]; f.ref[i] = ref.x.p[i]; f.tcp_true[i] = gt0.tcp.p[i];
    f.f_est[i] = obs.contact.f[i]; f.f_true[i] = gt0.tool_contact.f[i];
    f.n_est[i] = obs.contact.n[i]; f.n_true[i] = gt0.tool_contact.n[i];
  }
  for (int c = 0; c < 3; ++c)
    for (int r = 0; r < 3; ++r) f.ref_R[3 * c + r] = ref.x.R(r, c);
  const Vec6 e = poseError(ref.x, fk.tcp);
  f.pos_err = e.head<3>().norm();
  f.rot_err = e.tail<3>().norm();
  f.f_est_n = obs.contact.f.dot(normal);
  f.f_true_n = gt0.tool_contact.f.dot(normal);
  f.f_des_n = fdes_n;
  f.ctrl_us = ctrl_us;
  f.contact_state = static_cast<int>(cs);
  f.safety_state = static_cast<int>(so.state);
  f.fault_bits = static_cast<int>(so.fault);
  // Validity is explicit: a consumer must show UNKNOWN when the supervisor did not produce the value.
  f.safety_valid = sup_out_ ? 1 : 0;
  f.fault_valid = sup_out_ ? 1 : 0;
  f.phase = (so.state == SafetyState::Faulted) ? static_cast<int>(Phase::Fault) : static_cast<int>(phase);
  f.in_contact_est = est.in_contact ? 1 : 0;
  f.saturated = so.saturated ? 1 : 0;
  f.link_collision = gt0.link_world_contacts;
  f.tool_contacts = gt0.tool_contacts;

  // ---- plant ------------------------------------------------------------------------------------------
  if (disturbance_) sim_.setExternalWrench(disturbance_(t));
  sim_.step(so.tau, substeps_);
  if (so.state == SafetyState::Faulted && cfg_.stop_on_fault) finished_ = true;

  f.tick_us = std::chrono::duration<double, std::micro>(clk::now() - t_tick0).count();
  if (on_frame_) on_frame_(f);
  return !finished_;
}

}  // namespace kinetra
