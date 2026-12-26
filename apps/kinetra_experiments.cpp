// KINETRA quantitative experiment suite: runs Experiments A-E with deterministic seeds,
// writes per-trial raw CSV telemetry and results/experiment_summary.json.
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
#include "kinetra/planner.hpp"
#include "kinetra/tasks.hpp"

using namespace kinetra;

namespace {

double percentile(std::vector<double> v, double p) {
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  const double idx = p * static_cast<double>(v.size() - 1);
  const size_t lo = static_cast<size_t>(std::floor(idx));
  const size_t hi = static_cast<size_t>(std::ceil(idx));
  const double f = idx - lo;
  return v[lo] * (1.0 - f) + v[hi] * f;
}

struct LatencyStats { double mean = 0, median = 0, p95 = 0, p99 = 0, max = 0; };

LatencyStats latencyStats(const std::vector<double>& v) {
  LatencyStats s;
  if (v.empty()) return s;
  double sum = 0;
  for (double x : v) sum += x;
  s.mean = sum / v.size();
  s.median = percentile(v, 0.5);
  s.p95 = percentile(v, 0.95);
  s.p99 = percentile(v, 0.99);
  s.max = *std::max_element(v.begin(), v.end());
  return s;
}

std::string jstr(const std::string& s) {
  std::string o;
  for (char c : s) {
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if (c == '\n') o += ' ';
    else o += c;
  }
  return o;
}

// JSON number or null: a metric with no valid measurement is written as null, never as 0.
std::string jnum(double v) {
  if (!std::isfinite(v)) return "null";
  std::ostringstream o;
  o << std::setprecision(8) << v;
  return o.str();
}

// Experiment verdict, kept separate from task completion and fault state:
//  PASS           task completed, no fault, a valid measurement exists, acceptance criteria met, integrity clean
//  DEGRADED       the run ended without fault but a criterion was missed, or the simulation reported
//                 recoverable instability (MuJoCo warnings / auto-resets): evidence is qualified, not clean
//  FAIL           task failed or timed out, or a safety fault latched
//  EXPECTED_ABORT the trial aborts by design (force-limit scenario); the abort is the expected outcome
//  INVALID        no trustworthy measurement: no samples, or a clock discontinuity that makes the
//                 recorded timeline unsound
enum class Verdict { Pass, Degraded, Fail, ExpectedAbort, Invalid };

const char* verdictName(Verdict v) {
  switch (v) {
    case Verdict::Pass: return "PASS";
    case Verdict::Degraded: return "DEGRADED";
    case Verdict::Fail: return "FAIL";
    case Verdict::ExpectedAbort: return "EXPECTED_ABORT";
    case Verdict::Invalid: return "INVALID";
  }
  return "INVALID";
}

Verdict classify(bool expect_abort, bool abort_observed, bool faulted, bool task_failed, bool timed_out,
                 bool have_samples, bool criteria_met, const SimIntegrity& integ, std::string& why) {
  // EXPECTED_ABORT requires an observed abort (task failed for the expected reason) in a scenario that
  // was designed to abort. Configuration alone is not evidence: if the scenario expected an abort but
  // the trial completed or timed out, that is not an expected abort.
  if (expect_abort && abort_observed && !faulted) {
    why = "abort observed as designed for this scenario";
    return Verdict::ExpectedAbort;
  }
  if (faulted) { why = "safety fault latched"; return Verdict::Fail; }
  if (task_failed) { why = "task reported failure"; return Verdict::Fail; }
  if (expect_abort) { why = "scenario expects an abort but none was observed as specified"; return Verdict::Fail; }
  if (timed_out) { why = "episode timed out"; return Verdict::Fail; }
  if (!have_samples) { why = "no valid measurement samples"; return Verdict::Invalid; }
  if (integ.time_discontinuities > 0) { why = "simulation clock discontinuity: timeline unsound"; return Verdict::Invalid; }
  if (!criteria_met) { why = "acceptance criteria not met"; return Verdict::Degraded; }
  if (!integ.clean()) {
    why = "criteria met but the simulation reported recoverable instability (auto-reset/warnings): qualified";
    return Verdict::Degraded;
  }
  why = "criteria met";
  return Verdict::Pass;
}

std::string integrityJson(const SimIntegrity& g) {
  std::ostringstream o;
  o << "{\"clean\":" << (g.clean() ? "true" : "false")
    << ",\"unstable\":" << (g.unstable() ? "true" : "false")
    << ",\"nan_resets\":" << g.nan_resets
    << ",\"time_discontinuities\":" << g.time_discontinuities
    << ",\"last_time_gap_s\":" << jnum(g.last_time_gap) << ",\"warnings\":{";
  for (int w = 0; w < kNumSimWarnings; ++w) {
    if (w) o << ",";
    o << "\"" << simWarningName(w) << "\":" << g.warning_count[w];
  }
  o << "}}";
  return o.str();
}

struct TrackResult {
  std::string controller;
  int status = 0;
  FaultCode fault = FaultCode::None;
  double rms_pos = 0, max_pos = 0, rms_rot = 0, max_rot = 0;
  LatencyStats ctrl, tick;
  int frames = 0;
  std::string raw;
  // Separate concerns: task completion, acceptance, fault state, verdict.
  bool timed_out = false;
  int samples = 0;
  SimIntegrity integ;
  Verdict verdict = Verdict::Invalid;
  std::string verdict_reason;
};

TrackResult runTrackTrial(ControllerKind ck, const std::string& raw_csv) {
  TrackResult out;
  out.controller = controllerKindName(ck);
  out.raw = raw_csv;
  RobotSpec r = makeKr7();
  Kinematics kin(r);
  const Pose p0 = kin.tcpPose(r.q_home);
  auto path = [p0](double s) {
    const Vec3 d(0.10 * std::sin(2 * kPi * s), 0.08 * std::sin(4 * kPi * s), 0.05 * (1 - std::cos(2 * kPi * s)));
    const Vec3 w = 0.25 * std::sin(2 * kPi * s) * Vec3(1, 0.5, 0);
    return Pose(so3Exp(w) * p0.R, p0.p + d);
  };
  CartesianTrajectory tr(path, 4.0);
  ReferenceTable tab = buildReferenceTable(tr, kin, r.q_home, r.q_home);
  EpisodeConfig cfg = makeEpisodeConfig(r, sceneEmpty());
  cfg.controller = ck;
  cfg.seed = 1;
  Episode ep(cfg, std::make_unique<TrackingTask>(tab, r.q_home));
  CsvWriter csv(raw_csv);
  double se = 0, re = 0, mx = 0, mr = 0;
  int n = 0;
  std::vector<double> ctrl, tick;
  // The tick that ends the episode (task end or latched fault) still produces a frame: process it
  // before leaving, so the terminal frame is never dropped from the recording.
  for (;;) {
    const bool alive = ep.tick();
    const TelemetryFrame& f = ep.frame();
    csv.write(f);
    if (f.t > 0.3) {
      se += f.pos_err * f.pos_err;
      re += f.rot_err * f.rot_err;
      mx = std::max(mx, f.pos_err);
      mr = std::max(mr, f.rot_err);
      ctrl.push_back(f.ctrl_us);
      tick.push_back(f.tick_us);
      ++n;
    }
    ++out.frames;
    if (!alive) break;
  }
  out.status = static_cast<int>(ep.taskStatus());
  out.fault = ep.fault();
  out.timed_out = ep.timedOut();
  out.samples = n;
  out.integ = ep.simIntegrity();
  // No zero metrics without samples: an empty window is NaN, serialized as null.
  out.rms_pos = n ? std::sqrt(se / n) : NAN;
  out.max_pos = n ? mx : NAN;
  out.rms_rot = n ? std::sqrt(re / n) : NAN;
  out.max_rot = n ? mr : NAN;
  out.ctrl = latencyStats(ctrl);
  out.tick = latencyStats(tick);
  // Acceptance: the tracking task completed and the measured pose error stayed sub-centimetre.
  const bool criteria = ep.taskStatus() == TaskStatus::Succeeded && n > 0 && out.rms_pos < 0.01 && out.rms_rot < 0.05;
  out.verdict = classify(false, false, ep.fault() != FaultCode::None, ep.taskStatus() == TaskStatus::Failed,
                         ep.timedOut(), n > 0, criteria, out.integ, out.verdict_reason);
  return out;
}

struct SurfaceParams {
  double tilt = 0.0;
  bool force_control = true;
  double mu = 0.4, k = 300.0, d = 5.0;
  double noise_f = 0.05, noise_t = 0.003;
  uint64_t seed = 1;
  // Controller under test. Defaults to the hybrid baseline so every pre-existing case is unchanged.
  ControllerKind controller = ControllerKind::HybridForcePosition;
  // Ablation knob: override the hybrid linear bandwidth for THIS trial only (the library default
  // in HybridGains is untouched). 0 keeps the default.
  double hyb_wn_lin = 0.0;
  double dist_amp = 0.0, dist_t0 = 0.0, dist_t1 = 0.0;
  double impedance_kz = 21400.0, peg_force_limit = 45.0;
  bool expect_abort = false;  // the scenario is designed to end in a task abort
  // Typed failure cause the observed abort must report for EXPECTED_ABORT. Matching on the enum
  // rather than on failureReason() text keeps the verdict independent of message wording;
  // configuration alone is not evidence.
  TaskFailure expect_abort_cause = TaskFailure::ForceLimitExceeded;
};

struct SurfaceResult {
  std::string controller;
  int status = 0;
  FaultCode fault = FaultCode::None;
  // NaN means "no valid measurement in the window" and is serialized as null.
  double mean = NAN, err_rms = NAN, peak = NAN, duty = NAN, settling = -1, max_pos = NAN, t = 0;
  LatencyStats ctrl;  // controller compute time, measured only inside the contact window
  int stable_n = 0;
  std::string raw, reason;
  TaskFailure cause = TaskFailure::None;
  bool abort_observed = false;  // failed for the scenario's expected abort cause
  bool timed_out = false;
  SimIntegrity integ;
  Verdict verdict = Verdict::Invalid;
  std::string verdict_reason;
};

SurfaceResult runSurfaceTrial(const SurfaceParams& p, const std::string& raw_csv) {
  SurfaceResult out;
  out.raw = raw_csv;
  out.controller = controllerKindName(p.controller);
  RobotSpec r = makeKr7();
  SurfaceTaskConfig sc;
  sc.tilt_deg = p.tilt;
  sc.force_control = p.force_control;
  sc.impedance_kz = p.impedance_kz;
  EpisodeConfig cfg = makeEpisodeConfig(r, sceneSurface(p.tilt));
  cfg.max_time = 30.0;
  cfg.seed = p.seed;
  cfg.controller = p.controller;
  if (p.hyb_wn_lin > 0.0) cfg.ctrl_params.hyb.wn_lin = p.hyb_wn_lin;
  cfg.phys.contact_mu = p.mu;
  cfg.phys.contact_stiffness = p.k;
  cfg.phys.contact_damping = p.d;
  cfg.ft.noise_force_std = p.noise_f;
  cfg.ft.noise_torque_std = p.noise_t;
  Episode ep(cfg, std::make_unique<SurfaceTask>(sc));
  if (p.dist_amp != 0.0) {
    ep.setDisturbance([p](double t) {
      Wrench w;
      if (t >= p.dist_t0 && t <= p.dist_t1) w.f = Vec3(p.dist_amp, 0.0, 0.0);
      return w;
    });
  }
  CsvWriter csv(raw_csv);
  double sum = 0, err2 = 0, peak = 0, posmax = 0, t_stable = -1, t_settle = -1, in_band = -1;
  int n = 0, contact = 0;
  std::vector<double> ctrl;
  for (;;) {
    const bool alive = ep.tick();
    const TelemetryFrame& f = ep.frame();
    csv.write(f);
    // Measurement window: frames in StableContact, after a 0.5 s settling exclusion measured from
    // the first stable frame. mean/err_rms/peak use the TRUE normal force (f_true_n); contact duty is
    // (# frames with tool_contacts > 0) / (# frames in the window).
    if (f.contact_state == static_cast<int>(ContactState::StableContact)) {
      if (t_stable < 0) t_stable = f.t;
      if (t_settle < 0) {  // settling: 0.2 s continuously within +/-0.5 N of the desired force
        if (std::abs(f.f_true_n - sc.f_des) <= 0.5) {
          if (in_band < 0) in_band = f.t;
          if (f.t - in_band >= 0.2) t_settle = f.t - t_stable;
        } else in_band = -1;
      }
      if (f.t > t_stable + 0.5) {
        sum += f.f_true_n;
        err2 += (f.f_true_n - sc.f_des) * (f.f_true_n - sc.f_des);
        peak = std::max(peak, f.f_true_n);
        contact += f.tool_contacts > 0 ? 1 : 0;
        posmax = std::max(posmax, f.pos_err);
        // Compute overhead is measured on the same frames as the force metrics so the
        // controller comparison is like-for-like.
        ctrl.push_back(f.ctrl_us);
        ++n;
      }
    }
    if (!alive) break;
  }
  out.ctrl = latencyStats(ctrl);
  out.status = static_cast<int>(ep.taskStatus());
  out.fault = ep.fault();
  out.timed_out = ep.timedOut();
  out.integ = ep.simIntegrity();
  out.stable_n = n;
  out.mean = n ? sum / n : NAN;
  out.err_rms = n ? std::sqrt(err2 / n) : NAN;
  out.peak = n ? peak : NAN;
  out.duty = n ? double(contact) / n : NAN;
  out.settling = t_settle;
  out.max_pos = n ? posmax : NAN;
  out.t = ep.time();
  out.reason = ep.task().failureReason();
  out.cause = ep.task().failureCause();
  // Acceptance: the surface task completed, settled in band, and stayed in contact for >= 95% of the window.
  const bool criteria = ep.taskStatus() == TaskStatus::Succeeded && n > 0 && t_settle >= 0.0 && out.duty >= 0.95;
  // An abort is only "expected" if the task actually failed with the scenario's expected cause.
  out.abort_observed = ep.taskStatus() == TaskStatus::Failed && out.cause == p.expect_abort_cause;
  out.verdict = classify(p.expect_abort, out.abort_observed, ep.fault() != FaultCode::None,
                         ep.taskStatus() == TaskStatus::Failed, ep.timedOut(), n > 0, criteria, out.integ,
                         out.verdict_reason);
  return out;
}
struct PegResult {
  std::string controller;
  int status = 0;
  FaultCode fault = FaultCode::None;
  // peak_force is the peak of the NORMAL component (f_true_n); insert_mean_force the mean normal
  // component over Insert/Hold frames. Neither is the total contact-force magnitude.
  double depth_mm = 0, peak_force = NAN, insert_mean_force = NAN, t = 0, offset_mm = 0;
  int retries = 0;
  std::string raw, reason;
  TaskFailure cause = TaskFailure::None;
  bool abort_observed = false;  // failed for the scenario's expected abort cause
  bool timed_out = false;
  int insert_samples = 0;
  SimIntegrity integ;
  Verdict verdict = Verdict::Invalid;
  std::string verdict_reason;
};

PegResult runPegTrial(double offx, double offy, const SurfaceParams& p, const std::string& raw_csv) {
  PegResult out;
  out.raw = raw_csv;
  out.controller = controllerKindName(p.controller);
  out.offset_mm = std::sqrt(offx * offx + offy * offy) * 1000.0;
  RobotSpec r = makeKr7(ToolSpec{ToolType::Peg});
  HoleFixture hf;
  hf.enabled = true;
  hf.pose = Pose(Mat3::Identity(), Vec3(0.60, 0.0, 0.12));
  EpisodeConfig cfg = makeEpisodeConfig(r, scenePegInHole(hf));
  cfg.max_time = 35.0;
  cfg.seed = p.seed;
  cfg.controller = p.controller;
  if (p.hyb_wn_lin > 0.0) cfg.ctrl_params.hyb.wn_lin = p.hyb_wn_lin;
  cfg.phys.contact_mu = p.mu;
  cfg.phys.contact_stiffness = p.k;
  cfg.phys.contact_damping = p.d;
  cfg.ft.noise_force_std = p.noise_f;
  cfg.ft.noise_torque_std = p.noise_t;
  PegTaskConfig pc;
  pc.nominal_hole = Pose(hf.pose.R, hf.pose.p + Vec3(offx, offy, 0.0));
  pc.force_limit = p.peg_force_limit;
  Episode ep(cfg, std::make_unique<PegTask>(pc));
  CsvWriter csv(raw_csv);
  double peak = 0, fsum = 0;
  int fn = 0;
  for (;;) {
    const bool alive = ep.tick();
    const TelemetryFrame& f = ep.frame();
    csv.write(f);
    peak = std::max(peak, f.f_true_n);
    if (f.phase == static_cast<int>(Phase::Insert) || f.phase == static_cast<int>(Phase::Hold)) {
      fsum += f.f_true_n;
      ++fn;
    }
    if (!alive) break;
  }
  const GroundTruth gt = ep.sim().groundTruth();
  const double depth = (gt.tcp.p - hf.pose.p).dot(hf.pose.R.col(2));
  out.status = static_cast<int>(ep.taskStatus());
  out.fault = ep.fault();
  out.timed_out = ep.timedOut();
  out.integ = ep.simIntegrity();
  out.insert_samples = fn;
  out.depth_mm = -depth * 1000.0;
  out.peak_force = peak;
  out.insert_mean_force = fn ? fsum / fn : NAN;
  out.t = ep.time();
  out.reason = ep.task().failureReason();
  out.cause = ep.task().failureCause();
  if (auto* pt = dynamic_cast<PegTask*>(&ep.task())) out.retries = pt->retries();
  // Acceptance: the peg seated (task succeeded) with a positive measured insertion depth.
  const bool criteria = ep.taskStatus() == TaskStatus::Succeeded && out.depth_mm > 0.0;
  // An abort is only "expected" if the task actually failed with the scenario's expected cause.
  out.abort_observed = ep.taskStatus() == TaskStatus::Failed && out.cause == p.expect_abort_cause;
  out.verdict = classify(p.expect_abort, out.abort_observed, ep.fault() != FaultCode::None,
                         ep.taskStatus() == TaskStatus::Failed, ep.timedOut(), true, criteria, out.integ,
                         out.verdict_reason);
  return out;
}

struct ObstacleResult {
  int status = 0;
  FaultCode fault = FaultCode::None;
  int plan_iterations = 0, plan_nodes = 0, link_collisions = 0;
  // plan_ms is the PLANNER's computation time in milliseconds (a different quantity from the
  // microsecond controller/tick latencies reported for the other experiments).
  double plan_ms = 0, planned_clearance = 0, exec_clearance = NAN, tcp_length = 0;
  double min_manip = NAN, min_margin = NAN, max_pos_err = NAN, duration = 0, rms_accel = 0;
  bool plan_success = false;
  std::string raw, reason;
  bool timed_out = false;
  SimIntegrity integ;
  Verdict verdict = Verdict::Invalid;
  std::string verdict_reason;
};

ObstacleResult runObstacleTrial(const std::string& raw_csv) {
  ObstacleResult out;
  out.raw = raw_csv;
  RobotSpec r = makeKr7();
  SceneSpec scene = sceneAvoidance();
  Kinematics kin(r);
  InverseKinematics ik(kin);
  CollisionChecker cc(r, scene);
  const Mat3 R0 = kin.tcpPose(r.q_home).R;
  auto solveClear = [&](const Vec3& p) -> VecN {
    auto sols = ik.solveMany(Pose(R0, p), r.q_home, 20, 11);
    for (const auto& s : sols) if (cc.clearance(s.q) > 0.02) return s.q;
    return VecN::Zero();
  };
  const VecN q_start = solveClear(Vec3(0.52, -0.20, 0.38));
  const VecN q_goal = solveClear(Vec3(0.52, 0.20, 0.38));
  JointLimits lim = JointLimits::fromSpec(r, 0.5, 3.0);
  PlannerConfig pc;
  pc.seed = 7; pc.max_iterations = 4000; pc.safety_margin = 0.008;
  Planner planner(r, scene, pc);
  const PlanResult pr = planner.plan(q_start, q_goal, lim);
  out.plan_success = pr.success;
  out.plan_iterations = pr.iterations;
  out.plan_nodes = pr.nodes;
  out.plan_ms = pr.planning_ms;
  out.planned_clearance = pr.metrics.min_clearance;
  out.rms_accel = pr.metrics.smoothness_rms_accel;
  out.duration = pr.metrics.duration;
  if (!pr.success) {
    out.reason = pr.reason;
    out.verdict = Verdict::Fail;
    out.verdict_reason = "planner failed to find a path";
    return out;
  }
  JointTrajectory jt = JointTrajectory::fromPath(pr.path, lim, 1.05);
  EpisodeConfig cfg = makeEpisodeConfig(r, scene);
  cfg.max_time = jt.duration() + 3.0;
  cfg.q0 = q_start;
  Episode ep(cfg, std::make_unique<JointTrajectoryTask>(jt));
  CsvWriter csv(raw_csv);
  double min_clr = 1e9, min_man = 1e9, min_margin = 1e9, path_len = 0.0, mx_pos = 0.0;
  Vec3 prev_p;
  bool first = true;
  for (;;) {
    const bool alive = ep.tick();
    const TelemetryFrame& f = ep.frame();
    csv.write(f);
    const GroundTruth gt = ep.sim().groundTruth();
    if (!first && f.t > 0.3) path_len += (gt.tcp.p - prev_p).norm();
    prev_p = gt.tcp.p;
    first = false;
    if (f.t > 0.3) {
      min_clr = std::min(min_clr, cc.clearance(Eigen::Map<const VecN>(f.q)));
      min_man = std::min(min_man, kin.manipulability(Eigen::Map<const VecN>(f.q)));
      double margin = 1e9;
      for (int i = 0; i < kDof; ++i) margin = std::min(margin, std::min(f.q[i] - r.joints[i].q_min, r.joints[i].q_max - f.q[i]));
      min_margin = std::min(min_margin, margin);
      mx_pos = std::max(mx_pos, f.pos_err);
      out.link_collisions += f.link_collision;
    }
    if (!alive) break;
  }
  out.status = static_cast<int>(ep.taskStatus());
  out.fault = ep.fault();
  out.timed_out = ep.timedOut();
  out.integ = ep.simIntegrity();
  const bool measured = min_clr < 1e8;
  out.exec_clearance = measured ? min_clr : NAN;
  out.min_manip = measured ? min_man : NAN;
  out.min_margin = measured ? min_margin : NAN;
  out.tcp_length = path_len;
  out.max_pos_err = measured ? mx_pos : NAN;
  out.reason = ep.task().failureReason();
  // Acceptance: trajectory executed, no link collision, and positive clearance kept throughout.
  const bool criteria = ep.taskStatus() == TaskStatus::Succeeded && measured && out.link_collisions == 0 &&
                        min_clr > 0.0;
  out.verdict = classify(false, false, ep.fault() != FaultCode::None, ep.taskStatus() == TaskStatus::Failed,
                         ep.timedOut(), measured, criteria, out.integ, out.verdict_reason);
  return out;
}
int runMain(const std::string& dir) {
  std::ofstream j(dir + "/experiment_summary.json");
  if (!j) { std::cerr << "cannot write " << dir << "/experiment_summary.json\n"; return 1; }
  j << std::setprecision(8);
  j << "{\"schema\":\"kinetra_experiment_summary_v1\",\"simulation_only\":true,";
  j << "\"control_dt\":0.001,\"physics_dt\":0.0005,";
  j << "\"units\":{\"ctrl_us\":\"us\",\"tick_us\":\"us\",\"plan_ms\":\"ms\",\"time\":\"s\",\"force\":\"N\",\"length\":\"m\"},";
  // Seeds actually used per trial (A, B, C and E set them in the trial runs; D uses the planner seed 7).
  // E runs each scenario up to three times (hybrid baseline, adaptive, hybrid low-bandwidth ablation)
  // on the same seed, so each seed appears up to three times and every variant is matched.
  // Tuning and evaluation are kept apart: the adaptive gains were chosen against the seeds below in
  // `tuning`; the `evaluation` seeds are the ones the reported comparison is read from.
  j << "\"seeds\":{\"A\":[1,1,1,1],\"B\":[1,2,3],\"C\":[10,11,12,13],\"D\":7,"
       "\"E\":[21,22,23,24,25,26,27,28,21,22,23,24,25,26,27,28,21,22,23,24,25,26],"
       "\"tuning\":[21,22,23,24],\"evaluation\":[25,26,27,28]},\n";
  j << "\"verdict_semantics\":{\"PASS\":\"task completed, no fault, valid measurement, criteria met, clean simulation integrity\","
       "\"DEGRADED\":\"no fault but a criterion missed, or recoverable simulation instability: evidence qualified\","
       "\"FAIL\":\"task failed/timed out or a safety fault latched\","
       "\"EXPECTED_ABORT\":\"the scenario was designed to abort AND an abort was observed for the expected reason (configuration alone is insufficient)\","
       "\"INVALID\":\"no trustworthy measurement (no samples or clock discontinuity)\"},\n";
  j << "\"A\":[\n";
  const ControllerKind kinds[4] = {ControllerKind::PdGravity, ControllerKind::ComputedTorque,
                                   ControllerKind::CartesianImpedance, ControllerKind::HybridForcePosition};
  for (int i = 0; i < 4; ++i) {
    const TrackResult r = runTrackTrial(kinds[i], dir + "/raw_A_" + controllerKindName(kinds[i]) + ".csv");
    if (i) j << ",\n";
    j << "{\"controller\":\"" << r.controller << "\",\"status\":" << r.status
      << ",\"timed_out\":" << (r.timed_out ? "true" : "false")
      << ",\"fault\":\"" << faultNames(r.fault) << "\",\"verdict\":\"" << verdictName(r.verdict)
      << "\",\"verdict_reason\":\"" << jstr(r.verdict_reason) << "\",\"samples\":" << r.samples
      << ",\"rms_pos_err_m\":" << jnum(r.rms_pos)
      << ",\"max_pos_err_m\":" << jnum(r.max_pos) << ",\"rms_rot_err_rad\":" << jnum(r.rms_rot)
      << ",\"max_rot_err_rad\":" << jnum(r.max_rot) << ",\"ctrl_us\":{\"mean\":" << jnum(r.ctrl.mean)
      << ",\"median\":" << jnum(r.ctrl.median) << ",\"p95\":" << jnum(r.ctrl.p95) << ",\"p99\":" << jnum(r.ctrl.p99)
      << ",\"max\":" << jnum(r.ctrl.max) << "},\"tick_us\":{\"median\":" << jnum(r.tick.median)
      << ",\"p95\":" << jnum(r.tick.p95) << ",\"p99\":" << jnum(r.tick.p99) << ",\"max\":" << jnum(r.tick.max)
      << "},\"integrity\":" << integrityJson(r.integ) << ",\"raw_csv\":\"" << r.raw << "\"}";
    std::cout << "A " << r.controller << " verdict=" << verdictName(r.verdict) << " rms_pos=" << r.rms_pos
              << " status=" << r.status << " fault=" << faultNames(r.fault) << "\n";
  }
  j << "\n],\n";

  j << "\"B\":[\n";
  struct BCase { std::string name; SurfaceParams p; };
  const std::vector<BCase> b_cases = {
      {"flat_hybrid", SurfaceParams{}},
      {"tilted_20deg_hybrid", [] { SurfaceParams p; p.tilt = 20.0; p.seed = 2; return p; }()},
      {"flat_open_loop_offset", [] { SurfaceParams p; p.force_control = false; p.seed = 3; return p; }()}};
  for (size_t i = 0; i < b_cases.size(); ++i) {
    const SurfaceResult r = runSurfaceTrial(b_cases[i].p, dir + "/raw_B_" + b_cases[i].name + ".csv");
    if (i) j << ",\n";
    j << "{\"name\":\"" << b_cases[i].name << "\",\"tilt_deg\":" << b_cases[i].p.tilt
      << ",\"force_control\":" << (b_cases[i].p.force_control ? "true" : "false")
      << ",\"seed\":" << b_cases[i].p.seed
      << ",\"status\":" << r.status << ",\"timed_out\":" << (r.timed_out ? "true" : "false")
      << ",\"fault\":\"" << faultNames(r.fault) << "\",\"verdict\":\"" << verdictName(r.verdict)
      << "\",\"verdict_reason\":\"" << jstr(r.verdict_reason) << "\",\"stable_samples\":"
      << r.stable_n << ",\"mean_normal_force_N\":" << jnum(r.mean) << ",\"force_err_rms_N\":" << jnum(r.err_rms)
      << ",\"peak_normal_force_N\":" << jnum(r.peak) << ",\"contact_duty\":" << jnum(r.duty)
      << ",\"settling_s\":" << r.settling << ",\"max_pos_err_m\":" << jnum(r.max_pos)
      << ",\"duration_s\":" << r.t << ",\"reason\":\"" << jstr(r.reason)
      << "\",\"integrity\":" << integrityJson(r.integ) << ",\"raw_csv\":\"" << r.raw << "\"}";
    std::cout << "B " << b_cases[i].name << " verdict=" << verdictName(r.verdict) << " mean=" << r.mean
              << " rms=" << r.err_rms << " peak=" << r.peak << " status=" << r.status
              << " fault=" << faultNames(r.fault) << "\n";
  }
  j << "\n],\n";

  j << "\"C\":[\n";
  struct CCase { std::string name; double ox, oy; SurfaceParams p; };
  std::vector<CCase> c_cases = {
      {"nominal_offset_0mm", 0.0, 0.0, SurfaceParams{}},
      {"lateral_offset_1p5mm", 0.0015, 0.0, SurfaceParams{}},
      {"lateral_offset_1p5mm_oblique", 0.0012, 0.0009, SurfaceParams{}},
      {"force_limit_abort_3N", 0.0015, 0.0, [] { SurfaceParams p; p.peg_force_limit = 3.0; p.expect_abort = true; return p; }()}};
  for (size_t i = 0; i < c_cases.size(); ++i) {
    SurfaceParams p = c_cases[i].p; p.seed = static_cast<uint64_t>(10 + i);
    const PegResult r = runPegTrial(c_cases[i].ox, c_cases[i].oy, p, dir + "/raw_C_" + c_cases[i].name + ".csv");
    if (i) j << ",\n";
    j << "{\"name\":\"" << c_cases[i].name << "\",\"seed\":" << p.seed
      << ",\"nominal_offset_mm\":" << r.offset_mm
      << ",\"status\":" << r.status << ",\"timed_out\":" << (r.timed_out ? "true" : "false")
      << ",\"fault\":\"" << faultNames(r.fault) << "\",\"verdict\":\"" << verdictName(r.verdict)
      << "\",\"verdict_reason\":\"" << jstr(r.verdict_reason)
      << "\",\"abort_expected\":" << (p.expect_abort ? "true" : "false")
      << ",\"abort_expected_cause\":\"" << taskFailureName(p.expect_abort_cause)
      << "\",\"abort_observed\":" << (r.abort_observed ? "true" : "false")
      << ",\"failure_cause\":\"" << taskFailureName(r.cause) << "\""
      << ",\"insert_samples\":" << r.insert_samples
      << ",\"insertion_depth_mm\":" << jnum(r.depth_mm) << ",\"peak_normal_force_N\":" << jnum(r.peak_force)
      << ",\"insert_mean_normal_force_N\":" << jnum(r.insert_mean_force) << ",\"retries\":" << r.retries
      << ",\"duration_s\":" << r.t << ",\"reason\":\"" << jstr(r.reason)
      << "\",\"integrity\":" << integrityJson(r.integ) << ",\"raw_csv\":\"" << r.raw << "\"}";
    std::cout << "C " << c_cases[i].name << " verdict=" << verdictName(r.verdict) << " depth_mm=" << r.depth_mm
              << " peak=" << r.peak_force << " status=" << r.status << " fault=" << faultNames(r.fault)
              << " retries=" << r.retries << "\n";
  }
  j << "\n],\n";

  const ObstacleResult d = runObstacleTrial(dir + "/raw_D_obstacle_avoidance.csv");
  j << "\"D\":{\"status\":" << d.status << ",\"timed_out\":" << (d.timed_out ? "true" : "false")
    << ",\"fault\":\"" << faultNames(d.fault) << "\",\"verdict\":\"" << verdictName(d.verdict)
    << "\",\"verdict_reason\":\"" << jstr(d.verdict_reason)
    << "\",\"plan_success\":" << (d.plan_success ? "true" : "false")
    << ",\"plan_iterations\":" << d.plan_iterations << ",\"plan_nodes\":" << d.plan_nodes
    << ",\"plan_ms\":" << jnum(d.plan_ms) << ",\"planned_min_clearance_m\":" << jnum(d.planned_clearance)
    << ",\"executed_min_clearance_m\":" << jnum(d.exec_clearance) << ",\"tcp_path_length_m\":" << jnum(d.tcp_length)
    << ",\"duration_s\":" << jnum(d.duration) << ",\"rms_joint_accel_rad_s2\":" << jnum(d.rms_accel)
    << ",\"min_manipulability\":" << jnum(d.min_manip) << ",\"min_joint_margin_rad\":" << jnum(d.min_margin)
    << ",\"max_pos_err_m\":" << jnum(d.max_pos_err) << ",\"link_collisions\":" << d.link_collisions
    << ",\"reason\":\"" << jstr(d.reason) << "\",\"integrity\":" << integrityJson(d.integ)
    << ",\"raw_csv\":\"" << d.raw << "\"},\n";
  std::cout << "D verdict=" << verdictName(d.verdict) << " plan_success=" << d.plan_success
            << " clearance=" << d.exec_clearance << " tcp_len=" << d.tcp_length << " status=" << d.status
            << " fault=" << faultNames(d.fault) << "\n";

  j << "\"E\":[\n";
  struct ECase { std::string name; bool peg; double ox, oy; SurfaceParams p; };
  std::vector<ECase> e_cases;
  { SurfaceParams p; p.seed = 21; e_cases.push_back({"surface_nominal", false, 0, 0, p}); }
  { SurfaceParams p; p.mu = 0.7; p.seed = 22; e_cases.push_back({"surface_high_friction_mu0p7", false, 0, 0, p}); }
  { SurfaceParams p; p.mu = 0.2; p.seed = 23; e_cases.push_back({"surface_low_friction_mu0p2", false, 0, 0, p}); }
  { SurfaceParams p; p.noise_f = 0.25; p.noise_t = 0.015; p.seed = 24; e_cases.push_back({"surface_sensor_noise_5x", false, 0, 0, p}); }
  { SurfaceParams p; p.k = 180.0; p.d = 3.0; p.seed = 25; e_cases.push_back({"surface_soft_contact_k180", false, 0, 0, p}); }
  { SurfaceParams p; p.dist_amp = 4.0; p.dist_t0 = 6.0; p.dist_t1 = 8.0; p.seed = 26; e_cases.push_back({"surface_disturbance_4N", false, 0, 0, p}); }
  { SurfaceParams p; p.seed = 27; e_cases.push_back({"peg_pose_uncertainty_2mm", true, 0.002, 0.0, p}); }
  { SurfaceParams p; p.mu = 0.7; p.seed = 28; e_cases.push_back({"peg_high_friction_mu0p7", true, 0.0015, 0.0, p}); }
  // Adaptive contact controller on the same scenarios and seeds as the hybrid baseline above, so
  // each pair is a matched comparison (only the controller differs).
  { SurfaceParams p; p.seed = 21; p.controller = ControllerKind::AdaptiveContact; e_cases.push_back({"surface_nominal_adaptive", false, 0, 0, p}); }
  { SurfaceParams p; p.mu = 0.7; p.seed = 22; p.controller = ControllerKind::AdaptiveContact; e_cases.push_back({"surface_high_friction_mu0p7_adaptive", false, 0, 0, p}); }
  { SurfaceParams p; p.mu = 0.2; p.seed = 23; p.controller = ControllerKind::AdaptiveContact; e_cases.push_back({"surface_low_friction_mu0p2_adaptive", false, 0, 0, p}); }
  { SurfaceParams p; p.noise_f = 0.25; p.noise_t = 0.015; p.seed = 24; p.controller = ControllerKind::AdaptiveContact; e_cases.push_back({"surface_sensor_noise_5x_adaptive", false, 0, 0, p}); }
  { SurfaceParams p; p.k = 180.0; p.d = 3.0; p.seed = 25; p.controller = ControllerKind::AdaptiveContact; e_cases.push_back({"surface_soft_contact_k180_adaptive", false, 0, 0, p}); }
  { SurfaceParams p; p.dist_amp = 4.0; p.dist_t0 = 6.0; p.dist_t1 = 8.0; p.seed = 26; p.controller = ControllerKind::AdaptiveContact; e_cases.push_back({"surface_disturbance_4N_adaptive", false, 0, 0, p}); }
  { SurfaceParams p; p.seed = 27; p.controller = ControllerKind::AdaptiveContact; e_cases.push_back({"peg_pose_uncertainty_2mm_adaptive", true, 0.002, 0.0, p}); }
  { SurfaceParams p; p.mu = 0.7; p.seed = 28; p.controller = ControllerKind::AdaptiveContact; e_cases.push_back({"peg_high_friction_mu0p7_adaptive", true, 0.0015, 0.0, p}); }
  // Fixed-gain low-bandwidth ablation: the same scenarios and seeds again, hybrid controller with
  // wn_lin lowered for this trial only (HybridGains default 45 stays untouched). It separates
  // "lower bandwidth helps" from "the scheduling helps": the adaptive controller's minimum
  // bandwidth is wn_lin_min = 5, so 12 sits inside the range it can schedule to.
  { SurfaceParams p; p.seed = 21; p.hyb_wn_lin = 12.0; e_cases.push_back({"surface_nominal_lowbw", false, 0, 0, p}); }
  { SurfaceParams p; p.mu = 0.7; p.seed = 22; p.hyb_wn_lin = 12.0; e_cases.push_back({"surface_high_friction_mu0p7_lowbw", false, 0, 0, p}); }
  { SurfaceParams p; p.mu = 0.2; p.seed = 23; p.hyb_wn_lin = 12.0; e_cases.push_back({"surface_low_friction_mu0p2_lowbw", false, 0, 0, p}); }
  { SurfaceParams p; p.noise_f = 0.25; p.noise_t = 0.015; p.seed = 24; p.hyb_wn_lin = 12.0; e_cases.push_back({"surface_sensor_noise_5x_lowbw", false, 0, 0, p}); }
  { SurfaceParams p; p.k = 180.0; p.d = 3.0; p.seed = 25; p.hyb_wn_lin = 12.0; e_cases.push_back({"surface_soft_contact_k180_lowbw", false, 0, 0, p}); }
  { SurfaceParams p; p.dist_amp = 4.0; p.dist_t0 = 6.0; p.dist_t1 = 8.0; p.seed = 26; p.hyb_wn_lin = 12.0; e_cases.push_back({"surface_disturbance_4N_lowbw", false, 0, 0, p}); }
  for (size_t i = 0; i < e_cases.size(); ++i) {
    const ECase& c = e_cases[i];
    if (i) j << ",\n";
    if (!c.peg) {
      const SurfaceResult r = runSurfaceTrial(c.p, dir + "/raw_E_" + c.name + ".csv");
      j << "{\"name\":\"" << c.name << "\",\"kind\":\"surface\",\"controller\":\"" << r.controller
        << "\",\"seed\":" << c.p.seed
        // effective linear bandwidth of the trial (the ablation overrides it per trial only)
        << ",\"wn_lin\":" << jnum(c.p.hyb_wn_lin > 0.0 ? c.p.hyb_wn_lin : ControllerParams().hyb.wn_lin)
        << ",\"status\":" << r.status
        // task_completed is the task's own outcome (the task reported success), kept independent of
        // the experiment verdict: a task can complete while the experiment is DEGRADED or the run is
        // non-clean. The verdict is emitted separately and is never derived from this field.
        << ",\"task_completed\":" << ((r.status == 1) ? "true" : "false")
        << ",\"timed_out\":" << (r.timed_out ? "true" : "false")
        << ",\"fault\":\"" << faultNames(r.fault) << "\",\"verdict\":\"" << verdictName(r.verdict)
        << "\",\"verdict_reason\":\"" << jstr(r.verdict_reason)
        << "\",\"failure_cause\":\"" << taskFailureName(r.cause)
        << "\",\"stable_samples\":" << r.stable_n
        << ",\"mean_normal_force_N\":" << jnum(r.mean) << ",\"force_err_rms_N\":" << jnum(r.err_rms)
        << ",\"peak_normal_force_N\":" << jnum(r.peak) << ",\"contact_duty\":" << jnum(r.duty)
        << ",\"settling_s\":" << r.settling
        << ",\"ctrl_us\":{\"mean\":" << jnum(r.ctrl.mean) << ",\"median\":" << jnum(r.ctrl.median)
        << ",\"p95\":" << jnum(r.ctrl.p95) << ",\"max\":" << jnum(r.ctrl.max) << "}"
        << ",\"reason\":\"" << jstr(r.reason)
        << "\",\"integrity\":" << integrityJson(r.integ) << ",\"raw_csv\":\"" << r.raw << "\"}";
      std::cout << "E " << c.name << " verdict=" << verdictName(r.verdict)
                << " mean=" << r.mean << " rms=" << r.err_rms << " peak=" << r.peak
                << " fault=" << faultNames(r.fault) << "\n";
    } else {
      const PegResult r = runPegTrial(c.ox, c.oy, c.p, dir + "/raw_E_" + c.name + ".csv");
      j << "{\"name\":\"" << c.name << "\",\"kind\":\"peg\",\"controller\":\"" << r.controller
        << "\",\"seed\":" << c.p.seed
        << ",\"status\":" << r.status
        // task_completed is the task's own outcome (the task reported success), kept independent of
        // the experiment verdict: a task can complete while the experiment is DEGRADED or the run is
        // non-clean. The verdict is emitted separately and is never derived from this field.
        << ",\"task_completed\":" << ((r.status == 1) ? "true" : "false")
        << ",\"timed_out\":" << (r.timed_out ? "true" : "false")
        << ",\"fault\":\"" << faultNames(r.fault) << "\",\"verdict\":\"" << verdictName(r.verdict)
        << "\",\"verdict_reason\":\"" << jstr(r.verdict_reason)
        << "\",\"failure_cause\":\"" << taskFailureName(r.cause)
        << "\",\"insert_samples\":" << r.insert_samples
        << ",\"insertion_depth_mm\":" << jnum(r.depth_mm) << ",\"peak_normal_force_N\":" << jnum(r.peak_force)
        << ",\"retries\":" << r.retries << ",\"reason\":\"" << jstr(r.reason)
        << "\",\"integrity\":" << integrityJson(r.integ) << ",\"raw_csv\":\"" << r.raw << "\"}";
      std::cout << "E " << c.name << " verdict=" << verdictName(r.verdict)
                << " depth_mm=" << r.depth_mm << " peak=" << r.peak_force
                << " fault=" << faultNames(r.fault) << "\n";
    }
  }
  j << "\n],\n";

  // Multi-seed matched comparison on the EVALUATION seeds (the tuning seeds 21-24 are not reused
  // here). Each scenario is run on every evaluation seed with the hybrid baseline, the fixed-gain
  // low-bandwidth ablation and the adaptive controller, with identical scenario parameters within a
  // seed; only the controller (and, for the ablation, the per-trial bandwidth override) differs.
  // Raw telemetry is not written for these runs (a per-trial CSV through a discarded /dev/null
  // writer), to keep the output directory small; every metric is in this JSON. Per-scenario
  // aggregates are emitted next to the per-run rows, and a scenario keeps its DEGRADED/FAIL verdict
  // in the aggregate when any run has one: negative results are never averaged away.
  {
    const uint64_t eval_seeds[4] = {25, 26, 27, 28};
    struct MSBase { std::string name; SurfaceParams p; };  // p.seed is filled per seed
    std::vector<MSBase> scenarios;
    { SurfaceParams p; scenarios.push_back({"surface_nominal", p}); }
    { SurfaceParams p; p.mu = 0.7; scenarios.push_back({"surface_high_friction_mu0p7", p}); }
    { SurfaceParams p; p.mu = 0.2; scenarios.push_back({"surface_low_friction_mu0p2", p}); }
    { SurfaceParams p; p.noise_f = 0.25; p.noise_t = 0.015; scenarios.push_back({"surface_sensor_noise_5x", p}); }
    { SurfaceParams p; p.k = 180.0; p.d = 3.0; scenarios.push_back({"surface_soft_contact_k180", p}); }
    { SurfaceParams p; p.dist_amp = 4.0; p.dist_t0 = 6.0; p.dist_t1 = 8.0; scenarios.push_back({"surface_disturbance_4N", p}); }
    struct Variant { std::string name; ControllerKind ctrl; double wn_lin; };
    const Variant variants[3] = {{"hybrid", ControllerKind::HybridForcePosition, 0.0},
                                 {"lowbw", ControllerKind::HybridForcePosition, 12.0},
                                 {"adaptive", ControllerKind::AdaptiveContact, 0.0}};
    j << "\"E_multiseed\":{\"evaluation_seeds\":[25,26,27,28],\"variants\":[\"hybrid\",\"lowbw\",\"adaptive\"],"
         "\"lowbw_wn_lin\":12,\"scenarios\":[";
    bool first_sc = true;
    for (const MSBase& sb : scenarios) {
      if (!first_sc) j << ",";
      first_sc = false;
      j << "{\"name\":\"" << sb.name << "\",\"runs\":[";
      // Aggregates per variant over all evaluation seeds.
      std::vector<int> pass(3, 0), degraded(3, 0), fail(3, 0);
      std::vector<double> rms_sum(3, 0.0), peak_max(3, 0.0), ctrl_sum(3, 0.0), duty_sum(3, 0.0);
      std::vector<int> measured(3, 0);
      bool first_run = true;
      for (uint64_t seed : eval_seeds) {
        for (int v = 0; v < 3; ++v) {
          SurfaceParams p = sb.p;
          p.seed = seed;
          p.controller = variants[v].ctrl;
          p.hyb_wn_lin = variants[v].wn_lin;
          const SurfaceResult r = runSurfaceTrial(p, "/dev/null");
          if (!first_run) j << ",";
          first_run = false;
          j << "{\"variant\":\"" << variants[v].name << "\",\"seed\":" << seed
            << ",\"controller\":\"" << r.controller << "\",\"wn_lin\":"
            << jnum(variants[v].wn_lin > 0.0 ? variants[v].wn_lin : ControllerParams().hyb.wn_lin)
            << ",\"verdict\":\"" << verdictName(r.verdict) << "\",\"fault\":\"" << faultNames(r.fault)
            << "\",\"force_err_rms_N\":" << jnum(r.err_rms) << ",\"mean_normal_force_N\":" << jnum(r.mean)
            << ",\"peak_normal_force_N\":" << jnum(r.peak) << ",\"contact_duty\":" << jnum(r.duty)
            << ",\"ctrl_us\":{\"mean\":" << jnum(r.ctrl.mean) << ",\"median\":" << jnum(r.ctrl.median)
            << ",\"p95\":" << jnum(r.ctrl.p95) << ",\"max\":" << jnum(r.ctrl.max) << "}}";
          if (r.verdict == Verdict::Pass) ++pass[v];
          else if (r.verdict == Verdict::Degraded) ++degraded[v];
          else ++fail[v];
          if (std::isfinite(r.err_rms)) { rms_sum[v] += r.err_rms; ++measured[v]; }
          if (std::isfinite(r.peak)) peak_max[v] = std::max(peak_max[v], r.peak);
          if (std::isfinite(r.ctrl.mean)) ctrl_sum[v] += r.ctrl.mean;
          if (std::isfinite(r.duty)) duty_sum[v] += r.duty;
        }
      }
      j << "],\"aggregate\":[";
      for (int v = 0; v < 3; ++v) {
        if (v) j << ",";
        const int m = measured[v];
        j << "{\"variant\":\"" << variants[v].name << "\",\"n\":" << (pass[v] + degraded[v] + fail[v])
          << ",\"pass\":" << pass[v] << ",\"degraded\":" << degraded[v] << ",\"fail\":" << fail[v]
          << ",\"force_err_rms_mean_N\":" << jnum(m ? rms_sum[v] / m : NAN)
          << ",\"peak_normal_force_max_N\":" << jnum(peak_max[v] > 0 ? peak_max[v] : NAN)
          << ",\"contact_duty_mean\":" << jnum(m ? duty_sum[v] / m : NAN)
          << ",\"ctrl_us_mean\":" << jnum(m ? ctrl_sum[v] / m : NAN) << "}";
      }
      j << "]}";
      std::cout << "MS " << sb.name << ": ";
      for (int v = 0; v < 3; ++v) {
        std::cout << variants[v].name << " pass=" << pass[v] << " deg=" << degraded[v] << " fail=" << fail[v]
                  << " rms=" << (measured[v] ? rms_sum[v] / measured[v] : NAN) << " ctrl_us="
                  << (measured[v] ? ctrl_sum[v] / measured[v] : NAN) << (v < 2 ? " | " : "");
      }
      std::cout << "\n";
    }
    j << "]}";
  }
  j << "}\n";
  std::cout << "wrote " << dir << "/experiment_summary.json\n";
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  const std::string dir = argc > 1 ? argv[1] : "results";
  try {
    return runMain(dir);
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}
