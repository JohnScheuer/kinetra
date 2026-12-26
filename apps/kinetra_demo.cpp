// KINETRA demonstration / telemetry exporter.
// Runs the surface-force, peg-in-hole or free-space tracking experiment and writes a JSON
// frame stream consumed by the interactive 3D dashboard in web/.
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include "kinetra/planner.hpp"
#include "kinetra/tasks.hpp"

using namespace kinetra;

namespace {
struct Recorded {
  TelemetryFrame f;
  std::array<Vec3, kDof> link;
  Mat3 R;
};

void writeVec(std::ostream& o, const Vec3& v) {
  o << "[" << v.x() << "," << v.y() << "," << v.z() << "]";
}
void writeMat(std::ostream& o, const Mat3& R) {
  o << "[";
  for (int c = 0; c < 3; ++c)
    for (int r = 0; r < 3; ++r) { if (c || r) o << ","; o << R(r, c); }
  o << "]";
}
void writeBox(std::ostream& o, const std::string& name, const Pose& p, const Vec3& half, bool surface) {
  o << "{\"name\":\"" << name << "\",\"pos\":";
  writeVec(o, p.p);
  o << ",\"R\":";
  writeMat(o, p.R);
  o << ",\"half\":";
  writeVec(o, half);
  o << ",\"surface\":" << (surface ? "true" : "false") << "}";
}

template <class TaskT>
void exportJson(const std::string& path, const std::string& experiment, const EpisodeConfig& cfg,
                const SceneSpec& scene, double downsample, const std::vector<Recorded>& recs,
                const std::string& summary, const std::string& extra_fields = "") {
  std::ofstream o(path);
  o << std::setprecision(7);
  o << "{\"experiment\":\"" << experiment << "\",\"summary\":\"" << summary << "\",";
  o << "\"config\":{\"controller\":\"" << controllerKindName(cfg.controller)
    << "\",\"control_dt\":" << cfg.control_dt << ",\"seed\":" << cfg.seed
    << ",\"contact_k\":" << cfg.phys.contact_stiffness << ",\"contact_d\":" << cfg.phys.contact_damping
    << ",\"contact_mu\":" << cfg.phys.contact_mu << "},\"robot\":{\"joints\":[";
  for (int i = 0; i < kDof; ++i) {
    const JointSpec& j = cfg.nominal.joints[i];
    if (i) o << ",";
    o << "{\"name\":\"" << j.name << "\",\"q_min\":" << j.q_min << ",\"q_max\":" << j.q_max
      << ",\"tau_max\":" << j.tau_max << ",\"qd_max\":" << j.qd_max << "}";
  }
  o << "]},\"scene\":{\"boxes\":[";
  bool first = true;
  for (const auto& b : scene.boxes) {
    if (!first) o << ",";
    first = false;
    writeBox(o, b.name, b.pose, b.half, b.contact_surface);
  }
  o << "],\"fixture\":";
  if (scene.fixture.enabled) {
    o << "{\"enabled\":true,\"pos\":";
    writeVec(o, scene.fixture.pose.p);
    o << ",\"R\":";
    writeMat(o, scene.fixture.pose.R);
    o << ",\"hole_side\":" << scene.fixture.hole_side << ",\"depth\":" << scene.fixture.depth
      << ",\"wall\":" << scene.fixture.wall << "}";
  } else {
    o << "{\"enabled\":false}";
  }
  o << ",\"spheres\":[";
  for (size_t i = 0; i < scene.spheres.size(); ++i) {
    const auto& sp = scene.spheres[i];
    if (i) o << ",";
    o << "{\"name\":\"" << sp.name << "\",\"center\":";
    writeVec(o, sp.center);
    o << ",\"radius\":" << sp.radius << "}";
  }
  o << "]}";
  if (!extra_fields.empty()) o << "," << extra_fields;
  o << ",\"frames\":[";
  const double step = std::max(1.0, downsample / cfg.control_dt);
  double next_t = -1e9;
  bool firstFrame = true;
  for (size_t record_index = 0; record_index < recs.size(); ++record_index) {
    const auto& r = recs[record_index];
    // The terminal frame must survive downsampling.
    const bool is_terminal = record_index + 1 == recs.size();
    if (!is_terminal && r.f.t < next_t) continue;
    next_t = r.f.t + step * cfg.control_dt;
    if (!firstFrame) o << ",";
    firstFrame = false;
    const TelemetryFrame& f = r.f;
    o << "{\"t\":" << f.t << ",\"q\":[";
    for (int i = 0; i < kDof; ++i) { if (i) o << ","; o << f.q[i]; }
    o << "],\"qd\":[";
    for (int i = 0; i < kDof; ++i) { if (i) o << ","; o << f.qd[i]; }
    o << "],\"tau\":[";
    for (int i = 0; i < kDof; ++i) { if (i) o << ","; o << f.tau_cmd[i]; }
    o << "],\"tcp\":";
    writeVec(o, Vec3(f.tcp[0], f.tcp[1], f.tcp[2]));
    o << ",\"ref\":";
    writeVec(o, Vec3(f.ref[0], f.ref[1], f.ref[2]));
    o << ",\"tcp_true\":";
    writeVec(o, Vec3(f.tcp_true[0], f.tcp_true[1], f.tcp_true[2]));
    o << ",\"R\":";
    writeMat(o, r.R);
    o << ",\"links\":[";
    for (int i = 0; i < kDof; ++i) { if (i) o << ","; writeVec(o, r.link[i]); }
    o << "],\"fe\":";
    writeVec(o, Vec3(f.f_est[0], f.f_est[1], f.f_est[2]));
    o << ",\"ft\":";
    writeVec(o, Vec3(f.f_true[0], f.f_true[1], f.f_true[2]));
    o << ",\"ne\":";
    writeVec(o, Vec3(f.n_est[0], f.n_est[1], f.n_est[2]));
    o << ",\"nt\":";
    writeVec(o, Vec3(f.n_true[0], f.n_true[1], f.n_true[2]));
    o << ",\"refR\":[";
    for (int k = 0; k < 9; ++k) { if (k) o << ","; o << f.ref_R[k]; }
    o << "],\"fen\":" << f.f_est_n << ",\"ftn\":" << f.f_true_n << ",\"fdes\":" << f.f_des_n
      << ",\"cs\":" << f.contact_state << ",\"ph\":" << f.phase << ",\"sat\":" << f.saturated
      << ",\"fault\":" << f.fault_bits << ",\"safety\":" << f.safety_state
      << ",\"safety_valid\":" << f.safety_valid << ",\"fault_valid\":" << f.fault_valid
      << ",\"contacts\":" << f.tool_contacts << ",\"link_col\":" << f.link_collision
      << ",\"ctrl_us\":" << f.ctrl_us << ",\"tick_us\":" << f.tick_us
      << ",\"pos_err\":" << f.pos_err << ",\"rot_err\":" << f.rot_err << "}";
  }
  o << "]}\n";
}

int controlKind(int idx) {
  switch (idx) {
    case 0: return (int)ControllerKind::PdGravity;
    case 1: return (int)ControllerKind::ComputedTorque;
    case 2: return (int)ControllerKind::CartesianImpedance;
    default: return (int)ControllerKind::HybridForcePosition;
  }
}

void runSurface(double tilt, const std::string& out) {
  RobotSpec r = makeKr7();
  SurfaceTaskConfig sc;
  sc.tilt_deg = tilt;
  SceneSpec scene = sceneSurface(tilt);
  EpisodeConfig cfg = makeEpisodeConfig(r, scene);
  cfg.max_time = 30.0;
  Episode ep(cfg, std::make_unique<SurfaceTask>(sc));
  std::vector<Recorded> recs;
  double sum = 0, sum2 = 0, err2 = 0, peak = 0, duty = 0, posmax = 0;
  int n = 0, contact = 0;
  double t_stable = -1, t_settle = -1, in_band_since = -1;
  for (;;) {  // the terminal frame is recorded too (see experiments runner)
    const bool alive = ep.tick();
    const TelemetryFrame& f = ep.frame();
    Recorded rec;
    rec.f = f;
    FkResult fk = ep.kin().forward(Eigen::Map<const VecN>(f.q));
    for (int i = 0; i < kDof; ++i) rec.link[i] = fk.link[i].p;
    rec.R = fk.tcp.R;
    recs.push_back(rec);
    if (f.contact_state == (int)ContactState::StableContact) {
      if (t_stable < 0) t_stable = f.t;
      if (t_settle < 0) {
        if (std::abs(f.f_true_n - sc.f_des) <= 0.5) {
          if (in_band_since < 0) in_band_since = f.t;
          if (f.t - in_band_since >= 0.2) t_settle = f.t - t_stable;
        } else in_band_since = -1;
      }
      if (f.t > t_stable + 0.5) {
        sum += f.f_true_n;
        sum2 += f.f_true_n * f.f_true_n;
        err2 += (f.f_true_n - sc.f_des) * (f.f_true_n - sc.f_des);
        peak = std::max(peak, f.f_true_n);
        contact += f.tool_contacts > 0 ? 1 : 0;
        posmax = std::max(posmax, f.pos_err);
        ++n;
      }
    }
    if (!alive) break;
  }
  double mean = n ? sum / n : 0;
  double stddev = n ? std::sqrt(std::max(0.0, sum2 / n - mean * mean)) : 0;
  double err_rms = n ? std::sqrt(err2 / n) : 0;
  duty = n ? double(contact) / n : 0;
  std::ostringstream s;
  s << "status=" << (int)ep.taskStatus() << " fault=" << faultNames(ep.fault()) << " t=" << ep.time()
    << " mean_true_force=" << mean << "N force_err_rms=" << err_rms << "N force_std=" << stddev
    << "N peak_force=" << peak << "N contact_duty=" << duty << " settling_s=" << t_settle
    << " max_pos_err=" << posmax << "m";
  std::cout << s.str() << "\n";
  exportJson<Task>(out, "surface", cfg, scene, 0.01, recs, s.str());
}

void runPeg(double offx, double offy, const std::string& out) {
  RobotSpec r = makeKr7(ToolSpec{ToolType::Peg});
  HoleFixture hf;
  hf.enabled = true;
  hf.pose = Pose(Mat3::Identity(), Vec3(0.60, 0.0, 0.12));
  SceneSpec scene = scenePegInHole(hf);
  EpisodeConfig cfg = makeEpisodeConfig(r, scene);
  cfg.max_time = 35.0;
  PegTaskConfig pc;
  pc.nominal_hole = Pose(hf.pose.R, hf.pose.p + Vec3(offx, offy, 0.0));
  Episode ep(cfg, std::make_unique<PegTask>(pc));
  std::vector<Recorded> recs;
  double peak_force = 0.0, insert_fsum = 0.0;
  int insert_n = 0;
  for (;;) {
    const bool alive = ep.tick();
    const TelemetryFrame& f = ep.frame();
    Recorded rec;
    rec.f = f;
    FkResult fk = ep.kin().forward(Eigen::Map<const VecN>(f.q));
    for (int i = 0; i < kDof; ++i) rec.link[i] = fk.link[i].p;
    rec.R = fk.tcp.R;
    recs.push_back(rec);
    peak_force = std::max(peak_force, f.f_true_n);
    if (f.phase == static_cast<int>(Phase::Insert) || f.phase == static_cast<int>(Phase::Hold)) {
      insert_fsum += f.f_true_n;
      ++insert_n;
    }
    if (!alive) break;
  }
  const GroundTruth gt = ep.sim().groundTruth();
  const double depth = (gt.tcp.p - hf.pose.p).dot(hf.pose.R.col(2));
  std::ostringstream s;
  s << "status=" << (int)ep.taskStatus() << " fault=" << faultNames(ep.fault()) << " t=" << ep.time()
    << " insertion_depth=" << (-depth * 1000.0) << "mm (hole " << hf.depth * 1000.0
    << "mm) nominal_offset=" << std::sqrt(offx * offx + offy * offy) * 1000.0
    << "mm peak_force=" << peak_force << "N insert_force_mean=" << (insert_n ? insert_fsum / insert_n : 0.0)
    << "N reason=" << ep.task().failureReason();
  std::cout << s.str() << "\n";
  exportJson<Task>(out, "peg_in_hole", cfg, scene, 0.01, recs, s.str());
}

void runTrack(int ctrl_idx, const std::string& out) {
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
  SceneSpec scene = sceneEmpty();
  EpisodeConfig cfg = makeEpisodeConfig(r, scene);
  cfg.controller = static_cast<ControllerKind>(controlKind(ctrl_idx));
  Episode ep(cfg, std::make_unique<TrackingTask>(tab, r.q_home));
  std::vector<Recorded> recs;
  double se = 0, re = 0, mx = 0, ctrl_sum = 0, tick_sum = 0;
  int n = 0;
  for (;;) {
    const bool alive = ep.tick();
    const TelemetryFrame& f = ep.frame();
    Recorded rec;
    rec.f = f;
    FkResult fk = ep.kin().forward(Eigen::Map<const VecN>(f.q));
    for (int i = 0; i < kDof; ++i) rec.link[i] = fk.link[i].p;
    rec.R = fk.tcp.R;
    recs.push_back(rec);
    if (f.t > 0.3) {
      se += f.pos_err * f.pos_err; re += f.rot_err * f.rot_err;
      mx = std::max(mx, f.pos_err); ctrl_sum += f.ctrl_us; tick_sum += f.tick_us; ++n;
    }
    if (!alive) break;
  }
  std::ostringstream s;
  s << "controller=" << ep.controller().name() << " status=" << (int)ep.taskStatus()
    << " rms_pos_err=" << (n ? std::sqrt(se / n) : 0) << "m max_pos_err=" << mx
    << "m rms_rot_err=" << (n ? std::sqrt(re / n) : 0) << "rad mean_ctrl_us="
    << (n ? ctrl_sum / n : 0) << " mean_tick_us=" << (n ? tick_sum / n : 0)
    << " fault=" << faultNames(ep.fault()) << " t=" << ep.time();
  std::cout << s.str() << "\n";
  exportJson<Task>(out, "free_tracking", cfg, scene, 0.01, recs, s.str());
}

void runObstacles(const std::string& out) {
  RobotSpec r = makeKr7();
  SceneSpec scene = sceneAvoidance();
  Kinematics kin(r);
  InverseKinematics ik(kin);
  CollisionChecker cc(r, scene);
  const Mat3 R0 = kin.tcpPose(r.q_home).R;
  auto solveClear = [&](const Vec3& p) -> VecN {
    auto sols = ik.solveMany(Pose(R0, p), r.q_home, 20, 11);
    for (const auto& s : sols) if (cc.clearance(s.q) > 0.02) return s.q;
    throw std::runtime_error("no collision-free IK solution for obstacle task target");
  };
  const VecN q_start = solveClear(Vec3(0.52, -0.20, 0.38));
  const VecN q_goal = solveClear(Vec3(0.52, 0.20, 0.38));
  JointLimits lim = JointLimits::fromSpec(r, 0.5, 3.0);
  PlannerConfig pc;
  pc.seed = 7; pc.max_iterations = 4000; pc.safety_margin = 0.008;
  Planner planner(r, scene, pc);
  const PlanResult pr = planner.plan(q_start, q_goal, lim);
  if (!pr.success) throw std::runtime_error("planning failed: " + pr.reason);
  JointTrajectory jt = JointTrajectory::fromPath(pr.path, lim, 1.05);
  EpisodeConfig cfg = makeEpisodeConfig(r, scene);
  cfg.max_time = jt.duration() + 3.0;
  cfg.q0 = q_start;
  Episode ep(cfg, std::make_unique<JointTrajectoryTask>(jt));
  std::vector<Recorded> recs;
  double min_clr = 1e9, min_man = 1e9, min_margin = 1e9, path_len = 0.0, mx_pos = 0.0;
  Vec3 prev_p;
  bool first = true;
  int link_contacts = 0;
  for (;;) {
    const bool alive = ep.tick();
    const TelemetryFrame& f = ep.frame();
    Recorded rec;
    rec.f = f;
    FkResult fk = ep.kin().forward(Eigen::Map<const VecN>(f.q));
    for (int i = 0; i < kDof; ++i) rec.link[i] = fk.link[i].p;
    rec.R = fk.tcp.R;
    recs.push_back(rec);
    const Vec3 p(f.tcp_true[0], f.tcp_true[1], f.tcp_true[2]);
    if (!first && f.t > 0.3) path_len += (p - prev_p).norm();
    prev_p = p; first = false;
    if (f.t > 0.3) {
      min_clr = std::min(min_clr, cc.clearance(Eigen::Map<const VecN>(f.q)));
      min_man = std::min(min_man, kin.manipulability(Eigen::Map<const VecN>(f.q)));
      double margin = 1e9;
      for (int i = 0; i < kDof; ++i) margin = std::min(margin, std::min(f.q[i] - r.joints[i].q_min, r.joints[i].q_max - f.q[i]));
      min_margin = std::min(min_margin, margin);
      mx_pos = std::max(mx_pos, f.pos_err);
      link_contacts += f.link_collision;
    }
    if (!alive) break;
  }
  std::ostringstream extra;
  extra << std::setprecision(7) << "\"planner\":{\"success\":" << (pr.success ? "true" : "false")
        << ",\"iterations\":" << pr.iterations << ",\"nodes\":" << pr.nodes
        << ",\"planning_ms\":" << pr.planning_ms << ",\"waypoints\":" << pr.path.size()
        << ",\"planned_min_clearance\":" << pr.metrics.min_clearance
        << ",\"planned_tcp_length\":" << pr.metrics.tcp_path_length
        << ",\"planned_duration\":" << pr.metrics.duration
        << ",\"rms_accel\":" << pr.metrics.smoothness_rms_accel
        << ",\"start\":"; writeVec(extra, kin.tcpPose(q_start).p);
  extra << ",\"goal\":"; writeVec(extra, kin.tcpPose(q_goal).p);
  extra << "}";
  std::ostringstream s;
  s << "status=" << (int)ep.taskStatus() << " fault=" << faultNames(ep.fault())
    << " t=" << ep.time() << " plan_success=" << pr.success << " plan_ms=" << pr.planning_ms
    << " nodes=" << pr.nodes << " min_clearance=" << min_clr << "m planned_clearance="
    << pr.metrics.min_clearance << "m tcp_length=" << path_len << "m max_pos_err=" << mx_pos
    << "m min_joint_margin=" << min_margin << " min_manipulability=" << min_man
    << " link_collisions=" << link_contacts;
  std::cout << s.str() << "\n";
  exportJson<Task>(out, "obstacle_avoidance", cfg, scene, 0.01, recs, s.str(), extra.str());
}

void runAll(const std::string& dir) {
  runTrack(0, dir + "/track_pd.json");
  runTrack(1, dir + "/track_ct.json");
  runTrack(2, dir + "/track_imp.json");
  runTrack(3, dir + "/track.json");
  runSurface(0.0, dir + "/surface.json");
  runSurface(20.0, dir + "/surface_20.json");
  runPeg(0.0, 0.0, dir + "/peg_0.json");
  runPeg(0.0015, 0.0, dir + "/peg.json");
  runObstacles(dir + "/obstacles.json");
}
}  // namespace

int main(int argc, char** argv) {
  const std::string mode = argc > 1 ? argv[1] : "surface";
  try {
    if (mode == "surface") {
      const double tilt = argc > 2 ? std::atof(argv[2]) : 0.0;
      const std::string out = argc > 3 ? argv[3] : "results/surface.json";
      runSurface(tilt, out);
    } else if (mode == "peg") {
      const double ox = argc > 2 ? std::atof(argv[2]) : 0.0015;
      const double oy = argc > 3 ? std::atof(argv[3]) : 0.0;
      const std::string out = argc > 4 ? argv[4] : "results/peg.json";
      runPeg(ox, oy, out);
    } else if (mode == "track") {
      const int ck = argc > 2 ? std::atoi(argv[2]) : 3;
      const std::string out = argc > 3 ? argv[3] : "results/track.json";
      runTrack(ck, out);
    } else if (mode == "obstacles") {
      const std::string out = argc > 2 ? argv[2] : "results/obstacles.json";
      runObstacles(out);
    } else if (mode == "all") {
      const std::string dir = argc > 2 ? argv[2] : "results";
      runAll(dir);
    } else {
      std::cerr << "usage: kinetra_demo [surface [tilt_deg] [out.json] | peg [offx offy] [out.json] | "
                   "track [controller_index] [out.json] | obstacles [out.json] | all [dir]]\n";
      return 2;
    }
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
