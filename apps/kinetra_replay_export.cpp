// KINETRA replay exporter.
// Reconstructs dashboard replay recordings (the JSON frame format written by kinetra_demo) from
// recorded telemetry CSVs (as written by kinetra_experiments), for the E robustness scenarios that
// previously had no replay recording (the adaptive-contact runs in particular).
//
// This never re-runs the controllers and never invents samples: every exported frame is a recorded
// CSV row. Only two things are recomputed because they are not stored in the CSV:
//   - link positions and TCP orientation, by forward kinematics from the recorded joint positions
//     with the same validated Kinematics model the demo uses;
//   - the scene geometry, which is deterministic from the scenario definition.
// The encoder-based TCP in the CSV is checked against the recomputed FK TCP for every frame.
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include "kinetra/controllers.hpp"
#include "kinetra/kinematics.hpp"
#include "kinetra/robot_model.hpp"
#include "kinetra/scene.hpp"
#include "kinetra/tasks.hpp"
#include "kinetra/telemetry.hpp"

using namespace kinetra;

namespace {

// Trial parameters, mirroring the E cases in apps/kinetra_experiments.cpp (same seeds, same
// scenario parameters). Only used to rebuild the scene, the robot tool and the config metadata;
// the frames themselves come from the CSV.
struct SurfaceParams {
  double tilt = 0.0;
  double mu = 0.4, k = 300.0, d = 5.0;
  double noise_f = 0.05, noise_t = 0.003;
  uint64_t seed = 1;
  ControllerKind controller = ControllerKind::HybridForcePosition;
  double hyb_wn_lin = 0.0;
  double dist_amp = 0.0, dist_t0 = 0.0, dist_t1 = 0.0;
};

struct EScenario {
  std::string name;
  bool peg = false;
  double ox = 0.0, oy = 0.0;
  SurfaceParams p;
};

std::vector<EScenario> eScenarios() {
  std::vector<EScenario> v;
  { SurfaceParams p; p.seed = 21; v.push_back({"surface_nominal", false, 0, 0, p}); }
  { SurfaceParams p; p.mu = 0.7; p.seed = 22; v.push_back({"surface_high_friction_mu0p7", false, 0, 0, p}); }
  { SurfaceParams p; p.mu = 0.2; p.seed = 23; v.push_back({"surface_low_friction_mu0p2", false, 0, 0, p}); }
  { SurfaceParams p; p.noise_f = 0.25; p.noise_t = 0.015; p.seed = 24; v.push_back({"surface_sensor_noise_5x", false, 0, 0, p}); }
  { SurfaceParams p; p.k = 180.0; p.d = 3.0; p.seed = 25; v.push_back({"surface_soft_contact_k180", false, 0, 0, p}); }
  { SurfaceParams p; p.dist_amp = 4.0; p.dist_t0 = 6.0; p.dist_t1 = 8.0; p.seed = 26; v.push_back({"surface_disturbance_4N", false, 0, 0, p}); }
  { SurfaceParams p; p.seed = 27; v.push_back({"peg_pose_uncertainty_2mm", true, 0.002, 0.0, p}); }
  { SurfaceParams p; p.mu = 0.7; p.seed = 28; v.push_back({"peg_high_friction_mu0p7", true, 0.0015, 0.0, p}); }
  { SurfaceParams p; p.seed = 21; p.controller = ControllerKind::AdaptiveContact; v.push_back({"surface_nominal_adaptive", false, 0, 0, p}); }
  { SurfaceParams p; p.mu = 0.7; p.seed = 22; p.controller = ControllerKind::AdaptiveContact; v.push_back({"surface_high_friction_mu0p7_adaptive", false, 0, 0, p}); }
  { SurfaceParams p; p.mu = 0.2; p.seed = 23; p.controller = ControllerKind::AdaptiveContact; v.push_back({"surface_low_friction_mu0p2_adaptive", false, 0, 0, p}); }
  { SurfaceParams p; p.noise_f = 0.25; p.noise_t = 0.015; p.seed = 24; p.controller = ControllerKind::AdaptiveContact; v.push_back({"surface_sensor_noise_5x_adaptive", false, 0, 0, p}); }
  { SurfaceParams p; p.k = 180.0; p.d = 3.0; p.seed = 25; p.controller = ControllerKind::AdaptiveContact; v.push_back({"surface_soft_contact_k180_adaptive", false, 0, 0, p}); }
  { SurfaceParams p; p.dist_amp = 4.0; p.dist_t0 = 6.0; p.dist_t1 = 8.0; p.seed = 26; p.controller = ControllerKind::AdaptiveContact; v.push_back({"surface_disturbance_4N_adaptive", false, 0, 0, p}); }
  { SurfaceParams p; p.seed = 27; p.controller = ControllerKind::AdaptiveContact; v.push_back({"peg_pose_uncertainty_2mm_adaptive", true, 0.002, 0.0, p}); }
  { SurfaceParams p; p.mu = 0.7; p.seed = 28; p.controller = ControllerKind::AdaptiveContact; v.push_back({"peg_high_friction_mu0p7_adaptive", true, 0.0015, 0.0, p}); }
  { SurfaceParams p; p.seed = 21; p.hyb_wn_lin = 12.0; v.push_back({"surface_nominal_lowbw", false, 0, 0, p}); }
  { SurfaceParams p; p.mu = 0.7; p.seed = 22; p.hyb_wn_lin = 12.0; v.push_back({"surface_high_friction_mu0p7_lowbw", false, 0, 0, p}); }
  { SurfaceParams p; p.mu = 0.2; p.seed = 23; p.hyb_wn_lin = 12.0; v.push_back({"surface_low_friction_mu0p2_lowbw", false, 0, 0, p}); }
  { SurfaceParams p; p.noise_f = 0.25; p.noise_t = 0.015; p.seed = 24; p.hyb_wn_lin = 12.0; v.push_back({"surface_sensor_noise_5x_lowbw", false, 0, 0, p}); }
  { SurfaceParams p; p.k = 180.0; p.d = 3.0; p.seed = 25; p.hyb_wn_lin = 12.0; v.push_back({"surface_soft_contact_k180_lowbw", false, 0, 0, p}); }
  { SurfaceParams p; p.dist_amp = 4.0; p.dist_t0 = 6.0; p.dist_t1 = 8.0; p.seed = 26; p.hyb_wn_lin = 12.0; v.push_back({"surface_disturbance_4N_lowbw", false, 0, 0, p}); }
  return v;
}

struct Recorded {
  TelemetryFrame f;
  std::array<Vec3, kDof> link;
  Mat3 R;
};

// JSON helpers. Non-finite values are written as null (never as a made-up number), matching the
// experiments runner's convention.
void writeNum(std::ostream& o, double v) {
  if (std::isfinite(v)) o << v;
  else o << "null";
}
void writeVec(std::ostream& o, const Vec3& v) {
  o << "[";
  for (int i = 0; i < 3; ++i) { if (i) o << ","; writeNum(o, v[i]); }
  o << "]";
}
void writeMat(std::ostream& o, const Mat3& R) {
  o << "[";
  for (int c = 0; c < 3; ++c)
    for (int r = 0; r < 3; ++r) { if (c || r) o << ","; writeNum(o, R(r, c)); }
  o << "]";
}
void writeBox(std::ostream& o, const BoxObstacle& b) {
  o << "{\"name\":\"" << b.name << "\",\"pos\":";
  writeVec(o, b.pose.p);
  o << ",\"R\":";
  writeMat(o, b.pose.R);
  o << ",\"half\":";
  writeVec(o, b.half);
  o << ",\"surface\":" << (b.contact_surface ? "true" : "false") << "}";
}
std::string jsonEscape(const std::string& s) {
  std::string r;
  for (char c : s) {
    if (c == '"' || c == '\\') { r += '\\'; r += c; }
    else if (c == '\n') r += "\\n";
    else r += c;
  }
  return r;
}

std::vector<std::string> splitCsv(const std::string& line) {
  std::vector<std::string> out;
  std::string cur;
  for (char c : line) {
    if (c == ',') { out.push_back(cur); cur.clear(); }
    else cur += c;
  }
  out.push_back(cur);
  return out;
}

constexpr size_t kCsvColumns = 76;

bool parseFrame(const std::vector<std::string>& c, TelemetryFrame& f) {
  if (c.size() != kCsvColumns) return false;
  auto d = [&](size_t i) { return std::stod(c[i]); };
  auto iv = [&](size_t i) { return static_cast<int32_t>(std::lround(std::stod(c[i]))); };
  size_t i = 0;
  f.t = d(i++);
  for (int k = 0; k < kDof; ++k) f.q[k] = d(i++);
  for (int k = 0; k < kDof; ++k) f.qd[k] = d(i++);
  for (int k = 0; k < kDof; ++k) f.tau_req[k] = d(i++);
  for (int k = 0; k < kDof; ++k) f.tau_cmd[k] = d(i++);
  for (int k = 0; k < 3; ++k) f.tcp[k] = d(i++);
  for (int k = 0; k < 3; ++k) f.ref[k] = d(i++);
  for (int k = 0; k < 3; ++k) f.tcp_true[k] = d(i++);
  f.pos_err = d(i++);
  f.rot_err = d(i++);
  for (int k = 0; k < 3; ++k) f.f_est[k] = d(i++);
  for (int k = 0; k < 3; ++k) f.f_true[k] = d(i++);
  for (int k = 0; k < 3; ++k) f.n_est[k] = d(i++);
  for (int k = 0; k < 3; ++k) f.n_true[k] = d(i++);
  f.f_est_n = d(i++);
  f.f_true_n = d(i++);
  f.f_des_n = d(i++);
  f.ctrl_us = d(i++);
  f.tick_us = d(i++);
  f.contact_state = iv(i++);
  f.safety_state = iv(i++);
  f.fault_bits = iv(i++);
  f.phase = iv(i++);
  f.in_contact_est = iv(i++);
  f.saturated = iv(i++);
  f.link_collision = iv(i++);
  f.tool_contacts = iv(i++);
  f.safety_valid = iv(i++);
  f.fault_valid = iv(i++);
  for (int k = 0; k < 9; ++k) f.ref_R[k] = d(i++);
  return i == kCsvColumns;
}

// Recomputes the same measurement-window metrics the experiments runner reports, from the CSV
// alone (StableContact frames after a 0.5 s exclusion from the first stable frame).
struct SurfaceCsvMetrics {
  double mean = NAN, err_rms = NAN, peak = NAN, duty = NAN;
  int stable_n = 0;
  double t_stable = -1;
};

SurfaceCsvMetrics surfaceMetrics(const std::vector<Recorded>& recs, double f_des) {
  SurfaceCsvMetrics m;
  double sum = 0, err2 = 0, peak = 0;
  int n = 0, contact = 0;
  for (const auto& r : recs) {
    const TelemetryFrame& f = r.f;
    if (f.contact_state != static_cast<int>(ContactState::StableContact)) continue;
    if (m.t_stable < 0) m.t_stable = f.t;
    if (f.t > m.t_stable + 0.5) {
      sum += f.f_true_n;
      err2 += (f.f_true_n - f_des) * (f.f_true_n - f_des);
      peak = std::max(peak, f.f_true_n);
      contact += f.tool_contacts > 0 ? 1 : 0;
      ++n;
    }
  }
  m.stable_n = n;
  m.mean = n ? sum / n : NAN;
  m.err_rms = n ? std::sqrt(err2 / n) : NAN;
  m.peak = n ? peak : NAN;
  m.duty = n ? double(contact) / n : NAN;
  return m;
}

template <class RobotT>
void exportReplay(const std::string& out_path, const std::string& experiment, const EpisodeConfig& cfg,
                  const SceneSpec& scene, const std::vector<Recorded>& recs, const std::string& summary,
                  const std::string& provenance) {
  std::ofstream o(out_path);
  if (!o) throw std::runtime_error("cannot write " + out_path);
  o << std::setprecision(7);
  o << "{\"experiment\":\"" << experiment << "\",\"summary\":\"" << jsonEscape(summary) << "\",";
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
  for (size_t i = 0; i < scene.boxes.size(); ++i) {
    if (i) o << ",";
    writeBox(o, scene.boxes[i]);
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
  o << "]}," << provenance << ",\"frames\":[";
  // 10 ms replay frames; the terminal frame always survives downsampling.
  constexpr double kDownsample = 0.01;
  const double step = std::max(1.0, kDownsample / cfg.control_dt);
  double next_t = -1e9;
  bool first = true;
  for (size_t idx = 0; idx < recs.size(); ++idx) {
    const auto& r = recs[idx];
    const bool terminal = idx + 1 == recs.size();
    if (!terminal && r.f.t < next_t) continue;
    next_t = r.f.t + step * cfg.control_dt;
    if (!first) o << ",";
    first = false;
    const TelemetryFrame& f = r.f;
    o << "{\"t\":"; writeNum(o, f.t);
    o << ",\"q\":[";
    for (int i = 0; i < kDof; ++i) { if (i) o << ","; writeNum(o, f.q[i]); }
    o << "],\"qd\":[";
    for (int i = 0; i < kDof; ++i) { if (i) o << ","; writeNum(o, f.qd[i]); }
    o << "],\"tau\":[";
    for (int i = 0; i < kDof; ++i) { if (i) o << ","; writeNum(o, f.tau_cmd[i]); }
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
    for (int k = 0; k < 9; ++k) { if (k) o << ","; writeNum(o, f.ref_R[k]); }
    o << "],\"fen\":"; writeNum(o, f.f_est_n);
    o << ",\"ftn\":"; writeNum(o, f.f_true_n);
    o << ",\"fdes\":"; writeNum(o, f.f_des_n);
    o << ",\"cs\":" << f.contact_state << ",\"ph\":" << f.phase << ",\"sat\":" << f.saturated
      << ",\"fault\":" << f.fault_bits << ",\"safety\":" << f.safety_state
      << ",\"safety_valid\":" << f.safety_valid << ",\"fault_valid\":" << f.fault_valid
      << ",\"contacts\":" << f.tool_contacts << ",\"link_col\":" << f.link_collision
      << ",\"ctrl_us\":"; writeNum(o, f.ctrl_us);
    o << ",\"tick_us\":"; writeNum(o, f.tick_us);
    o << ",\"pos_err\":"; writeNum(o, f.pos_err);
    o << ",\"rot_err\":"; writeNum(o, f.rot_err);
    o << "}";
  }
  o << "]}\n";
}

int exportOne(const EScenario& sc, const std::string& results_dir, const std::string& out_dir) {
  const std::string csv_path = results_dir + "/raw_E_" + sc.name + ".csv";
  if (!std::filesystem::exists(csv_path)) {
    std::cout << "skip " << sc.name << ": no " << csv_path << "\n";
    return 0;
  }
  const RobotSpec robot = sc.peg ? makeKr7(ToolSpec{ToolType::Peg}) : makeKr7();
  SceneSpec scene;
  HoleFixture hf;
  if (sc.peg) {
    hf.enabled = true;
    hf.pose = Pose(Mat3::Identity(), Vec3(0.60, 0.0, 0.12));
    scene = scenePegInHole(hf);
  } else {
    scene = sceneSurface(sc.p.tilt);
  }
  EpisodeConfig cfg = makeEpisodeConfig(robot, scene);
  cfg.max_time = sc.peg ? 35.0 : 30.0;
  cfg.seed = sc.p.seed;
  cfg.controller = sc.p.controller;
  if (sc.p.hyb_wn_lin > 0.0) cfg.ctrl_params.hyb.wn_lin = sc.p.hyb_wn_lin;
  cfg.phys.contact_mu = sc.p.mu;
  cfg.phys.contact_stiffness = sc.p.k;
  cfg.phys.contact_damping = sc.p.d;
  cfg.ft.noise_force_std = sc.p.noise_f;
  cfg.ft.noise_torque_std = sc.p.noise_t;

  std::ifstream in(csv_path);
  if (!in) throw std::runtime_error("cannot read " + csv_path);
  std::string line;
  if (!std::getline(in, line)) throw std::runtime_error("empty CSV " + csv_path);
  Kinematics kin(robot);
  std::vector<Recorded> recs;
  double max_fk_tcp_dev = 0.0;
  while (std::getline(in, line)) {
    if (line.empty()) continue;
    const auto cols = splitCsv(line);
    Recorded r;
    if (!parseFrame(cols, r.f)) throw std::runtime_error("malformed CSV row in " + csv_path);
    const FkResult fk = kin.forward(Eigen::Map<const VecN>(r.f.q));
    for (int i = 0; i < kDof; ++i) r.link[i] = fk.link[i].p;
    r.R = fk.tcp.R;
    // The encoder-based TCP column is FK of the recorded q: a mismatch would mean the robot model
    // or tool does not match the trial, so it is treated as an error, not silently exported.
    max_fk_tcp_dev = std::max(max_fk_tcp_dev, (fk.tcp.p - Vec3(r.f.tcp[0], r.f.tcp[1], r.f.tcp[2])).norm());
    recs.push_back(r);
  }
  if (recs.empty()) throw std::runtime_error("no frames in " + csv_path);
  if (!(max_fk_tcp_dev < 1e-6)) {
    std::ostringstream m;
    m << "FK TCP does not match the recorded encoder TCP for " << sc.name << " (max deviation "
      << max_fk_tcp_dev << " m): robot model/tool mismatch, refusing to export";
    throw std::runtime_error(m.str());
  }

  std::ostringstream summary;
  std::ostringstream prov;
  const std::string csv_name = std::filesystem::path(csv_path).filename().string();
  prov << "\"provenance\":{\"kind\":\"derived_replay\",\"simulation_only\":true,\"source_csv\":\"" << csv_name
       << "\",\"generator\":\"kinetra_replay_export\",\"scenario\":{\"name\":\"" << sc.name
       << "\",\"seed\":" << sc.p.seed << ",\"tool\":\"" << (sc.peg ? "peg" : "stylus")
       << "\",\"target_contact_mu\":" << sc.p.mu << ",\"target_contact_k\":" << sc.p.k
       << ",\"target_contact_d\":" << sc.p.d << ",\"force_noise_std\":" << sc.p.noise_f
       << ",\"torque_noise_std\":" << sc.p.noise_t;
  if (sc.p.hyb_wn_lin > 0.0) prov << ",\"hybrid_wn_lin_override\":" << sc.p.hyb_wn_lin;
  if (sc.p.dist_amp != 0.0) prov << ",\"disturbance_N\":" << sc.p.dist_amp << ",\"disturbance_t0\":"
                                 << sc.p.dist_t0 << ",\"disturbance_t1\":" << sc.p.dist_t1;
  prov << "},\"reconstruction\":{\"frames\":\"recorded telemetry CSV rows (one per control tick)\","
          "\"downsample_s\":0.01,\"terminal_frame\":\"kept\","
          "\"links_and_R\":\"forward kinematics recomputed from recorded joint positions\","
          "\"tcp_true\":\"recorded ground truth\","
          "\"scene\":\"scenario definition (deterministic)\","
          "\"max_fk_tcp_deviation_m\":" << max_fk_tcp_dev
       << "},\"note\":\"Derived replay of a recorded simulation run: no controller was re-run and no frame was synthesized. Metrics in the summary are recomputed from the CSV with the experiment measurement window.\"}";

  const TelemetryFrame& last = recs.back().f;
  if (!sc.peg) {
    const double f_des = 10.0;  // SurfaceTaskConfig default, as used by the E trials
    const SurfaceCsvMetrics m = surfaceMetrics(recs, f_des);
    summary << "exported replay (simulation) controller=" << controllerKindName(cfg.controller)
            << " t=" << last.t << " mean_true_force=" << m.mean << "N force_err_rms=" << m.err_rms
            << "N peak_force=" << m.peak << "N contact_duty=" << m.duty
            << " stable_samples=" << m.stable_n << " terminal_fault_bits=" << last.fault_bits
            << " terminal_safety_state=" << last.safety_state;
    exportReplay<RobotSpec>(out_dir + "/" + sc.name + ".json", "surface", cfg, scene, recs,
                            summary.str(), prov.str());
  } else {
    double peak = 0, fsum = 0;
    int fn = 0;
    for (const auto& r : recs) {
      peak = std::max(peak, r.f.f_true_n);
      if (r.f.phase == static_cast<int>(Phase::Insert) || r.f.phase == static_cast<int>(Phase::Hold)) {
        fsum += r.f.f_true_n;
        ++fn;
      }
    }
    const Vec3 tcp_true(last.tcp_true[0], last.tcp_true[1], last.tcp_true[2]);
    const double depth_mm = -(tcp_true - hf.pose.p).dot(hf.pose.R.col(2)) * 1000.0;
    summary << "exported replay (simulation) controller=" << controllerKindName(cfg.controller)
            << " t=" << last.t << " insertion_depth=" << depth_mm << "mm peak_force=" << peak
            << "N insert_force_mean=" << (fn ? fsum / fn : NAN) << "N insert_samples=" << fn
            << " terminal_fault_bits=" << last.fault_bits
            << " terminal_safety_state=" << last.safety_state;
    exportReplay<RobotSpec>(out_dir + "/" + sc.name + ".json", "peg_in_hole", cfg, scene, recs,
                            summary.str(), prov.str());
  }
  std::cout << "wrote " << out_dir << "/" << sc.name << ".json  (" << recs.size() << " CSV rows, "
            << summary.str() << ")\n";
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  const std::string results_dir = argc > 1 ? argv[1] : "results";
  const std::string out_dir = argc > 2 ? argv[2] : "results/replays";
  std::vector<std::string> only;
  for (int i = 3; i < argc; ++i) only.push_back(argv[i]);
  try {
    std::filesystem::create_directories(out_dir);
    const std::vector<EScenario> all = eScenarios();
    int wrote = 0;
    for (const EScenario& sc : all) {
      if (!only.empty() && std::find(only.begin(), only.end(), sc.name) == only.end()) continue;
      wrote += exportOne(sc, results_dir, out_dir) == 0 ? 1 : 0;
    }
    std::cout << "done: " << wrote << " recordings checked\n";
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
