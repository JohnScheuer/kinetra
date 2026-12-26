// Regression tests for K5-I1: stable hybrid force/position tracking on a sliding contact
// and deterministic peg-in-hole insertion.
#include <doctest.h>
#include <cmath>
#include <memory>
#include "kinetra/tasks.hpp"

using namespace kinetra;

namespace {
struct SurfaceMetrics {
  int stable_n = 0;
  double true_mean = 0, true_err_rms = 0, true_peak = 0, duty = 0, sat_frac = 0;
  TaskStatus status = TaskStatus::Running;
  FaultCode fault = FaultCode::None;
};
SurfaceMetrics runSurface(double tilt_deg) {
  RobotSpec r = makeKr7();
  SurfaceTaskConfig sc;
  sc.tilt_deg = tilt_deg;
  EpisodeConfig cfg = makeEpisodeConfig(r, sceneSurface(tilt_deg));
  cfg.max_time = 25.0;
  Episode ep(cfg, std::make_unique<SurfaceTask>(sc));
  double t_stable = -1;
  double sum = 0, sum2 = 0, peak = 0;
  int n = 0, contact = 0, sat = 0;
  while (ep.tick()) {
    const TelemetryFrame& f = ep.frame();
    if (f.contact_state == static_cast<int>(ContactState::StableContact)) {
      if (t_stable < 0) t_stable = f.t;
      if (f.t > t_stable + 0.5) {
        sum += f.f_true_n;
        sum2 += f.f_true_n * f.f_true_n;
        peak = std::max(peak, f.f_true_n);
        contact += f.tool_contacts > 0 ? 1 : 0;
        sat += f.saturated;
        ++n;
      }
    }
  }
  SurfaceMetrics m;
  m.stable_n = n;
  if (n > 0) {
    m.true_mean = sum / n;
    m.true_err_rms = std::sqrt(sum2 / n - m.true_mean * m.true_mean);
    m.true_peak = peak;
    m.duty = double(contact) / n;
    m.sat_frac = double(sat) / n;
  }
  m.status = ep.taskStatus();
  m.fault = ep.fault();
  return m;
}
}  // namespace

TEST_CASE("surface force control tracks target force without contact chatter") {
  const SurfaceMetrics m = runSurface(0.0);
  MESSAGE("stable_n=" << m.stable_n << " mean=" << m.true_mean << " rms=" << m.true_err_rms << " peak=" << m.true_peak << " duty=" << m.duty << " sat=" << m.sat_frac);
  CHECK(m.stable_n > 5000);
  CHECK(m.status == TaskStatus::Succeeded);
  CHECK(m.fault == FaultCode::None);
  CHECK(std::abs(m.true_mean - 10.0) < 0.5);
  CHECK(m.true_err_rms < 1.0);   // pre-correction baseline: ~24.7 N RMS, peak 128 N, duty 0.18
  CHECK(m.true_peak < 15.0);
  CHECK(m.duty > 0.95);
  CHECK(m.sat_frac == 0.0);
}

TEST_CASE("tilted surface hybrid force/position tracking stays within joint limits") {
  const SurfaceMetrics m = runSurface(20.0);
  MESSAGE("stable_n=" << m.stable_n << " mean=" << m.true_mean << " rms=" << m.true_err_rms << " peak=" << m.true_peak << " duty=" << m.duty << " sat=" << m.sat_frac);
  CHECK(m.stable_n > 5000);
  CHECK(m.status == TaskStatus::Succeeded);
  CHECK(m.fault == FaultCode::None);
  CHECK(std::abs(m.true_mean - 10.0) < 0.5);
  CHECK(m.true_err_rms < 1.0);
  CHECK(m.duty > 0.95);
  CHECK(m.sat_frac < 0.01);
}

TEST_CASE("peg-in-hole inserts with lateral misalignment") {
  RobotSpec r = makeKr7(ToolSpec{ToolType::Peg});
  HoleFixture f;
  f.enabled = true;
  f.pose = Pose(Mat3::Identity(), Vec3(0.60, 0.0, 0.12));
  PegTaskConfig pc;
  pc.nominal_hole = Pose(f.pose.R, f.pose.p + Vec3(0.0015, 0.0, 0.0));  // 1.5 mm believed offset
  EpisodeConfig cfg = makeEpisodeConfig(r, scenePegInHole(f));
  cfg.max_time = 30.0;
  Episode ep(cfg, std::make_unique<PegTask>(pc));
  while (ep.tick()) {}
  const GroundTruth gt = ep.sim().groundTruth();
  const double depth = (gt.tcp.p - f.pose.p).dot(f.pose.R.col(2));
  MESSAGE("status=" << int(ep.taskStatus()) << " fault=" << faultNames(ep.fault()) << " depth=" << depth << " t=" << ep.time());
  CHECK(ep.taskStatus() == TaskStatus::Succeeded);
  CHECK(ep.fault() == FaultCode::None);
  CHECK(depth < -0.9 * f.depth);
}
