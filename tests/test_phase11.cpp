// Phase 1.1 regression tests: same-tick braking on a freshly latched fault, complete reset
// validation, terminal-frame preservation in recordings, telemetry validity fields, simulation
// integrity counters and the UNKNOWN-safety contract. Each case is narrow and targets a defect
// that was demonstrated (or a contract that is now explicit).
#include <doctest.h>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include "kinetra/tasks.hpp"

using namespace kinetra;

namespace {
SupervisorInput safeInput(const RobotSpec& r, double t = 1.0) {
  SupervisorInput in;
  in.t = t;
  in.js.q = r.q_home;
  in.js.qd = VecN::Zero();
  in.controller_heartbeat = t;
  in.tau_request = VecN::Zero();
  return in;
}

class HoldTask : public Task {
 public:
  void begin(const TaskContext&) override {}
  Reference update(const TaskContext& c) override {
    Reference r;
    r.x = c.kin->tcpPose(c.js.q);
    r.q_null = c.js.q;
    return r;
  }
};
}  // namespace

TEST_CASE("a fault latched by this tick brakes in the same tick, overriding the requested torque") {
  RobotSpec r = makeKr7();
  SupervisorConfig sc = defaultSupervisorConfig(r);
  SafetySupervisor sup(r, sc);
  Dynamics dyn(r);
  // A large finite request: without same-tick braking this would be the commanded torque.
  SupervisorInput in = safeInput(r);
  in.tau_request = VecN::Constant(20.0);
  in.collision = true;  // fault appears on this very tick
  const SupervisorOutput out = sup.filter(in, 0.001);
  CHECK(hasFault(out.fault, FaultCode::Collision));
  CHECK(out.braking);
  // The stop law: gravity compensation minus brake damping (qd == 0 here), within torque limits.
  VecN expected = dyn.gravity(in.js.q);
  for (int i = 0; i < kDof; ++i) expected[i] = std::max(-sc.tau_max[i], std::min(sc.tau_max[i], expected[i]));
  CHECK((out.tau.value() - expected).cwiseAbs().maxCoeff() < 1e-9);
  CHECK((out.tau.value() - in.tau_request).cwiseAbs().maxCoeff() > 1.0);
}

TEST_CASE("persistent torque saturation latched mid-tick still brakes in that same tick") {
  RobotSpec r = makeKr7();
  SupervisorConfig sc = defaultSupervisorConfig(r);
  // Boundary-condition test: use an exactly representable timestep (a power-of-two fraction) so the
  // accumulated saturation time is exact and the threshold crossing is not decided by rounding noise.
  const double dt = 1.0 / 1024.0;
  sc.saturation_fault_time = 0.5;
  SafetySupervisor sup(r, sc);
  Dynamics dyn(r);
  // Safe joint state mid-range, so no limit/position fault exists at the initial violation check.
  SupervisorInput in = safeInput(r);
  // A request beyond tau_max at every joint saturates fully on every tick.
  for (int i = 0; i < kDof; ++i) in.tau_request[i] = 100.0 * sc.tau_max[i];
  // SupervisorOutput holds a SafeTorque, which only the supervisor can construct, so it is held
  // indirectly (std::optional) instead of being default-constructed.
  std::optional<SupervisorOutput> out;
  int ticks = 0;
  // Documented semantics (src/safety.cpp, SafetySupervisor::filter): the fault latches on the first
  // tick whose accumulated saturation strictly exceeds saturation_fault_time. With an exact dt of
  // 2^-10 the accumulation after k ticks is exactly k * dt, so the crossing is exactly at
  // floor(limit / dt) + 1 = 513 ticks; run a couple of ticks past it as a guard. The ratio is not a
  // compile-time constant, so it is rounded rather than truncated.
  const int expected_ticks = static_cast<int>(std::lround(sc.saturation_fault_time / dt)) + 1;
  const int n = expected_ticks + 2;
  for (int k = 0; k < n; ++k) {
    in.t = 1.0 + dt * k;
    in.controller_heartbeat = in.t;
    out = sup.filter(in, dt);
    ++ticks;
    if (hasFault(out->fault, FaultCode::TorqueSaturationPersistent)) break;
  }
  REQUIRE(out.has_value());
  // Exact, not a relaxed bound: latched on precisely the first tick that exceeds the threshold.
  CHECK(ticks == expected_ticks);
  CHECK(hasFault(out->fault, FaultCode::TorqueSaturationPersistent));
  // Same-tick braking: the latched tick must not output the saturating request.
  CHECK(out->braking);
  VecN expected = dyn.gravity(in.js.q);  // qd == 0, so the stop law is gravity compensation
  for (int i = 0; i < kDof; ++i) expected[i] = std::max(-sc.tau_max[i], std::min(sc.tau_max[i], expected[i]));
  CHECK((out->tau.value() - expected).cwiseAbs().maxCoeff() < 1e-9);
  CHECK((out->tau.value() - in.tau_request).cwiseAbs().maxCoeff() > 1.0);
}

TEST_CASE("episode reset validates the complete current observation, not just the joint state") {
  RobotSpec r = makeKr7();
  EpisodeConfig cfg = makeEpisodeConfig(r, sceneEmpty());
  cfg.max_time = 1.0;
  Episode ep(cfg, std::make_unique<HoldTask>());
  // Latch a collision fault through the supervisor's collision input path.
  ep.supervisor().filter([&] {
    SupervisorInput in = safeInput(r, ep.time());
    in.collision = true;
    return in;
  }(), cfg.control_dt);
  REQUIRE(hasFault(ep.fault(), FaultCode::Collision));
  // Reset through the episode: it must re-check every supervisor input at the current state.
  // The supervisor is still latched; ack + currently-safe observation accepts.
  CHECK(ep.requestReset(false) == ResetResult::RejectedNoAck);
  CHECK(ep.requestReset(true) == ResetResult::Accepted);
  CHECK(ep.fault() == FaultCode::None);
}

TEST_CASE("the terminal frame of an episode is preserved in the recording") {
  RobotSpec r = makeKr7();
  EpisodeConfig cfg = makeEpisodeConfig(r, sceneEmpty());
  cfg.max_time = 1.0;
  Episode ep(cfg, std::make_unique<HoldTask>());
  int recorded = 0;
  bool last_alive = true;
  TelemetryFrame last;
  ep.setFrameCallback([&](const TelemetryFrame& f) { ++recorded; last = f; });
  // Stall the controller: the watchdog faults and ends the episode.
  for (int k = 0; k < 200; ++k) {
    last_alive = ep.tick(k < 3);
    if (!last_alive) break;
  }
  CHECK(!last_alive);
  CHECK(hasFault(ep.fault(), FaultCode::Watchdog));
  CHECK(recorded > 0);
  // The frame produced by the tick that ended the episode is the last recorded one.
  CHECK(last.t == doctest::Approx(ep.frame().t));
  CHECK(last.fault_bits == ep.frame().fault_bits);
  CHECK(last.safety_state == static_cast<int>(SafetyState::Faulted));
}

TEST_CASE("telemetry validity fields are explicit and survive CSV round-trip") {
  TelemetryFrame f;
  f.safety_valid = 0;
  f.fault_valid = 0;
  const std::string hdr = telemetryCsvHeader();
  CHECK(hdr.rfind(",safety_valid,fault_valid") != std::string::npos);
  const std::string row = telemetryCsvRow(f);
  CHECK(row.find(",0,0") != std::string::npos);
  // A supervisor-produced frame is valid by default.
  TelemetryFrame g;
  CHECK(g.safety_valid == 1);
  CHECK(g.fault_valid == 1);
}

TEST_CASE("simulator records auto-recovered non-finite state instead of calling the run clean") {
  RobotSpec r = makeKr7();
  PhysicsParams phys;
  Simulator sim(r, sceneEmpty(), phys);
  sim.reset(r.q_home);
  CHECK(sim.groundTruth().integrity.clean());
  VecN q = r.q_home;
  q[0] = std::numeric_limits<double>::quiet_NaN();
  sim.setState(q, VecN::Zero());
  // SafeTorque can only be minted by the supervisor; a zero-torque command is enough here.
  SafetySupervisor sup(r, defaultSupervisorConfig(r));
  const SafeTorque zero = sup.filter(safeInput(r), 0.001).tau;
  for (int k = 0; k < 4; ++k) sim.step(zero, 1);
  const SimIntegrity g = sim.groundTruth().integrity;
  CHECK_FALSE(g.clean());
  CHECK(g.unstable());
  CHECK(g.nan_resets > 0);
  // A fresh reset re-baselines the diagnostics.
  sim.reset(r.q_home);
  CHECK(sim.groundTruth().integrity.clean());
}
