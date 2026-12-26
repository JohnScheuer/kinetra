// Simulation safety supervisor and runtime fault-injection tests.
#include <doctest.h>
#include <limits>
#include <memory>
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

TEST_CASE("safety supervisor detects each fault class and latches until explicit reset") {
  RobotSpec r = makeKr7();
  SupervisorConfig sc = defaultSupervisorConfig(r);
  sc.saturation_fault_time = 0.025;
  sc.contact_force_limit = 5.0;
  sc.contact_force_debounce = 0.001;
  SafetySupervisor sup(r, sc);
  ResetRequest ack{true};
  const double dt = 0.001;

  // Joint position limit.
  {
    SupervisorInput in = safeInput(r);
    in.js.q[0] = r.joints[0].q_max + sc.hard_margin + 0.01;
    auto out = sup.filter(in, dt);
    CHECK(hasFault(out.fault, FaultCode::JointPosition));
    CHECK(out.state == SafetyState::Faulted);
    CHECK(out.braking);
    auto o2 = sup.filter(safeInput(r, 1.001), dt);
    CHECK(hasFault(o2.fault, FaultCode::JointPosition));  // latched
    CHECK(sup.reset(ResetRequest{false}, safeInput(r)) == ResetResult::RejectedNoAck);
    CHECK(sup.reset(ack, safeInput(r)) == ResetResult::Accepted);
    CHECK(sup.state() == SafetyState::Normal);
  }

  // Joint velocity limit.
  {
    SupervisorInput in = safeInput(r);
    in.js.qd[0] = 1.2 * sc.velocity_fault_ratio * r.joints[0].qd_max;
    auto out = sup.filter(in, dt);
    CHECK(hasFault(out.fault, FaultCode::JointVelocity));
    CHECK(sup.reset(ack, safeInput(r)) == ResetResult::Accepted);
  }

  // Non-finite state and non-finite command.
  {
    SupervisorInput in = safeInput(r);
    in.js.q[2] = std::numeric_limits<double>::quiet_NaN();
    auto out = sup.filter(in, dt);
    CHECK(hasFault(out.fault, FaultCode::NonFiniteState));
    CHECK(out.tau.value().allFinite());
    SupervisorInput still_bad = safeInput(r);
    still_bad.js.q[2] = std::numeric_limits<double>::quiet_NaN();
    CHECK(sup.reset(ack, still_bad) == ResetResult::RejectedStillUnsafe);
    CHECK(sup.reset(ack, safeInput(r)) == ResetResult::Accepted);

    SupervisorInput inf = safeInput(r);
    inf.tau_request[1] = std::numeric_limits<double>::infinity();
    auto o2 = sup.filter(inf, dt);
    CHECK(hasFault(o2.fault, FaultCode::NonFiniteCommand));
    CHECK(o2.tau.value().allFinite());
    CHECK(sup.reset(ack, safeInput(r)) == ResetResult::Accepted);
  }

  // Contact force with debounce.
  {
    SupervisorInput in = safeInput(r);
    in.contact.f = Vec3(10.0, 0.0, 0.0);
    auto out = sup.filter(in, dt);
    CHECK(hasFault(out.fault, FaultCode::ContactForce));
    CHECK(sup.reset(ack, safeInput(r)) == ResetResult::Accepted);
  }

  // Collision input.
  {
    SupervisorInput in = safeInput(r);
    in.collision = true;
    auto out = sup.filter(in, dt);
    CHECK(hasFault(out.fault, FaultCode::Collision));
    CHECK(sup.reset(ack, safeInput(r)) == ResetResult::Accepted);
  }

  // Watchdog timeout.
  {
    SupervisorInput in = safeInput(r, 2.0);
    in.controller_heartbeat = 1.9;
    auto out = sup.filter(in, dt);
    CHECK(hasFault(out.fault, FaultCode::Watchdog));
    CHECK(sup.reset(ack, safeInput(r, 2.1)) == ResetResult::Accepted);
  }

  // Persistent torque saturation.
  {
    for (int k = 0; k < 4; ++k) {
      SupervisorInput in = safeInput(r, 3.0 + k * 0.01);
      in.tau_request[0] = 1e6;
      auto out = sup.filter(in, 0.01);
      if (k < 3) CHECK(out.clamped);
      if (k < 2) CHECK(out.fault == FaultCode::None);
      else CHECK(hasFault(out.fault, FaultCode::TorqueSaturationPersistent));
    }
    CHECK(sup.reset(ack, safeInput(r, 3.1)) == ResetResult::Accepted);
  }

  // Soft joint-limit derating and per-joint torque clamp.
  {
    SupervisorInput in = safeInput(r, 4.0);
    in.js.q[0] = r.joints[0].q_max - 0.5 * sc.soft_margin;
    in.tau_request[0] = 40.0;
    in.tau_request[1] = 1e5;
    auto out = sup.filter(in, dt);
    CHECK(out.saturated);
    CHECK(out.clamped);
    CHECK(std::abs(out.tau.value()[0]) < 40.0);
    CHECK(std::abs(out.tau.value()[1]) <= sc.tau_max[1] + 1e-9);
    CHECK(out.fault == FaultCode::None);
  }
}

TEST_CASE("emergency stop latches, blocks reset while active, and recovers explicitly") {
  RobotSpec r = makeKr7();
  SafetySupervisor sup(r, defaultSupervisorConfig(r));
  sup.triggerEStop();
  CHECK(hasFault(sup.fault(), FaultCode::EStop));
  auto out = sup.filter(safeInput(r), 0.001);
  CHECK(hasFault(out.fault, FaultCode::EStop));
  CHECK(out.braking);
  CHECK(sup.reset(ResetRequest{true}, safeInput(r)) == ResetResult::RejectedEStopActive);
  sup.releaseEStop();
  CHECK(hasFault(sup.fault(), FaultCode::EStop));  // still latched
  CHECK(sup.reset(ResetRequest{true}, safeInput(r)) == ResetResult::Accepted);
  CHECK(sup.state() == SafetyState::Normal);
}

TEST_CASE("episode latches watchdog fault and recovers through explicit reset") {
  RobotSpec r = makeKr7();
  EpisodeConfig cfg = makeEpisodeConfig(r, sceneEmpty());
  cfg.max_time = 1.0;
  Episode ep(cfg, std::make_unique<HoldTask>());
  bool alive = true;
  for (int k = 0; k < 100 && alive; ++k) alive = ep.tick(k < 5);
  CHECK(hasFault(ep.fault(), FaultCode::Watchdog));
  CHECK(ep.finished());
  CHECK(ep.frame().safety_state == static_cast<int>(SafetyState::Faulted));
  CHECK(ep.requestReset(false) == ResetResult::RejectedNoAck);
  CHECK(ep.requestReset(true) == ResetResult::Accepted);
  CHECK(ep.fault() == FaultCode::None);
  CHECK(!ep.finished());
  CHECK(ep.tick(true));
}

TEST_CASE("episode emergency stop brakes and can be reset after release") {
  RobotSpec r = makeKr7();
  EpisodeConfig cfg = makeEpisodeConfig(r, sceneEmpty());
  cfg.max_time = 1.0;
  Episode ep(cfg, std::make_unique<HoldTask>());
  ep.triggerEStop();
  CHECK(!ep.tick());
  CHECK(hasFault(ep.fault(), FaultCode::EStop));
  CHECK(ep.requestReset(true) == ResetResult::RejectedEStopActive);
  ep.releaseEStop();
  CHECK(ep.requestReset(true) == ResetResult::Accepted);
  CHECK(ep.fault() == FaultCode::None);
  CHECK(ep.tick(true));
}

TEST_CASE("non-finite plant state triggers a latched safety fault") {
  RobotSpec r = makeKr7();
  EpisodeConfig cfg = makeEpisodeConfig(r, sceneEmpty());
  cfg.max_time = 1.0;
  Episode ep(cfg, std::make_unique<HoldTask>());
  REQUIRE(ep.tick(true));
  ep.sim().setState(VecN::Constant(std::numeric_limits<double>::quiet_NaN()), VecN::Zero());
  CHECK(!ep.tick(true));
  CHECK(hasFault(ep.fault(), FaultCode::NonFiniteState));
  CHECK(ep.finished());
}
