#include <doctest.h>
#include <limits>
#include <stdexcept>
#include <memory>
#include "kinetra/tasks.hpp"

using namespace kinetra;

namespace {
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

class OffsetHoldTask : public Task {
 public:
  VecN offset = VecN::Zero();
  bool inject_nan = false;
  void begin(const TaskContext&) override {}
  Reference update(const TaskContext& c) override {
    Reference r;
    r.q = c.js.q + offset;
    r.x = c.kin->tcpPose(c.js.q);
    if (inject_nan) r.x.p[0] = std::numeric_limits<double>::quiet_NaN();
    r.q_null = c.js.q;
    return r;
  }
};
}

TEST_CASE("Phase 5.2 residual timing validation") {
  RobotSpec r = makeKr7();
  EpisodeConfig cfg = makeEpisodeConfig(r, sceneEmpty());
  CHECK_NOTHROW(Episode(cfg, std::make_unique<HoldTask>()));
  cfg.control_dt = 0.0;
  CHECK_THROWS_AS(Episode(cfg, std::make_unique<HoldTask>()), std::invalid_argument);
  cfg = makeEpisodeConfig(r, sceneEmpty());
  cfg.control_dt = std::numeric_limits<double>::quiet_NaN();
  CHECK_THROWS_AS(Episode(cfg, std::make_unique<HoldTask>()), std::invalid_argument);
  cfg = makeEpisodeConfig(r, sceneEmpty());
  cfg.control_dt = 1e9;
  CHECK_THROWS_AS(Episode(cfg, std::make_unique<HoldTask>()), std::invalid_argument);
  cfg = makeEpisodeConfig(r, sceneEmpty());
  cfg.control_dt = 0.0015;
  CHECK_THROWS_AS(Episode(cfg, std::make_unique<HoldTask>()), std::invalid_argument);
  cfg = makeEpisodeConfig(r, sceneEmpty());
  cfg.est.update_rate_hz = 500.0;
  CHECK_THROWS_AS(Episode(cfg, std::make_unique<HoldTask>()), std::invalid_argument);
}

TEST_CASE("Phase 5.2 residual reset contract") {
  RobotSpec r = makeKr7();
  EpisodeConfig cfg = makeEpisodeConfig(r, sceneEmpty());
  cfg.max_time = 10.0;
  Episode ep(cfg, std::make_unique<HoldTask>());
  ep.triggerEStop();
  CHECK(!ep.tick(true));
  CHECK(ep.requestReset(false) == ResetResult::RejectedNoAck);
  ep.releaseEStop();
  CHECK(ep.requestReset(true) == ResetResult::Accepted);
  CHECK(ep.tick(true));
}

TEST_CASE("Phase 5.2 residual timing validation expanded") {
  RobotSpec r = makeKr7();
  auto cfg = [&]() { return makeEpisodeConfig(r, sceneEmpty()); };

  // Invalid control periods.
  for (double bad : {0.0, -0.001, 1e-300 * 0.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()}) {
    EpisodeConfig c = cfg();
    c.control_dt = bad;
    CHECK_THROWS_AS(Episode(c, std::make_unique<HoldTask>()), std::invalid_argument);
  }
  // Invalid physics periods.
  for (double bad : {0.0, -0.0005, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()}) {
    EpisodeConfig c = cfg();
    c.phys.timestep = bad;
    CHECK_THROWS_AS(Episode(c, std::make_unique<HoldTask>()), std::invalid_argument);
  }
  // Control period shorter than physics period.
  {
    EpisodeConfig c = cfg();
    c.control_dt = 0.00025;
    c.phys.timestep = 0.0005;
    c.est.update_rate_hz = 1.0 / c.control_dt;
    CHECK_THROWS_AS(Episode(c, std::make_unique<HoldTask>()), std::invalid_argument);
  }
  // Extreme finite ratio beyond policy.
  {
    EpisodeConfig c = cfg();
    c.control_dt = 1e308;
    c.phys.timestep = 1e-308;
    CHECK_THROWS_AS(Episode(c, std::make_unique<HoldTask>()), std::invalid_argument);
  }
  {
    EpisodeConfig c = cfg();
    c.control_dt = 500.5;
    c.phys.timestep = 0.0005;
    c.est.update_rate_hz = 1.0 / c.control_dt;
    CHECK_THROWS_AS(Episode(c, std::make_unique<HoldTask>()), std::invalid_argument);
  }
  // Non-integral ratio.
  {
    EpisodeConfig c = cfg();
    c.control_dt = 0.0012;
    c.phys.timestep = 0.0005;
    c.est.update_rate_hz = 1.0 / c.control_dt;
    CHECK_THROWS_AS(Episode(c, std::make_unique<HoldTask>()), std::invalid_argument);
  }
  // Estimator mismatch / invalid rates.
  for (double bad : {0.0, -1.0, 100.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()}) {
    EpisodeConfig c = cfg();
    c.est.update_rate_hz = bad;
    CHECK_THROWS_AS(Episode(c, std::make_unique<HoldTask>()), std::invalid_argument);
  }
  {
    EpisodeConfig c = cfg();
    c.est.update_rate_hz = 1000.1;
    CHECK_THROWS_AS(Episode(c, std::make_unique<HoldTask>()), std::invalid_argument);
  }
  // Valid non-default configuration.
  {
    EpisodeConfig c = cfg();
    c.control_dt = 0.002;
    c.phys.timestep = 0.00025;
    c.est.update_rate_hz = 500.0;
    CHECK_NOTHROW(Episode(c, std::make_unique<HoldTask>()));
  }
  // Boundary supported ratio.
  {
    EpisodeConfig c = cfg();
    c.control_dt = 500.0;
    c.phys.timestep = 0.0005;
    c.est.update_rate_hz = 1.0 / 500.0;
    CHECK_NOTHROW(Episode(c, std::make_unique<HoldTask>()));
  }
}

TEST_CASE("Phase 5.2 residual numerical robustness") {
  RobotSpec r = makeKr7();
  Dynamics dyn(r);
  // Nonfinite dynamics inputs propagate as NaN.
  VecN nanv = VecN::Constant(std::numeric_limits<double>::quiet_NaN());
  CHECK_FALSE(dyn.forwardDynamics(nanv, VecN::Zero(), VecN::Zero()).allFinite());
  CHECK_FALSE(dyn.forwardDynamics(VecN::Zero(), nanv, VecN::Zero()).allFinite());
  CHECK_FALSE(dyn.forwardDynamics(VecN::Zero(), VecN::Zero(), nanv).allFinite());
  // Helpers reject singular/indefinite matrices.
  using kinetra::operationalInertia;
  using kinetra::dynamicNullProjector;
  MatN M = MatN::Zero();
  Jac6N J = Jac6N::Zero();
  Mat6 L = operationalInertia(M, J, 1e-3);
  CHECK_FALSE(L.allFinite());
  MatN N = dynamicNullProjector(M, J, L);
  CHECK_FALSE(N.allFinite());
  L = operationalInertia(MatN::Identity(), J, -1.0);
  CHECK_FALSE(L.allFinite());
}

TEST_CASE("Phase 5.2 residual reset recovery braking") {
  RobotSpec r = makeKr7();
  EpisodeConfig cfg = makeEpisodeConfig(r, sceneEmpty());
  cfg.controller = ControllerKind::PdGravity;
  cfg.tare_time = 0.0;
  cfg.max_time = 10.0;
  auto task = std::make_unique<OffsetHoldTask>();
  OffsetHoldTask* ptr = task.get();
  ptr->offset = VecN::Constant(0.2);
  Episode ep(cfg, std::move(task));

  CHECK(ep.tick(true));
  CHECK(ep.tick(true));
  auto asVec = [](const double* a) { VecN v; for (int i = 0; i < kDof; ++i) v[i] = a[i]; return v; };
  const VecN hist = asVec(ep.frame().tau_req);
  CHECK(hist.cwiseAbs().maxCoeff() > 1e-3);

  ep.triggerEStop();
  CHECK(!ep.tick(true));
  ep.releaseEStop();
  CHECK(ep.requestReset(true) == ResetResult::Accepted);

  // First pending tick: supervisor applies its actual braking law, not the historical torque.
  CHECK(ep.tick(false));
  CHECK(ep.fault() == FaultCode::None);
  CHECK(ep.lastSupervisor()->braking);
  CHECK(ep.lastSupervisor()->fault == FaultCode::None);
  const VecN tau_req_pending = asVec(ep.frame().tau_req);
  const VecN tau_cmd_pending = asVec(ep.frame().tau_cmd);
  CHECK(tau_req_pending.cwiseAbs().maxCoeff() == doctest::Approx(0.0));
  VecN expected = VecN::Zero(); // overwritten below
  {
    JointState js;
    for (int i = 0; i < kDof; ++i) { js.q[i] = ep.frame().q[i]; js.qd[i] = ep.frame().qd[i]; }
    // gravity from episode dynamics
    expected = ep.dyn().gravity(js.q);
    for (int i = 0; i < kDof; ++i) expected[i] -= cfg.sup.brake_kd * js.qd[i];
    for (int i = 0; i < kDof; ++i) expected[i] = std::max(-cfg.sup.tau_max[i], std::min(cfg.sup.tau_max[i], expected[i]));
  }
  CHECK((tau_cmd_pending - expected).cwiseAbs().maxCoeff() < 1e-9);
  // The historical controller command is not replayed: the pending request is explicitly zero
  // while the applied torque is the supervisor's braking law.
  CHECK(tau_req_pending.cwiseAbs().maxCoeff() == doctest::Approx(0.0));
  CHECK(expected.cwiseAbs().maxCoeff() > 1e-3);

  // Watchdog is not synthetically refreshed during pending recovery.
  bool watchdog_latched = false;
  for (int i = 0; i < 25; ++i) {
    if (!ep.tick(false)) { watchdog_latched = true; break; }
  }
  CHECK(watchdog_latched);
  CHECK(hasFault(ep.fault(), FaultCode::Watchdog));

  // Fresh finite command clears recovery and removes braking.
  // Build a fresh episode for fresh-command recovery after a pending reset.
  EpisodeConfig cfg2 = makeEpisodeConfig(r, sceneEmpty());
  cfg2.controller = ControllerKind::PdGravity;
  cfg2.tare_time = 0.0;
  cfg2.max_time = 10.0;
  auto task2 = std::make_unique<OffsetHoldTask>();
  OffsetHoldTask* ptr2 = task2.get();
  ptr2->offset = VecN::Constant(0.2);
  Episode ep2(cfg2, std::move(task2));
  CHECK(ep2.tick(true));
  CHECK(ep2.tick(true));
  ep2.triggerEStop();
  CHECK(!ep2.tick(true));
  ep2.releaseEStop();
  CHECK(ep2.requestReset(true) == ResetResult::Accepted);
  CHECK(ep2.tick(false));
  CHECK(ep2.lastSupervisor()->braking);
  CHECK(ep2.tick(true));
  CHECK(ep2.fault() == FaultCode::None);
  CHECK(!ep2.lastSupervisor()->braking);
  const VecN fresh_req = asVec(ep2.frame().tau_req);
  const VecN fresh_cmd = asVec(ep2.frame().tau_cmd);
  CHECK(fresh_req.allFinite());
  CHECK(fresh_cmd.allFinite());
  CHECK((fresh_cmd - fresh_req).cwiseAbs().maxCoeff() < 1e-9);
}

TEST_CASE("Phase 5.2 residual fresh nonfinite command safety") {
  RobotSpec r = makeKr7();
  EpisodeConfig cfg = makeEpisodeConfig(r, sceneEmpty());
  cfg.tare_time = 0.0;
  cfg.max_time = 10.0;
  cfg.est.tare_samples = 1;
  auto task = std::make_unique<OffsetHoldTask>();
  OffsetHoldTask* ptr = task.get();
  Episode ep(cfg, std::move(task));
  CHECK(ep.tick(true));
  ep.triggerEStop();
  CHECK(!ep.tick(true));
  ep.releaseEStop();
  CHECK(ep.requestReset(true) == ResetResult::Accepted);
  ptr->inject_nan = true;
  bool ticked = ep.tick(true);
  CHECK(!ticked);
  CHECK(hasFault(ep.fault(), FaultCode::NonFiniteCommand));
  CHECK(ep.lastSupervisor()->braking);
  auto asVec = [](const double* a) { VecN v; for (int i = 0; i < kDof; ++i) v[i] = a[i]; return v; };
  const VecN tau_cmd = asVec(ep.frame().tau_cmd);
  CHECK(tau_cmd.allFinite());
  VecN expected = ep.dyn().gravity(asVec(ep.frame().q));
  for (int i = 0; i < kDof; ++i) expected[i] -= cfg.sup.brake_kd * asVec(ep.frame().qd)[i];
  for (int i = 0; i < kDof; ++i) expected[i] = std::max(-cfg.sup.tau_max[i], std::min(cfg.sup.tau_max[i], expected[i]));
  CHECK((tau_cmd - expected).cwiseAbs().maxCoeff() < 1e-9);
}
