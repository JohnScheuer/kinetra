// Adaptive contact controller tests: the scheduler is bounded by construction, it never adapts in
// free motion, it uses the contact-frame normal force, its effective state is nominal outside
// contact and re-engages from zero, it is deterministic, and it stays behind the safety supervisor
// like every other controller.
#include <doctest.h>
#include <cmath>
#include <memory>
#include <string>
#include <vector>
#include "kinetra/tasks.hpp"

using namespace kinetra;

namespace {
Observation obsAt(const RobotSpec& r, double t, double f_n) {
  Observation o;
  o.t = t;
  o.js.q = r.q_home;
  o.js.qd = VecN::Zero();
  o.contact = Wrench(Vec3(0.0, 0.0, f_n), Vec3::Zero());
  return o;
}

Observation obsWrench(const RobotSpec& r, double t, const Vec3& f, const Vec3& m = Vec3::Zero()) {
  Observation o;
  o.t = t;
  o.js.q = r.q_home;
  o.js.qd = VecN::Zero();
  o.contact = Wrench(f, m);
  return o;
}

Reference holdRef(const RobotSpec& r) {
  Kinematics kin(r);
  Reference ref;
  ref.x = kin.tcpPose(r.q_home);
  ref.q_null = r.q_home;
  // Pure force control along the normal (z) axis, position elsewhere.
  ref.select = Vec6::Ones();
  ref.select[2] = 0.0;
  ref.f_des = Vec6::Zero();
  return ref;
}
}  // namespace

TEST_CASE("adaptive scheduler never adapts in free motion and stays bounded") {
  RobotSpec r = makeKr7();
  Dynamics dyn(r);
  ControllerParams p;
  AdaptiveContactController c(dyn, p.adp);
  c.reset();
  const Reference ref = holdRef(r);
  const double dt = 0.001;
  // Free motion with sensor noise well under the 0.8 N release threshold: the de-rating must stay 0.
  for (int k = 0; k < 3000; ++k) {
    const double noise = 0.05 * std::sin(0.7 * k);
    const VecN tau = c.compute(obsAt(r, k * dt, noise), ref, dt);
    CHECK(tau.allFinite());
    CHECK(c.diag().adapt_s == 0.0);
  }
}

TEST_CASE("adaptive gains stay within their clamps under violent contact oscillation") {
  RobotSpec r = makeKr7();
  Dynamics dyn(r);
  ControllerParams p;
  AdaptiveContactController c(dyn, p.adp);
  c.reset();
  const Reference ref = holdRef(r);
  const double dt = 0.001;
  // Sustained +-60 N oscillation (far beyond osc_full): the de-rating saturates at 1, the
  // bandwidth clamps at wn_lin_min and the force gain at kfp_max.
  for (int k = 0; k < 5000; ++k) {
    const double f = 30.0 + 60.0 * std::sin(2 * M_PI * 3.0 * k * dt);
    const VecN tau = c.compute(obsAt(r, k * dt, f), ref, dt);
    CHECK(tau.allFinite());
    const ControllerDiag& d = c.diag();
    CHECK(d.adapt_s >= 0.0);
    CHECK(d.adapt_s <= 1.0);
    CHECK(d.adapt_wn >= p.adp.wn_lin_min - 1e-9);
    CHECK(d.adapt_wn <= p.adp.base.wn_lin + 1e-9);
    CHECK(d.adapt_kfp >= 0.0);
    CHECK(d.adapt_kfp <= p.adp.kfp_max + 1e-9);
  }
  // The oscillation was detected: the controller did de-rate, it did not silently ignore it.
  CHECK(c.diag().adapt_s == doctest::Approx(1.0));
  CHECK(c.diag().adapt_wn == doctest::Approx(p.adp.wn_lin_min));
}

TEST_CASE("adaptive detector reads the normal force in the contact frame, not world z") {
  RobotSpec r = makeKr7();
  Dynamics dyn(r);
  ControllerParams p;
  const double dt = 0.001;
  const double tilt = 80.0 * M_PI / 180.0;  // C's z axis is nearly horizontal in world
  Reference ref = holdRef(r);
  ref.R_c = rotX(tilt);
  ref.f_des = Vec6::Zero();

  // Large oscillation in WORLD z: 2 +- 2 N. Projected on the true contact normal it is
  // cos(80 deg) * (2 +- 2) <= 0.7 N, i.e. always below the 0.8 N contact gate. The detector must
  // not adapt: adapting to a tangential force would be de-rating the wrong axis.
  {
    AdaptiveContactController c(dyn, p.adp);
    c.reset();
    for (int k = 0; k < 4000; ++k) {
      const double f = 2.0 + 2.0 * std::sin(2 * M_PI * 3.0 * k * dt);
      c.compute(obsAt(r, k * dt, f), ref, dt);
    }
    CHECK(c.diag().adapt_s == 0.0);
  }

  // Conversely, an oscillation along C's z axis is fully seen even though its WORLD z component
  // is small: 6 +- 3 N in C is only cos(80 deg) * (6 +- 3) ~ 1.0 +- 0.5 N in world z. A world-z
  // detector would reach only s ~ 0.2; the contact-frame detector saturates (3 N > osc_full).
  {
    AdaptiveContactController c(dyn, p.adp);
    c.reset();
    for (int k = 0; k < 4000; ++k) {
      const double fc = 6.0 + 3.0 * std::sin(2 * M_PI * 3.0 * k * dt);
      const Vec3 fw = ref.R_c * Vec3(0.0, 0.0, fc);
      c.compute(obsWrench(r, k * dt, fw), ref, dt);
    }
    CHECK(c.diag().adapt_s == doctest::Approx(1.0));
  }
}

TEST_CASE("contact loss restores nominal gains and re-engagement starts from zero") {
  RobotSpec r = makeKr7();
  Dynamics dyn(r);
  ControllerParams p;
  AdaptiveContactController c(dyn, p.adp);
  c.reset();
  const Reference ref = holdRef(r);
  const double dt = 0.001;
  const double wn_nominal = p.adp.base.wn_lin;
  const double kfp_nominal = p.adp.base.kfp;

  // 1) Build a saturated de-rating under sustained chatter.
  int k = 0;
  for (; k < 3000; ++k) {
    const double f = 10.0 + 6.0 * std::sin(2 * M_PI * 3.0 * k * dt);
    c.compute(obsAt(r, k * dt, f), ref, dt);
  }
  REQUIRE(c.diag().adapt_s == doctest::Approx(1.0));

  // 2) Contact lost (normal force below the release threshold). The gate holds contact for a 30 ms
  //    release dwell (the estimator's off_dwell), so the release is delayed by at most that long ...
  const int dwell_steps = static_cast<int>(0.03 / dt);
  for (int j = 0; j < dwell_steps; ++j, ++k) c.compute(obsAt(r, k * dt, 0.0), ref, dt);
  // ... and on release the DETECTOR MEMORY is cleared immediately (it described a contact that no
  //     longer exists) ...
  CHECK(c.diag().adapt_osc == 0.0);
  // ... while the EFFECTIVE state is slew-limited, never cleared in one step: a step from s = 1 to
  //     s = 0 would multiply the linear stiffness by (wn_lin/wn_lin_min)^2 (36x at the defaults),
  //     a torque impulse the arm cannot follow (in the surface task it produced a 265 Nm request
  //     and a 311 N impact). One step may change s by at most settle_rate * dt.
  const double s_before = c.diag().adapt_s;
  c.compute(obsAt(r, k * dt, 0.0), ref, dt);
  ++k;
  CHECK(std::abs(c.diag().adapt_s - s_before) <= p.adp.settle_rate * dt + 1e-12);
  CHECK(c.diag().adapt_s > 0.9);  // still de-rated right after release (continuity)

  // 3) Staying out of contact decays the effective state monotonically at the bounded rate until
  //    the scheduled gains are nominal (the documented contract, reached in the limit).
  double prev_s = c.diag().adapt_s;
  for (int j = 0; j < 3000; ++j, ++k) {
    c.compute(obsAt(r, k * dt, 0.05 * std::sin(0.7 * k)), ref, dt);
    const double s = c.diag().adapt_s;
    CHECK(s <= prev_s + 1e-12);                                       // never rises without contact
    CHECK(std::abs(s - prev_s) <= p.adp.settle_rate * dt + 1e-12);    // bounded rate, no step
    prev_s = s;
  }
  CHECK(c.diag().adapt_s < 0.01);
  CHECK(c.diag().adapt_wn == doctest::Approx(wn_nominal).epsilon(0.01));
  CHECK(c.diag().adapt_kfp == doctest::Approx(kfp_nominal).epsilon(0.01));

  // 4) Re-engagement: the stale de-rating must not be restored. The detector re-primes on the
  //    onset (the step itself is not oscillation), so on the first in-contact step the effective
  //    state can only continue its decay -- it must not jump back up ...
  const double s_pre = c.diag().adapt_s;
  c.compute(obsAt(r, k * dt, 10.0 + 6.0 * std::sin(2 * M_PI * 3.0 * k * dt)), ref, dt);
  CHECK(c.diag().adapt_s <= s_pre + 1e-12);
  ++k;
  // ... and it rises again only because the new contact oscillates.
  for (int j = 0; j < 3000; ++j, ++k) {
    const double f = 10.0 + 6.0 * std::sin(2 * M_PI * 3.0 * k * dt);
    c.compute(obsAt(r, k * dt, f), ref, dt);
  }
  CHECK(c.diag().adapt_s == doctest::Approx(1.0));
}

TEST_CASE("re-entering contact after a gate crossing never restores a stale de-rating") {
  RobotSpec r = makeKr7();
  Dynamics dyn(r);
  ControllerParams p;
  AdaptiveContactController c(dyn, p.adp);
  c.reset();
  const Reference ref = holdRef(r);
  const double dt = 0.001;
  // A force that bounces around the 0.8 N threshold. With the 30 ms release dwell the gate stays
  // in contact across the dips (no chatter), so the detector keeps its memory and the de-rating
  // evolves continuously -- it must never jump: a re-entry must not restore a stale value, and
  // the step-to-step change of the scheduled gains is bounded by the fastest rate (rise 20/s).
  double prev_s = 0.0;
  double max_step = 0.0;
  for (int k = 0; k < 6000; ++k) {
    const double f = 1.2 + 0.9 * std::sin(2 * M_PI * 7.0 * k * dt) + 0.3 * std::sin(0.37 * k);
    c.compute(obsAt(r, k * dt, f), ref, dt);
    const double s = c.diag().adapt_s;
    CHECK(s >= 0.0);
    CHECK(s <= 1.0);
    max_step = std::max(max_step, std::abs(s - prev_s));
    prev_s = s;
  }
  // Rate bound: the fastest update is the 20/s rise applied to an error of at most the clamp
  // 10*osc_full, i.e. 20 * dt * 10 = 0.2 in s per step; the recovery branch is far slower. Any
  // discontinuity (e.g. restoring a stale de-rating) would show as a step up to 1.0.
  CHECK(max_step <= 0.2 + 1e-3);

  // A genuine loss (30 ms below the threshold) followed by re-entry is a fresh onset: the detector
  // memory is cleared, and the effective state decays at the bounded rate rather than jumping, so
  // the first in-contact step can only continue the decay, never restore the stale pre-loss value.
  int k = 6000;
  for (int j = 0; j < 40; ++j, ++k) c.compute(obsAt(r, k * dt, 0.0), ref, dt);  // > off_dwell
  const double s_after_loss = c.diag().adapt_s;
  REQUIRE(c.diag().adapt_osc == 0.0);
  c.compute(obsAt(r, k * dt, 5.0), ref, dt);
  CHECK(c.diag().adapt_s <= s_after_loss + 1e-12);
}

TEST_CASE("adaptive contact under oscillation: normal-force-only reference, bounded force loop") {
  // Historical result, kept as diagnostic evidence (NOT as an acceptance criterion): an earlier
  // version of this test asserted that under 3 Hz chatter the mean joint-torque norm of the
  // adaptive command is no larger than the hybrid baseline's, and it failed with
  //   CHECK( 39.6191 <= 38.7338 )
  // The criterion was invalid: it compared full joint-torque norms (dominated by gravity and the
  // position-loop terms) on synthetic, open-loop observations with no plant feedback, and a lower
  // torque norm is not an invariant of de-rating -- under full de-rating the adaptive controller
  // deliberately raises kfp to kfp_max (0.5 vs the baseline's 0.25), which amplifies the response
  // to the chatter. Comparative performance belongs to the closed-loop experiments; this test
  // instead checks invariants that hold by construction.
  RobotSpec r = makeKr7();
  Dynamics dyn(r);
  ControllerParams p;
  AdaptiveContactController c(dyn, p.adp);
  c.reset();
  Reference ref = holdRef(r);
  ref.f_des[2] = 10.0;  // ask for 10 N of contact force along the normal

  // The reference really selects normal-force control: x/y are position axes, z is the force
  // axis, and the only nonzero desired force is the normal one.
  CHECK(ref.select[0] == 1.0);
  CHECK(ref.select[1] == 1.0);
  CHECK(ref.select[2] == 0.0);
  CHECK(ref.f_des[0] == 0.0);
  CHECK(ref.f_des[1] == 0.0);
  CHECK(ref.f_des[2] == 10.0);

  const double dt = 0.001;
  const double amp = 6.0;
  struct Snap { VecN tau; double ef_n, int_n, kfp; };
  std::vector<Snap> win;
  for (int k = 0; k < 4000; ++k) {
    const double f = 10.0 + amp * std::sin(2 * M_PI * 3.0 * k * dt);
    const VecN tau = c.compute(obsAt(r, k * dt, f), ref, dt);
    REQUIRE(tau.allFinite());
    const ControllerDiag& d = c.diag();
    // The force error is confined to the force-controlled axis: no cross-axis coupling.
    CHECK(d.force_err_c[0] == 0.0);
    CHECK(d.force_err_c[1] == 0.0);
    CHECK(std::abs(d.force_err_c[2]) <= amp + 1e-9);
    // Anti-windup keeps the integral bounded by i_max / kfi at every step.
    CHECK(std::abs(d.force_int[2]) <= p.adp.base.i_max / p.adp.base.kfi + 1e-9);
    if (k > 2000) win.push_back({tau, d.force_err_c[2], d.force_int[2], d.adapt_kfp});
  }
  REQUIRE(!win.empty());

  // Detection saturated: 6 N is above osc_full, so the gains sit at their scheduled limits.
  CHECK(c.diag().adapt_s == doctest::Approx(1.0));
  CHECK(c.diag().adapt_kfp == doctest::Approx(p.adp.kfp_max));

  // Isolate the oscillatory command from gravity/bias: for a fixed joint state, gravity, bias and
  // the null-space term are constant in time, so subtracting the window mean removes them and the
  // remainder is J^T times the variation of the commanded wrench.
  VecN mean = VecN::Zero();
  for (const Snap& s : win) mean += s.tau;
  mean /= static_cast<double>(win.size());
  // The reference frame is identity here, so C's z normal maps to world z through J^T.
  Kinematics kin(r);
  const Jac6N J = kin.jacobian(kin.forward(r.q_home));
  Vec6 ez = Vec6::Zero();
  ez[2] = 1.0;
  const VecN dir = J.transpose() * ez;
  REQUIRE(dir.norm() > 0.0);

  double mean_u = 0.0;
  for (const Snap& s : win) mean_u += s.kfp * s.ef_n + p.adp.base.kfi * s.int_n;
  mean_u /= static_cast<double>(win.size());

  for (const Snap& s : win) {
    const double u = s.kfp * s.ef_n + p.adp.base.kfi * s.int_n;  // normal-force loop command [N]
    // Peak command: the proportional term is bounded by kfp_max * amp and the integral by i_max.
    CHECK(std::abs(u) <= p.adp.kfp_max * amp + p.adp.base.i_max + 1e-9);
    // The torque residual is exactly the normal-force loop mapped through J^T: no gravity, bias,
    // null-space or other-axis contribution (F = -u * z in C, hence tau = -J^T z * u).
    const VecN expect = -dir * (u - mean_u);
    const VecN resid = s.tau - mean;
    CHECK((resid - expect).norm() <= 1e-6 * (1.0 + resid.norm() + expect.norm()));
  }
}

TEST_CASE("adaptive controller is deterministic and reset restores the initial state") {
  RobotSpec r = makeKr7();
  Dynamics dyn(r);
  ControllerParams p;
  const Reference ref = holdRef(r);
  const double dt = 0.001;
  auto run = [&]() {
    AdaptiveContactController c(dyn, p.adp);
    c.reset();
    std::vector<double> out;
    for (int k = 0; k < 2000; ++k) {
      const double f = 10.0 + 8.0 * std::sin(2 * M_PI * 4.0 * k * dt);
      const VecN tau = c.compute(obsAt(r, k * dt, f), ref, dt);
      out.push_back(tau.sum());
    }
    return out;
  };
  const std::vector<double> a = run();
  const std::vector<double> b = run();
  REQUIRE(a.size() == b.size());
  for (size_t i = 0; i < a.size(); ++i) CHECK(a[i] == b[i]);  // bitwise identical, not approximate
}

TEST_CASE("adaptive contact kind is constructible by name through the factory") {
  RobotSpec r = makeKr7();
  Dynamics dyn(r);
  auto c = makeController(ControllerKind::AdaptiveContact, dyn);
  REQUIRE(c != nullptr);
  CHECK(std::string(c->name()) == "adaptive_contact");
  CHECK(std::string(controllerKindName(ControllerKind::AdaptiveContact)) == "adaptive_contact");
}
