#include <doctest.h>
#include <mujoco/mujoco.h>
#include <random>
#include "kinetra/dynamics.hpp"
#include "kinetra/sim.hpp"

using namespace kinetra;

static VecN randomQ(std::mt19937& g, const RobotSpec& r, double frac = 0.8) {
  std::uniform_real_distribution<double> u(-1, 1);
  VecN q;
  for (int i = 0; i < kDof; ++i) {
    const double mid = 0.5 * (r.joints[i].q_min + r.joints[i].q_max), h = 0.5 * (r.joints[i].q_max - r.joints[i].q_min);
    q[i] = mid + frac * h * u(g);
  }
  return q;
}

TEST_CASE("native FK matches MuJoCo") {
  RobotSpec r = makeKr7();
  Simulator sim(r, sceneEmpty(), PhysicsParams());
  Kinematics kin(r);
  std::mt19937 g(1);
  double worst = 0, worstR = 0;
  for (int k = 0; k < 50; ++k) {
    const VecN q = randomQ(g, r);
    sim.setState(q, VecN::Zero());
    const Pose a = kin.tcpPose(q), b = sim.groundTruth().tcp;
    worst = std::max(worst, (a.p - b.p).norm());
    worstR = std::max(worstR, orientationError(a.R, b.R).norm());
  }
  MESSAGE("FK max pos err " << worst << " m, rot err " << worstR << " rad");
  CHECK(worst < 1e-9);
  CHECK(worstR < 1e-9);
}

TEST_CASE("native mass matrix and bias match MuJoCo") {
  RobotSpec r = makeKr7();
  Simulator sim(r, sceneEmpty(), PhysicsParams());
  Dynamics dyn(r);
  mjModel* m = sim.rawModel();
  mjData* d = sim.rawData();
  std::mt19937 g(2);
  double worstM = 0, worstB = 0;
  for (int k = 0; k < 30; ++k) {
    const VecN q = randomQ(g, r);
    std::uniform_real_distribution<double> u(-1, 1);
    VecN qd;
    for (int i = 0; i < kDof; ++i) qd[i] = u(g);
    sim.setState(q, qd);
    std::vector<mjtNum> Mf(m->nv * m->nv);
    mj_fullM(m, d, Mf.data());
    MatN Mm;
    for (int i = 0; i < kDof; ++i) for (int j = 0; j < kDof; ++j) Mm(i, j) = Mf[i * m->nv + j];
    worstM = std::max(worstM, (Mm - dyn.massMatrix(q)).norm() / Mm.norm());
    // MuJoCo qfrc_bias = C qd + g (no damping/friction)
    VecN bm;
    for (int i = 0; i < kDof; ++i) bm[i] = d->qfrc_bias[i];
    worstB = std::max(worstB, (bm - dyn.bias(q, qd)).norm() / bm.norm());
  }
  MESSAGE("mass matrix rel err " << worstM << ", bias rel err " << worstB);
  CHECK(worstM < 1e-9);
  CHECK(worstB < 1e-9);
}
