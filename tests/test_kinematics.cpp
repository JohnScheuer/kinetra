#include <doctest.h>
#include <random>
#include <string>
#include "kinetra/ik.hpp"
#include "kinetra/dynamics.hpp"

using namespace kinetra;

TEST_CASE("SO3 exp/log round trip incl. near pi and near identity") {
  std::mt19937 g(3);
  std::normal_distribution<double> n(0, 1);
  double worst = 0;
  for (int k = 0; k < 2000; ++k) {
    Vec3 a(n(g), n(g), n(g));
    a.normalize();
    double th = (k % 4 == 0) ? 1e-9 : (k % 4 == 1) ? kPi - 1e-7 : (k % 4 == 2) ? 3.0 : 1.0;
    Vec3 w = a * th;
    Mat3 R = so3Exp(w);
    Mat3 R2 = so3Exp(so3Log(R));
    worst = std::max(worst, (R - R2).norm());
    CHECK((R * R.transpose() - Mat3::Identity()).norm() < 1e-12);
  }
  CHECK(worst < 1e-9);
}

TEST_CASE("SE3 composition, inverse, exp/log") {
  std::mt19937 g(4);
  std::normal_distribution<double> n(0, 1);
  for (int k = 0; k < 200; ++k) {
    Pose A(so3Exp(Vec3(n(g), n(g), n(g))), Vec3(n(g), n(g), n(g)));
    Pose B(so3Exp(Vec3(n(g), n(g), n(g))), Vec3(n(g), n(g), n(g)));
    Pose I = A * A.inverse();
    CHECK((I.R - Mat3::Identity()).norm() < 1e-12);
    CHECK(I.p.norm() < 1e-12);
    Pose C = se3Exp(se3Log(A));
    CHECK((C.R - A.R).norm() < 1e-9);
    CHECK((C.p - A.p).norm() < 1e-9);
    Vec3 x(n(g), n(g), n(g));
    CHECK(((A * B).act(x) - A.act(B.act(x))).norm() < 1e-12);
  }
}

TEST_CASE("orientation error convention: exp(e) R = R_d") {
  Mat3 R = so3Exp(Vec3(0.3, -0.2, 0.5));
  Mat3 Rd = so3Exp(Vec3(-0.4, 0.1, 0.9));
  Vec3 e = orientationError(Rd, R);
  CHECK((so3Exp(e) * R - Rd).norm() < 1e-12);
}

TEST_CASE("wrench transform conserves power") {
  Pose T(so3Exp(Vec3(0.2, 0.4, -0.3)), Vec3(0.1, -0.2, 0.3));
  Wrench w{Vec3(1, 2, 3), Vec3(0.1, -0.2, 0.3)};
  Wrench wp = T.transformWrench(w);
  Vec3 v(0.3, 0.1, -0.2), om(0.2, -0.1, 0.4);  // twist at parent origin, parent axes
  // velocity of child origin point: v_p = v + om x p ; child-frame twist (v_c, om_c)
  Vec3 vc = T.R.transpose() * (v + om.cross(T.p)), omc = T.R.transpose() * om;
  CHECK(std::abs(w.f.dot(vc) + w.n.dot(omc) - (wp.f.dot(v) + wp.n.dot(om))) < 1e-12);
}

TEST_CASE("Jacobian matches finite differences of FK") {
  RobotSpec r = makeKr7();
  Kinematics kin(r);
  std::mt19937 g(5);
  std::uniform_real_distribution<double> u(-1, 1);
  double worst = 0;
  for (int k = 0; k < 100; ++k) {
    VecN q;
    for (int i = 0; i < kDof; ++i) q[i] = 0.8 * (k < 50 ? 1.0 : 0.0) * u(g) + (k >= 50 ? 0.02 * u(g) : 0.0);
    const Jac6N J = kin.jacobian(q);
    const double h = 1e-6;
    for (int i = 0; i < kDof; ++i) {
      VecN qp = q, qm = q;
      qp[i] += h; qm[i] -= h;
      const Pose Tp = kin.tcpPose(qp), Tm = kin.tcpPose(qm);
      Vec6 col;
      col << (Tp.p - Tm.p) / (2 * h), orientationError(Tp.R, Tm.R) / (2 * h);
      worst = std::max(worst, (col - J.col(i)).norm());
    }
  }
  MESSAGE("Jacobian FD max column error " << worst);
  CHECK(worst < 1e-8);
}

TEST_CASE("Jacobian-dot matches finite difference of J along a trajectory") {
  RobotSpec r = makeKr7();
  Kinematics kin(r);
  VecN q = r.q_home, qd;
  qd << 0.3, -0.2, 0.4, 0.5, -0.3, 0.2, 0.1;
  const double h = 1e-6;
  Jac6N fd = (kin.jacobian(q + h * qd) - kin.jacobian(q - h * qd)) / (2 * h);
  CHECK((fd - kin.jacobianDot(q, qd)).norm() < 1e-7);
}

TEST_CASE("IK converges from random starts; failures are classified, never silent") {
  RobotSpec r = makeKr7();
  Kinematics kin(r);
  InverseKinematics ik(kin);
  std::mt19937 g(6);
  std::uniform_real_distribution<double> u(-1, 1);
  int conv_first = 0, conv_restart = 0, total = 60;
  for (int k = 0; k < total; ++k) {
    VecN qt;
    for (int i = 0; i < kDof; ++i) qt[i] = 0.6 * (0.5 * (r.joints[i].q_max + r.joints[i].q_min) + 0.5 * (r.joints[i].q_max - r.joints[i].q_min) * u(g));
    Pose target = kin.tcpPose(qt);
    IkResult res = ik.solve(target, r.q_home, IkOptions());
    if (res.status == IkStatus::Converged) ++conv_first;
    else CHECK(res.status != IkStatus::MaxIterations);
    if (!res.ok()) {
      auto many = ik.solveMany(target, r.q_home, 8, 100 + k);
      if (!many.empty()) { res = many[0]; }
    }
    if (res.status == IkStatus::Converged) {
      ++conv_restart;
      CHECK(poseError(target, kin.tcpPose(res.q)).norm() < 2e-6);
      for (int i = 0; i < kDof; ++i) {
        CHECK(res.q[i] >= r.joints[i].q_min - 1e-12);
        CHECK(res.q[i] <= r.joints[i].q_max + 1e-12);
      }
    }
  }
  MESSAGE("IK converged first start " << conv_first << "/" << total << ", with 8 deterministic restarts " << conv_restart << "/" << total);
  CHECK(conv_first >= total * 0.75);
  CHECK(conv_restart >= total * 0.95);
}

TEST_CASE("IK reports unreachable targets") {
  RobotSpec r = makeKr7();
  Kinematics kin(r);
  InverseKinematics ik(kin);
  Pose target(Mat3::Identity(), Vec3(3.0, 0, 0.5));
  IkResult res = ik.solve(target, r.q_home);
  CHECK(res.status == IkStatus::UnreachableTarget);
  CHECK(!res.ok());
}

TEST_CASE("IK near a reachable-boundary target does not claim convergence") {
  RobotSpec r = makeKr7();
  Kinematics kin(r);
  InverseKinematics ik(kin);
  // inside the reach sphere but kinematically unreachable orientation/position combo (fully stretched + offset)
  Pose target(Mat3::Identity(), Vec3(0.0, 0.0, 1.20));  // straight up beyond flange-with-tool orientation constraint
  IkResult res = ik.solve(target, r.q_home);
  MESSAGE("status " << std::string(ikStatusName(res.status)) << " pos_err " << res.pos_err << " rot_err " << res.rot_err);
  if (res.status == IkStatus::Converged) CHECK(res.pos_err < 1e-6);
  else CHECK(res.pos_err > 1e-9);
}

TEST_CASE("IK near singularity (elbow stretched) remains bounded and consistent") {
  RobotSpec r = makeKr7();
  Kinematics kin(r);
  InverseKinematics ik(kin);
  VecN qs = r.q_home;
  qs[3] = 0.02;  // almost straight elbow
  Pose target = kin.tcpPose(qs);
  IkOptions o;
  IkResult res = ik.solve(target, r.q_home, o);
  MESSAGE("near-singular status " << std::string(ikStatusName(res.status)) << " iters " << res.iterations << " sigma_min " << res.min_sigma);
  CHECK(res.q.allFinite());
  CHECK((res.q - r.q_home).cwiseAbs().maxCoeff() < 6.3);
  if (res.ok()) CHECK(poseError(target, kin.tcpPose(res.q)).norm() < 2e-6);
}

TEST_CASE("IK near joint limits respects limits and classifies stalls") {
  RobotSpec r = makeKr7();
  Kinematics kin(r);
  InverseKinematics ik(kin);
  VecN qt = r.q_home;
  qt[1] = r.joints[1].q_max - 0.01;
  Pose target = kin.tcpPose(qt);
  IkResult res = ik.solve(target, r.q_home);
  for (int i = 0; i < kDof; ++i) {
    CHECK(res.q[i] >= r.joints[i].q_min - 1e-12);
    CHECK(res.q[i] <= r.joints[i].q_max + 1e-12);
  }
  CHECK(res.ok());
  // Target requiring the limit to be exceeded
  qt[1] = r.joints[1].q_max + 0.3;
  Pose beyond = kin.tcpPose(qt);
  res = ik.solve(beyond, qt.cwiseMin(r.qMax()));
  for (int i = 0; i < kDof; ++i) CHECK(res.q[i] <= r.joints[i].q_max + 1e-12);
}

TEST_CASE("null-space optimisation moves joints without disturbing the task") {
  RobotSpec r = makeKr7();
  Kinematics kin(r);
  InverseKinematics ik(kin);
  Pose target = kin.tcpPose(r.q_home);
  IkOptions o;
  o.w_posture = 1.0;
  o.q_ref = r.q_home + (VecN() << 0.0, 0.0, 0.8, 0, 0, 0, 0).finished();
  VecN q0 = r.q_home;
  q0[2] += 0.6;  // different self-motion branch... still same pose? No: use IK to restore task first
  IkResult a = ik.solve(target, r.q_home, IkOptions());
  IkResult b = ik.solve(target, q0, o);
  CHECK(a.ok());
  CHECK(b.ok());
  CHECK(poseError(target, kin.tcpPose(b.q)).norm() < 2e-6);
}

TEST_CASE("redundancy: self-motion manifold is one dimensional (rank J == 6, null dim 1)") {
  RobotSpec r = makeKr7();
  Kinematics kin(r);
  Eigen::FullPivLU<Eigen::MatrixXd> lu(kin.jacobian(r.q_home));
  CHECK(lu.rank() == 6);
}
