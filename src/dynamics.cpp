#include "kinetra/dynamics.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>

namespace kinetra {

VecN Dynamics::inverseDynamics(const VecN& q, const VecN& qd, const VecN& qdd, const Wrench* ext,
                               bool gravity) const {
  return inverseDynamicsFk(kin_.forward(q), qd, qdd, ext, gravity);
}

// RNEA on a precomputed FK: massMatrix() calls this kDof times for one q, so the
// forward kinematics is computed once per mass matrix instead of once per column.
VecN Dynamics::inverseDynamicsFk(const FkResult& fk, const VecN& qd, const VecN& qdd, const Wrench* ext,
                                 bool gravity) const {
  std::array<Vec3, kDof> w, al, Fc, Nc, c;
  Vec3 wp = Vec3::Zero(), alp = Vec3::Zero();
  Vec3 ao = gravity ? Vec3(0, 0, kGravity) : Vec3::Zero();  // base accel = -g
  Vec3 op = spec_.base.p;
  for (int i = 0; i < kDof; ++i) {
    const Vec3 oi = fk.link[i].p;
    const Vec3 r = oi - op;
    ao = ao + alp.cross(r) + wp.cross(wp.cross(r));
    const Vec3 z = fk.axis_w[i];
    w[i] = wp + z * qd[i];
    al[i] = alp + z * qdd[i] + wp.cross(z * qd[i]);
    const JointSpec& j = spec_.joints[i];
    const Vec3 rc = fk.link[i].R * j.com;
    c[i] = oi + rc;
    const Vec3 ac = ao + al[i].cross(rc) + w[i].cross(w[i].cross(rc));
    Fc[i] = j.mass * ac;
    const Mat3 Iw = fk.link[i].R * j.inertia.asDiagonal() * fk.link[i].R.transpose();
    Nc[i] = Iw * al[i] + w[i].cross(Iw * w[i]);
    wp = w[i]; alp = al[i]; op = oi;
  }
  VecN tau;
  Vec3 f = Vec3::Zero(), n = Vec3::Zero();
  for (int i = kDof - 1; i >= 0; --i) {
    const Vec3 oi = fk.link[i].p;
    const Vec3 on = (i == kDof - 1) ? oi : fk.link[i + 1].p;
    const Vec3 fi = Fc[i] + f;
    const Vec3 ni = Nc[i] + (c[i] - oi).cross(Fc[i]) + n + (on - oi).cross(f);
    tau[i] = fk.axis_w[i].dot(ni) + spec_.joints[i].armature * qdd[i];
    f = fi; n = ni;
  }
  if (ext) tau -= kin_.jacobian(fk).transpose() * ext->vec();
  return tau;
}

VecN Dynamics::bias(const FkResult& fk, const VecN& qd) const {
  return inverseDynamicsFk(fk, qd, VecN::Zero(), nullptr, true);
}

MatN Dynamics::massMatrix(const VecN& q) const {
  const FkResult fk = kin_.forward(q);
  MatN M;
  for (int i = 0; i < kDof; ++i) {
    VecN e = VecN::Zero();
    e[i] = 1.0;
    M.col(i) = inverseDynamicsFk(fk, VecN::Zero(), e, nullptr, false);
  }
  return 0.5 * (M + M.transpose());
}

VecN Dynamics::forwardDynamics(const VecN& q, const VecN& qd, const VecN& tau, const Wrench* ext) const {
  if (!q.allFinite() || !qd.allFinite() || !tau.allFinite()) return VecN::Constant(std::numeric_limits<double>::quiet_NaN());
  VecN rhs = tau - inverseDynamics(q, qd, VecN::Zero(), ext);
  if (!rhs.allFinite()) return VecN::Constant(std::numeric_limits<double>::quiet_NaN());
  const MatN M = massMatrix(q);
  if (!M.allFinite()) return VecN::Constant(std::numeric_limits<double>::quiet_NaN());
  Eigen::LDLT<MatN> ldlt(M);
  if (ldlt.info() != Eigen::Success) return VecN::Constant(std::numeric_limits<double>::quiet_NaN());
  const auto& d = ldlt.vectorD();
  for (int i = 0; i < d.size(); ++i) if (!std::isfinite(d[i]) || d[i] <= 0.0) return VecN::Constant(std::numeric_limits<double>::quiet_NaN());
  const VecN a = ldlt.solve(rhs);
  if (!a.allFinite()) return VecN::Constant(std::numeric_limits<double>::quiet_NaN());
  return a;
}

double Dynamics::potentialEnergy(const VecN& q) const {
  const FkResult fk = kin_.forward(q);
  double U = 0;
  for (int i = 0; i < kDof; ++i) U += spec_.joints[i].mass * kGravity * fk.link[i].act(spec_.joints[i].com).z();
  return U;
}

}  // namespace kinetra
