#include "kinetra/kinematics.hpp"

namespace kinetra {

FkResult Kinematics::forward(const VecN& q) const {
  FkResult r;
  Pose T = spec_.base;
  for (int i = 0; i < kDof; ++i) {
    const JointSpec& j = spec_.joints[i];
    T = T * j.parent_to_joint;
    r.axis_w[i] = T.R * j.axis;
    T = T * Pose(rotAxis(j.axis, q[i]), Vec3::Zero());
    r.link[i] = T;
  }
  r.flange = T * spec_.flange_in_link7;
  r.tcp = T * spec_.tcp_in_link7;
  return r;
}

Jac6N Kinematics::jacobian(const VecN& q) const { return jacobian(forward(q)); }

Jac6N Kinematics::jacobian(const FkResult& fk) const {
  Jac6N J;
  const Vec3 pe = fk.tcp.p;
  for (int i = 0; i < kDof; ++i) {
    const Vec3 z = fk.axis_w[i];
    J.block<3, 1>(0, i) = z.cross(pe - fk.link[i].p);
    J.block<3, 1>(3, i) = z;
  }
  return J;
}

Jac6N Kinematics::pointJacobian(const FkResult& fk, int link_index, const Vec3& p_link) const {
  Jac6N J = Jac6N::Zero();
  const Vec3 pw = fk.link[link_index].act(p_link);
  for (int i = 0; i <= link_index; ++i) {
    const Vec3 z = fk.axis_w[i];
    J.block<3, 1>(0, i) = z.cross(pw - fk.link[i].p);
    J.block<3, 1>(3, i) = z;
  }
  return J;
}

Jac6N Kinematics::jacobianDot(const VecN& q, const VecN& qd) const { return jacobianDot(forward(q), qd); }

Jac6N Kinematics::jacobianDot(const FkResult& fk, const VecN& qd) const {
  // Joint angular velocities and origin velocities
  std::array<Vec3, kDof> w, vo;
  Vec3 wp = Vec3::Zero(), vp = Vec3::Zero();
  Vec3 op = spec_.base.p;
  for (int i = 0; i < kDof; ++i) {
    // origin of joint i is fixed in link i-1: v_o = v_{o,i-1} + w_{i-1} x (o_i - o_{i-1})
    const Vec3 oi = fk.link[i].p;
    vo[i] = vp + wp.cross(oi - op);
    w[i] = wp + fk.axis_w[i] * qd[i];
    wp = w[i]; vp = vo[i]; op = oi;
  }
  const Vec3 ve = vp + wp.cross(fk.tcp.p - op);
  Jac6N Jd;
  for (int i = 0; i < kDof; ++i) {
    const Vec3 z = fk.axis_w[i];
    const Vec3 wprev = (i == 0) ? Vec3::Zero() : w[i - 1];
    const Vec3 zd = wprev.cross(z);
    Jd.block<3, 1>(0, i) = zd.cross(fk.tcp.p - fk.link[i].p) + z.cross(ve - vo[i]);
    Jd.block<3, 1>(3, i) = zd;
  }
  return Jd;
}

double Kinematics::manipulability(const VecN& q) const {
  const Jac6N J = jacobian(q);
  const Mat6 A = J * J.transpose();
  return std::sqrt(std::max(0.0, A.determinant()));
}

double Kinematics::minSingularValue(const Jac6N& J) const {
  Eigen::JacobiSVD<Jac6N> svd(J);
  return svd.singularValues().minCoeff();
}

}  // namespace kinetra
