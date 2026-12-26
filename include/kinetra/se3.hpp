// SO(3)/SE(3) primitives implemented natively (no Eigen::AngleAxis in the numerics path).
#pragma once
#include "kinetra/common.hpp"

namespace kinetra {

inline Mat3 hat(const Vec3& w) {
  Mat3 m;
  m << 0, -w.z(), w.y(), w.z(), 0, -w.x(), -w.y(), w.x(), 0;
  return m;
}
inline Vec3 vee(const Mat3& m) { return Vec3(m(2, 1) - m(1, 2), m(0, 2) - m(2, 0), m(1, 0) - m(0, 1)) * 0.5; }

// Rodrigues exponential map so(3)->SO(3).
inline Mat3 so3Exp(const Vec3& w) {
  const double th2 = w.squaredNorm();
  const Mat3 W = hat(w);
  double a, b;
  if (th2 < 1e-8) {
    a = 1.0 - th2 / 6.0 + th2 * th2 / 120.0;
    b = 0.5 - th2 / 24.0 + th2 * th2 / 720.0;
  } else {
    const double th = std::sqrt(th2);
    a = std::sin(th) / th;
    b = (1.0 - std::cos(th)) / th2;
  }
  return Mat3::Identity() + a * W + b * W * W;
}

// Logarithm SO(3)->so(3); returns rotation vector with angle in [0, pi]. Robust near pi.
inline Vec3 so3Log(const Mat3& R) {
  const double c = std::max(-1.0, std::min(1.0, 0.5 * (R.trace() - 1.0)));
  const Vec3 v = vee(R);  // sin(theta) * axis
  const double s = v.norm();
  if (c > 1.0 - 1e-10) {
    // small angle: theta/sin(theta) ~ 1 + th^2/6
    const double th2 = 2.0 * (1.0 - c);
    return v * (1.0 + th2 / 6.0);
  }
  const double th = std::atan2(s, c);
  if (kPi - th < 1e-5) {
    // near pi: recover axis from symmetric part (R + I)/2 = a a^T (1 - c) ... use largest diagonal column
    Mat3 B = 0.25 * (R + R.transpose()) + 0.5 * Mat3::Identity();
    int k = 0;
    B.diagonal().maxCoeff(&k);
    Vec3 axis = B.col(k) / std::sqrt(std::max(B(k, k), 1e-300));
    axis.normalize();
    if (axis.dot(v) < 0) axis = -axis;
    return axis * th;
  }
  return v * (th / s);
}

inline Mat3 rotX(double a) { Mat3 R; double c = std::cos(a), s = std::sin(a); R << 1, 0, 0, 0, c, -s, 0, s, c; return R; }
inline Mat3 rotY(double a) { Mat3 R; double c = std::cos(a), s = std::sin(a); R << c, 0, s, 0, 1, 0, -s, 0, c; return R; }
inline Mat3 rotZ(double a) { Mat3 R; double c = std::cos(a), s = std::sin(a); R << c, -s, 0, s, c, 0, 0, 0, 1; return R; }

// Rotation about unit axis (in the frame where axis is expressed).
inline Mat3 rotAxis(const Vec3& axis, double a) { return so3Exp(axis * a); }

inline Mat3 orthonormalize(const Mat3& R) {
  Eigen::JacobiSVD<Mat3> svd(R, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Mat3 U = svd.matrixU(), V = svd.matrixV();
  Mat3 Q = U * V.transpose();
  if (Q.determinant() < 0) { U.col(2) *= -1; Q = U * V.transpose(); }
  return Q;
}

// Rigid transform T = [R p; 0 1]; maps coordinates in child frame to parent frame.
struct Pose {
  Mat3 R = Mat3::Identity();
  Vec3 p = Vec3::Zero();

  Pose() = default;
  Pose(const Mat3& R_, const Vec3& p_) : R(R_), p(p_) {}
  static Pose identity() { return Pose(); }
  static Pose fromQuat(const Quat& q, const Vec3& p) { return Pose(q.normalized().toRotationMatrix(), p); }

  Pose operator*(const Pose& o) const { return Pose(R * o.R, R * o.p + p); }
  Pose inverse() const { return Pose(R.transpose(), -R.transpose() * p); }
  Vec3 act(const Vec3& x) const { return R * x + p; }
  Vec3 rotate(const Vec3& x) const { return R * x; }
  Quat quat() const { return Quat(R).normalized(); }

  // Wrench (f, n) measured about the origin of this frame (child) and expressed in child axes,
  // returned as the equivalent wrench about the parent origin expressed in parent axes.
  Wrench transformWrench(const Wrench& w) const {
    Wrench o;
    o.f = R * w.f;
    o.n = R * w.n + p.cross(o.f);
    return o;
  }
};

// Orientation error: rotation vector e (world frame) such that exp(e) * R = R_d.
inline Vec3 orientationError(const Mat3& R_d, const Mat3& R) { return so3Log(R_d * R.transpose()); }

// 6D pose error [position error; orientation error] in world frame, desired minus actual.
inline Vec6 poseError(const Pose& desired, const Pose& actual) {
  Vec6 e;
  e << desired.p - actual.p, orientationError(desired.R, actual.R);
  return e;
}

// SE(3) logarithm giving the body-frame twist (v, w) with T = exp([v w]). Used for interpolation.
inline Vec6 se3Log(const Pose& T) {
  const Vec3 w = so3Log(T.R);
  const double th = w.norm();
  Mat3 Vinv;
  if (th < 1e-8) {
    Vinv = Mat3::Identity() - 0.5 * hat(w);
  } else {
    const double half = 0.5 * th;
    const double k = (1.0 - half * std::cos(half) / std::sin(half)) / (th * th);
    Vinv = Mat3::Identity() - 0.5 * hat(w) + k * hat(w) * hat(w);
  }
  Vec6 x;
  x << Vinv * T.p, w;
  return x;
}

inline Pose se3Exp(const Vec6& x) {
  const Vec3 v = x.head<3>(), w = x.tail<3>();
  const double th2 = w.squaredNorm();
  Mat3 V;
  if (th2 < 1e-8) {
    V = Mat3::Identity() + 0.5 * hat(w);
  } else {
    const double th = std::sqrt(th2);
    V = Mat3::Identity() + (1 - std::cos(th)) / th2 * hat(w) + (th - std::sin(th)) / (th2 * th) * hat(w) * hat(w);
  }
  return Pose(so3Exp(w), V * v);
}

// Geodesic interpolation between poses, s in [0,1]; position linear, orientation slerp.
inline Pose interpolate(const Pose& a, const Pose& b, double s) {
  const Vec3 w = so3Log(a.R.transpose() * b.R);
  return Pose(a.R * so3Exp(w * s), a.p + (b.p - a.p) * s);
}

}  // namespace kinetra
