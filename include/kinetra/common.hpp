// KINETRA common types. SI units everywhere: m, rad, s, kg, N, N*m.
// Twist/wrench ordering: [linear; angular]. World frame = z up, base at origin.
#pragma once
#include <Eigen/Dense>
#include <cmath>
#include <cstdint>

namespace kinetra {

constexpr int kDof = 7;
constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.81;

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Mat6 = Eigen::Matrix<double, 6, 6>;
using VecN = Eigen::Matrix<double, kDof, 1>;
using MatN = Eigen::Matrix<double, kDof, kDof>;
using Jac6N = Eigen::Matrix<double, 6, kDof>;
using Quat = Eigen::Quaterniond;

inline bool isFinite(const Eigen::Ref<const Eigen::MatrixXd>& m) { return m.allFinite(); }

// Strongly typed joint-space state (rad, rad/s).
struct JointState {
  VecN q = VecN::Zero();
  VecN qd = VecN::Zero();
};

// Wrench: force [N] and moment [N*m], expressed in a named frame at a named point
// (the frame/point semantics are carried by the producing API, documented per use).
struct Wrench {
  Vec3 f = Vec3::Zero();
  Vec3 n = Vec3::Zero();
  Vec6 vec() const { Vec6 v; v << f, n; return v; }
  static Wrench fromVec(const Vec6& v) { return {v.head<3>(), v.tail<3>()}; }
};

struct Twist {
  Vec3 v = Vec3::Zero();
  Vec3 w = Vec3::Zero();
  Vec6 vec() const { Vec6 x; x << v, w; return x; }
};

}  // namespace kinetra
