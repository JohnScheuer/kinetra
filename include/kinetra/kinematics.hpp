#pragma once
#include <array>
#include "kinetra/robot_model.hpp"

namespace kinetra {

struct FkResult {
  std::array<Pose, kDof> link;      // link frames in world (after joint rotation)
  std::array<Vec3, kDof> axis_w;    // joint axes in world
  Pose tcp;                         // TCP frame in world
  Pose flange;
};

class Kinematics {
 public:
  explicit Kinematics(const RobotSpec& spec) : spec_(spec) {}
  const RobotSpec& spec() const { return spec_; }

  FkResult forward(const VecN& q) const;
  Pose tcpPose(const VecN& q) const { return forward(q).tcp; }
  // Geometric Jacobian of the TCP, world frame, rows [linear; angular] so that [v; w] = J qd.
  Jac6N jacobian(const VecN& q) const;
  Jac6N jacobian(const FkResult& fk) const;
  // Jacobian of an arbitrary point fixed in link `link_index`
  Jac6N pointJacobian(const FkResult& fk, int link_index, const Vec3& p_link) const;
  // Time derivative of the TCP Jacobian (for task-space acceleration terms), by analytic recursion.
  Jac6N jacobianDot(const VecN& q, const VecN& qd) const;
  // Same, reusing an already-computed FK (callers that need FK for other terms avoid recomputing it).
  Jac6N jacobianDot(const FkResult& fk, const VecN& qd) const;

  double manipulability(const VecN& q) const;  // Yoshikawa sqrt(det(J J^T))
  double minSingularValue(const Jac6N& J) const;

 private:
  RobotSpec spec_;
};

}  // namespace kinetra
