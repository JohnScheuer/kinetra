// Native rigid-body dynamics (world-frame recursive Newton-Euler). Independent of MuJoCo; MuJoCo is the
// validation reference (see tests). Rotor armature is included as a diagonal inertia term.
// Plant friction/damping are deliberately NOT modelled here (unmodelled disturbance for controllers).
#pragma once
#include "kinetra/kinematics.hpp"

namespace kinetra {

class Dynamics {
 public:
  explicit Dynamics(const RobotSpec& spec) : kin_(spec), spec_(spec) {}
  const Kinematics& kinematics() const { return kin_; }

  // tau = RNEA(q, qd, qdd) with gravity (z-down). If `ext` is given (wrench exerted ON the robot by the
  // environment, world frame, about the TCP origin) the returned torque is the joint torque the actuators
  // must supply: tau = RNEA - J^T w_ext.
  VecN inverseDynamics(const VecN& q, const VecN& qd, const VecN& qdd, const Wrench* ext = nullptr,
                       bool gravity = true) const;
  MatN massMatrix(const VecN& q) const;
  VecN gravity(const VecN& q) const { return inverseDynamics(q, VecN::Zero(), VecN::Zero()); }
  // Coriolis + centrifugal vector C(q,qd) qd
  VecN coriolis(const VecN& q, const VecN& qd) const {
    return inverseDynamics(q, qd, VecN::Zero()) - gravity(q);
  }
  VecN bias(const VecN& q, const VecN& qd) const { return inverseDynamics(q, qd, VecN::Zero()); }
  // Same bias for a caller that already has FK(q) (avoids a redundant forward kinematics pass).
  VecN bias(const FkResult& fk, const VecN& qd) const;
  // qdd = M^-1 (tau + J^T w_ext - bias)
  VecN forwardDynamics(const VecN& q, const VecN& qd, const VecN& tau, const Wrench* ext = nullptr) const;
  // Joint torques equivalent to a TCP wrench (world frame, about TCP): tau = J^T w
  VecN wrenchToTorque(const VecN& q, const Wrench& w) const { return kin_.jacobian(q).transpose() * w.vec(); }
  double kineticEnergy(const VecN& q, const VecN& qd) const { return 0.5 * qd.dot(massMatrix(q) * qd); }
  double potentialEnergy(const VecN& q) const;

 private:
  VecN inverseDynamicsFk(const FkResult& fk, const VecN& qd, const VecN& qdd, const Wrench* ext,
                         bool gravity) const;
  Kinematics kin_;
  RobotSpec spec_;
};

}  // namespace kinetra
