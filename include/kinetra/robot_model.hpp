// Original 7-DoF serial manipulator "KR7" (SRS-type: spherical shoulder, revolute elbow, spherical wrist).
// One-dimensional self-motion manifold (elbow swivel) for a 6-D end-effector task => genuine redundancy.
// Joint i frame: origin at joint, axis = +z (odd joints, rolls) or +y (even joints, pitches) of the frame.
// Zero configuration: arm stretched straight up. Positive pitch tilts distal links toward +x.
#pragma once
#include <array>
#include <string>
#include <vector>
#include "kinetra/se3.hpp"

namespace kinetra {

struct Capsule {  // link-frame capsule (also used for collision checking and MJCF generation)
  Vec3 a = Vec3::Zero(), b = Vec3::Zero();
  double radius = 0.05;
};

enum class ToolType { Stylus, Peg };

struct ToolSpec {
  ToolType type = ToolType::Stylus;
  double tip_radius = 0.004;              // stylus sphere radius [m]
  Vec3 peg_half = Vec3(0.01, 0.01, 0.025);  // peg half sizes [m]
  double mass = 0.30;                     // total mass distal to F/T sensor [kg]
  double ft_to_tcp = 0.12;                // distance flange -> TCP along flange z [m]
};

struct JointSpec {
  std::string name;
  Vec3 axis = Vec3::UnitZ();       // in joint frame
  Pose parent_to_joint;            // fixed transform parent link frame -> joint frame (at q=0)
  double q_min = -kPi, q_max = kPi;  // [rad]
  double qd_max = 2.0;             // [rad/s]
  double tau_max = 100.0;          // [N m]
  double damping = 1.0;            // plant viscous friction [N m s/rad]
  double frictionloss = 0.3;       // plant Coulomb friction [N m]
  double armature = 0.1;           // reflected rotor inertia [kg m^2] (known to model)
  // Link rigidly attached to this joint (principal axes aligned with link frame)
  double mass = 1.0;
  Vec3 com = Vec3::Zero();
  Vec3 inertia = Vec3(0.01, 0.01, 0.01);  // diagonal about COM [kg m^2]
  std::vector<Capsule> capsules;
};

struct RobotSpec {
  std::array<JointSpec, kDof> joints;
  Pose flange_in_link7;   // flange frame in link-7 frame
  Pose tcp_in_link7;      // TCP frame in link-7 frame (z along tool axis)
  ToolSpec tool;
  Pose base = Pose::identity();
  VecN q_home;
  // Link 7 without the tool (the native model merges the tool into joints[6]; MJCF keeps it separate)
  double link7_bare_mass = 0;
  Vec3 link7_bare_com = Vec3::Zero(), link7_bare_inertia = Vec3::Zero();

  VecN qMin() const { VecN v; for (int i = 0; i < kDof; ++i) v[i] = joints[i].q_min; return v; }
  VecN qMax() const { VecN v; for (int i = 0; i < kDof; ++i) v[i] = joints[i].q_max; return v; }
  VecN qdMax() const { VecN v; for (int i = 0; i < kDof; ++i) v[i] = joints[i].qd_max; return v; }
  VecN tauMax() const { VecN v; for (int i = 0; i < kDof; ++i) v[i] = joints[i].tau_max; return v; }
  double maxReach() const;
};

// Builds the default KR7 with the given tool. Tool inertia is merged into link 7 for the native model.
RobotSpec makeKr7(const ToolSpec& tool = ToolSpec());

// Inertia of a solid cylinder along z about its COM.
Vec3 cylinderInertia(double m, double r, double len);

}  // namespace kinetra
