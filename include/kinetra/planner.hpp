// Deterministic collision-aware joint-space planner for the redundant 7-DoF manipulator.
// Collision model: link capsules from RobotSpec against world boxes and spheres (discrete
// implementation; no self-collision, no continuous swept-volume guarantee). Planning uses
// RRT-Connect with a fixed seed followed by deterministic shortcutting and trajectory validation.
#pragma once
#include <string>
#include <vector>
#include "kinetra/scene.hpp"
#include "kinetra/trajectory.hpp"

namespace kinetra {

class CollisionChecker {
 public:
  CollisionChecker(const RobotSpec& robot, const SceneSpec& scene, double tool_radius = 0.010);
  // Smallest surface clearance over robot capsules and tool sphere [m]. Negative means overlap.
  double clearance(const VecN& q, std::string* culprit = nullptr) const;
  bool colliding(const VecN& q, double margin = 0.0) const { return clearance(q) < margin; }
  const RobotSpec& robot() const { return robot_; }
  const SceneSpec& scene() const { return scene_; }

 private:
  RobotSpec robot_;
  SceneSpec scene_;
  Kinematics kin_;
  double tool_radius_ = 0.010;
};

struct PlannerConfig {
  double step_size = 0.08;             // [rad] RRT extension step
  double edge_resolution = 0.02;       // [rad] maximum joint step between collision checks
  int max_iterations = 4000;
  uint64_t seed = 1;
  double safety_margin = 0.008;        // [m] required clearance from obstacles
  double goal_bias = 0.10;
  int shortcut_iterations = 200;
};

struct PathMetrics {
  bool valid = false;
  double min_clearance = 0.0;          // [m]
  double tcp_path_length = 0.0;        // [m]
  double joint_path_length = 0.0;      // [rad]
  double smoothness_rms_accel = 0.0;   // RMS joint acceleration along trajectory [rad/s^2]
  double min_manipulability = 0.0;
  double min_joint_margin = 0.0;       // [rad]
  double max_vel_ratio = 0.0;
  double max_acc_ratio = 0.0;
  double duration = 0.0;               // [s]
};

struct PlanResult {
  bool success = false;
  std::string reason;
  std::vector<VecN> path;              // simplified joint waypoints (start ... goal)
  int iterations = 0;
  int nodes = 0;
  double planning_ms = 0.0;
  PathMetrics metrics;
};

class Planner {
 public:
  Planner(const RobotSpec& robot, const SceneSpec& scene, const PlannerConfig& cfg = PlannerConfig());
  PlanResult plan(const VecN& q_start, const VecN& q_goal, const JointLimits& limits) const;
  bool segmentFree(const VecN& a, const VecN& b) const;
  PathMetrics evaluate(const std::vector<VecN>& path, const JointLimits& limits) const;
  const CollisionChecker& collision() const { return collision_; }

 private:
  CollisionChecker collision_;
  Kinematics kin_;
  PlannerConfig cfg_;
};

}  // namespace kinetra
