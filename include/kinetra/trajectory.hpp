// Trajectory generation and validation.
//  - JointTrajectory: piecewise minimum-jerk (quintic) segments through joint-space waypoints; v and a are zero
//    at each waypoint, so the executed motion stays EXACTLY on the straight joint-space polyline (this is what
//    makes edge-wise collision certification of the planner transfer to execution).
//  - CartesianTrajectory: waypoint interpolation (linear position, slerp orientation, quintic time scaling) or
//    arbitrary analytic path, with velocity/acceleration obtained by symmetric differences.
//  - tracking references: joint-space reference of a Cartesian trajectory by warm-started IK.
#pragma once
#include <functional>
#include <string>
#include <vector>
#include "kinetra/ik.hpp"

namespace kinetra {

struct JointLimits {
  VecN q_min, q_max, qd_max, qdd_max;
  static JointLimits fromSpec(const RobotSpec& s, double vel_scale = 0.6, double acc_scale = 4.0);  // acc: rad/s^2 = acc_scale * qd_max
};

struct JointSample { VecN q, qd, qdd; };

class JointTrajectory {
 public:
  JointTrajectory() = default;
  // Builds segment durations from the limits (with margin factor on the quintic peak velocity/acceleration).
  static JointTrajectory fromPath(const std::vector<VecN>& path, const JointLimits& lim, double margin = 1.05);
  double duration() const { return times_.empty() ? 0.0 : times_.back(); }
  JointSample sample(double t) const;
  const std::vector<VecN>& waypoints() const { return wp_; }
  bool empty() const { return wp_.size() < 2; }
 private:
  std::vector<VecN> wp_;
  std::vector<double> times_;  // cumulative waypoint times
};

struct TrajectoryReport {
  bool ok = true;
  std::string reason;
  double max_vel_ratio = 0, max_acc_ratio = 0;   // peak |qd|/qd_max, |qdd|/qdd_max
  double min_pos_margin = 1e9;                    // [rad] smallest distance to a joint limit
  double max_dq_step = 0, max_dqd_step = 0, max_dqdd_step = 0;  // sample-to-sample jumps (continuity)
};
TrajectoryReport validate(const JointTrajectory& tr, const JointLimits& lim, double dt = 0.001,
                          const std::function<bool(const VecN&)>& in_collision = nullptr);

struct CartesianSample { Pose x; Vec6 v = Vec6::Zero(), a = Vec6::Zero(); };

// Minimum-jerk time scaling s(t) on [0,T]
void minJerk(double tau, double& s, double& sd, double& sdd);  // tau in [0,1]

class CartesianTrajectory {
 public:
  using PathFn = std::function<Pose(double s)>;  // s in [0,1]
  CartesianTrajectory() = default;
  CartesianTrajectory(PathFn f, double duration) : path_(std::move(f)), T_(duration) {}
  // Straight-line / slerp waypoint interpolation, stop at every waypoint, uniform time per metre/rad.
  static CartesianTrajectory fromWaypoints(const std::vector<Pose>& wps, double lin_speed, double ang_speed);
  double duration() const { return T_; }
  CartesianSample sample(double t) const;
 private:
  Pose poseAt(double t) const;
  PathFn path_;
  double T_ = 0;
  bool linear_time_ = false;  // path function already embeds its own time scaling
};

// Tracking reference table at fixed rate: joint references consistent with a Cartesian trajectory.
struct ReferenceTable {
  double dt = 0.001;
  std::vector<JointSample> joint;
  std::vector<CartesianSample> cart;
  bool ok = true;
  std::string failure;
  JointSample jointAt(double t) const;
  CartesianSample cartAt(double t) const;
  double duration() const { return joint.empty() ? 0 : (joint.size() - 1) * dt; }
};
ReferenceTable buildReferenceTable(const CartesianTrajectory& tr, const Kinematics& kin, const VecN& q_start,
                                   const VecN& q_posture, double dt = 0.001);

}  // namespace kinetra
