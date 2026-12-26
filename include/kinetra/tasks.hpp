// Task definitions for the experiments. A Task only sees TaskContext (encoders, native FK, estimated
// contact wrench); it never sees simulator ground truth.
#pragma once
#include "kinetra/episode.hpp"
#include "kinetra/trajectory.hpp"

namespace kinetra {

// Track a precomputed reference table (Cartesian + consistent joint references), then hold.
class TrackingTask : public Task {
 public:
  TrackingTask(ReferenceTable table, VecN q_null, double settle = 0.3)
      : tab_(std::move(table)), q_null_(q_null), settle_(settle) {}
  void begin(const TaskContext&) override {}
  Reference update(const TaskContext& c) override;
  TaskStatus status() const override { return done_ ? TaskStatus::Succeeded : TaskStatus::Running; }
  Phase phase() const override { return done_ ? Phase::Done : Phase::Track; }
 private:
  ReferenceTable tab_;
  VecN q_null_;
  double settle_;
  bool done_ = false;
};

// Execute a validated joint trajectory (Experiment D). Cartesian reference derived from the joint reference.
class JointTrajectoryTask : public Task {
 public:
  JointTrajectoryTask(JointTrajectory tr, double settle = 0.4) : tr_(std::move(tr)), settle_(settle) {}
  void begin(const TaskContext&) override {}
  Reference update(const TaskContext& c) override;
  TaskStatus status() const override { return done_ ? TaskStatus::Succeeded : TaskStatus::Running; }
  Phase phase() const override { return done_ ? Phase::Done : Phase::Track; }
 private:
  JointTrajectory tr_;
  double settle_;
  bool done_ = false;
};

// Cartesian straight-line + slerp move helper (minimum-jerk time scaling)
struct PoseMove {
  Pose a, b;
  double T = 1.0;
  void sample(double t, Pose& x, Vec6& v, Vec6& acc) const;
};

struct SurfaceTaskConfig {
  double tilt_deg = 0.0;
  double f_des = 10.0;               // desired normal contact force [N]
  double circle_radius = 0.07;       // tangential path [m]
  double laps = 1.0;
  double tangential_speed = 0.04;    // [m/s]
  double approach_clearance = 0.05;  // start height above the surface [m]
  double descend_speed = 0.02;       // [m/s]
  double retreat_speed = 0.06;
  double hold_time = 0.5;
  bool force_control = true;         // false: open-loop 'impedance with offset' baseline
  double impedance_kz = 21400.0;     // used for open-loop offset f/K when force_control == false (measured TCP contact stiffness)
  ContactSmConfig sm;
  VecN q_null = makeKr7().q_home;
};

class SurfaceTask : public Task {
 public:
  explicit SurfaceTask(const SurfaceTaskConfig& cfg);
  void begin(const TaskContext& c) override;
  Reference update(const TaskContext& c) override;
  TaskStatus status() const override { return status_; }
  std::string failureReason() const override { return reason_; }
  TaskFailure failureCause() const override { return cause_; }
  Phase phase() const override { return phase_; }
  ContactState contactState() const override { return sm_.output().state; }
  Vec3 contactNormal() const override { return n_; }
  double desiredNormalForce() const override { return f_cmd_; }
  const ContactStateMachine& sm() const { return sm_; }
  double trackingStartTime() const { return t_track_start_; }
  double pathProgress() const { return s_ / path_len_; }
 private:
  SurfaceTaskConfig cfg_;
  ContactStateMachine sm_;
  Pose F_;             // surface frame
  Vec3 n_ = Vec3::UnitZ();
  Mat3 R_tool_;
  Pose start_;
  PoseMove reposition_;
  Phase phase_ = Phase::Reposition;
  TaskStatus status_ = TaskStatus::Running;
  std::string reason_;
  TaskFailure cause_ = TaskFailure::None;
  double vn_ = 0, n_ref_ = 0, s_ = 0, sdot_ = 0, path_len_ = 1, f_cmd_ = 0, t_track_start_ = -1, t_hold0_ = -1;
  Vec3 tang_ref_ = Vec3::Zero(), v_prev_ = Vec3::Zero();
  Vec3 anchor_tan_ = Vec3::Zero();
  bool acquired_ = false;
  Vec3 pathPoint(double s) const;
};

struct PegTaskConfig {
  Pose nominal_hole;              // believed hole-mouth pose (z out of the hole)
  double hole_depth = 0.030;
  double peg_len = 0.05;          // not used by logic except documentation
  double pre_height = 0.04;
  double descend_speed = 0.02;
  double insert_speed = 0.015;    // position-controlled descent speed after hole entry [m/s]
  double f_push = 5.0;            // search-phase push force [N]
  double f_insert = 9.0;          // insertion push force [N]
  double spiral_pitch = 0.0004;   // [m] radial advance per turn
  double spiral_r_max = 0.004;
  double spiral_speed = 0.004;    // tangential speed [m/s]
  double drop_detect = 0.0012;    // [m] z drop below contact height that signals entry into the hole
  double success_depth_frac = 0.92;  // task-side completion (ground-truth success is judged independently)
  double stall_window = 1.5;      // [s] without progress during insertion => jam
  double stall_progress = 0.0004;
  double force_limit = 45.0;      // [N] task-level abort
  int max_retries = 3;
  double lateral_stiffness_scale = 0.15;
  VecN q_null = makeKr7().q_home;
};

class PegTask : public Task {
 public:
  explicit PegTask(const PegTaskConfig& cfg) : cfg_(cfg) {}
  void begin(const TaskContext& c) override;
  Reference update(const TaskContext& c) override;
  TaskStatus status() const override { return status_; }
  std::string failureReason() const override { return reason_; }
  TaskFailure failureCause() const override { return cause_; }
  Phase phase() const override { return phase_; }
  ContactState contactState() const override { return cstate_; }
  double desiredNormalForce() const override { return f_cmd_; }
  int retries() const { return retries_; }
  int searchTurns() const { return 0; }
 private:
  PegTaskConfig cfg_;
  Mat3 R_tool_;
  Pose start_;
  PoseMove reposition_;
  Phase phase_ = Phase::Reposition;
  ContactState cstate_ = ContactState::FreeMotion;
  TaskStatus status_ = TaskStatus::Running;
  std::string reason_;
  TaskFailure cause_ = TaskFailure::None;
  double vz_ = 0, z_ref_ = 0, f_cmd_ = 0, w_ = 0, phase_t0_ = 0, spiral_theta_ = 0, spiral_r_ = 0, z_contact_ = 0;
  Vec3 lat_center_ = Vec3::Zero(), lat_ref_ = Vec3::Zero(), v_prev_ = Vec3::Zero();
  double prog_z_ = 0, prog_t_ = 0;
  int retries_ = 0;
  double retreat_target_z_ = 0;
  double contact_since_ = -1;
  void enter(Phase p, double t) { phase_ = p; phase_t0_ = t; }
};

}  // namespace kinetra
