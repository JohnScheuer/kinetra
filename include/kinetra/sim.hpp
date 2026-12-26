// MuJoCo-backed physics plant (delegated to MuJoCo: rigid-body forward dynamics, contact solver).
#pragma once
#include <memory>
#include <string>
#include "kinetra/command.hpp"
#include "kinetra/scene.hpp"

struct mjModel_;
struct mjData_;
typedef struct mjModel_ mjModel;
typedef struct mjData_ mjData;

namespace kinetra {

// MuJoCo mjtWarning indices, mirrored here so the interface does not expose MuJoCo types.
enum SimWarning : int { kSimWarnInertia = 0, kSimWarnContactFull, kSimWarnCnstrFull, kSimWarnBadQpos,
                        kSimWarnBadQvel, kSimWarnBadQacc, kSimWarnBadCtrl, kNumSimWarnings };
inline const char* simWarningName(int w) {
  static const char* n[] = {"inertia", "contactfull", "cnstrfull", "badqpos", "badqvel", "badqacc", "badctrl"};
  return (w >= 0 && w < kNumSimWarnings) ? n[w] : "?";
}

// Cumulative simulation-integrity diagnostics since the last reset [evaluation only].
// MuJoCo can auto-recover from a non-finite / huge state (mj_checkPos resets the offending
// element and raises a warning): the run may finish looking clean while the physics was
// not. A run with any of these non-zero is qualified, not clean.
struct SimIntegrity {
  int warning_count[kNumSimWarnings] = {};  // MuJoCo mjWARN_* counters (inertia, contactfull, ...)
  int nan_resets = 0;                        // state elements reset by MuJoCo after a bad value
  int time_discontinuities = 0;              // steps where the clock did not advance by the timestep
  double last_time_gap = 0;                  // the offending clock delta [s]
  bool clean() const {
    if (nan_resets || time_discontinuities) return false;
    for (int c : warning_count) if (c) return false;
    return true;
  }
  bool unstable() const {  // only the instability-class warnings
    return nan_resets || warning_count[kSimWarnBadQpos] || warning_count[kSimWarnBadQvel] ||
           warning_count[kSimWarnBadQacc] || warning_count[kSimWarnBadCtrl] || warning_count[kSimWarnInertia];
  }
};

// Evaluation-only data. The control stack must not consume this (see Episode wiring).
struct GroundTruth {
  VecN q = VecN::Zero(), qd = VecN::Zero();
  Pose tcp;
  Wrench tool_contact;         // true contact wrench on the tool about TCP, world frame
  double tool_normal_force = 0;
  double tool_contact_force_norm = 0;
  int tool_contacts = 0;
  int link_world_contacts = 0;  // robot link (not tool) vs world geometry
  double min_link_penetration = 0;
  double time = 0;
  SimIntegrity integrity;  // cumulative since reset
};

class Simulator {
 public:
  Simulator(const RobotSpec& robot, const SceneSpec& scene, const PhysicsParams& phys);
  ~Simulator();
  Simulator(const Simulator&) = delete;
  Simulator& operator=(const Simulator&) = delete;

  void reset(const VecN& q0, const VecN& qd0 = VecN::Zero());
  // Zero-order-hold torque for `substeps` physics steps.
  void step(const SafeTorque& tau, int substeps);

  double timestep() const;
  double time() const;

  // --- sensor-level interface (what the control stack may use) ---
  JointState encoders() const;
  // Raw F/T: wrench exerted by the environment on the tool, expressed in the flange/sensor frame,
  // about the sensor origin (includes tool weight/inertia).
  Wrench rawForceTorque() const;

  // --- ground truth (evaluation / visualization only) ---
  GroundTruth groundTruth() const;
  // Disturbance injection: external wrench on the tool body, world frame, about TCP.
  void setExternalWrench(const Wrench& w);

  // Test/validation access (not exposed to controllers).
  mjModel* rawModel() const { return model_; }
  mjData* rawData() const { return data_; }
  int tcpBodyId() const { return tool_body_; }
  void setState(const VecN& q, const VecN& qd);

 private:
  RobotSpec robot_;
  SceneSpec scene_;
  mjModel* model_ = nullptr;
  mjData* data_ = nullptr;
  int tool_body_ = -1;
  int ft_force_adr_ = 0, ft_torque_adr_ = 0;
  int tool_geom_ = -1, first_link_body_ = -1, last_link_body_ = -1;
  int warn_seen_[kNumSimWarnings] = {};  // MuJoCo warning counters already accounted for
  int nan_resets_ = 0;
  int time_discontinuities_ = 0;
  double last_time_gap_ = 0;
  void sampleIntegrity();  // fold new MuJoCo warnings / clock jumps into the counters
};

}  // namespace kinetra
