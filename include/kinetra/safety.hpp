// Independent simulation safety supervisor. A SIMULATION safeguard, not a certified safety system.
// It sits between the controller and the plant: it owns the only way to create a SafeTorque.
#pragma once
#include "kinetra/command.hpp"
#include "kinetra/dynamics.hpp"

namespace kinetra {

enum class FaultCode : uint32_t {
  None = 0,
  JointPosition = 1u << 0,
  JointVelocity = 1u << 1,
  NonFiniteState = 1u << 2,
  NonFiniteCommand = 1u << 3,
  ContactForce = 1u << 4,
  Collision = 1u << 5,
  Watchdog = 1u << 6,
  EStop = 1u << 7,
  TorqueSaturationPersistent = 1u << 8,
};
inline FaultCode operator|(FaultCode a, FaultCode b) { return FaultCode(uint32_t(a) | uint32_t(b)); }
inline bool hasFault(FaultCode a, FaultCode b) { return (uint32_t(a) & uint32_t(b)) != 0; }
std::string faultNames(FaultCode f);

enum class SafetyState { Normal, Faulted };

struct SupervisorConfig {
  VecN q_min, q_max, qd_max, tau_max;
  double soft_margin = 0.05;          // [rad] torque pushing outward is faded out within this margin
  double hard_margin = 0.02;          // [rad] fault when q beyond limit +/- hard_margin (MuJoCo limits are soft constraints)
  double velocity_fault_ratio = 1.15; // fault when |qd| > ratio * qd_max
  double contact_force_limit = 80.0;  // [N]
  double contact_force_debounce = 0.005;  // [s]
  double watchdog_timeout = 0.02;     // [s] controller heartbeat
  double saturation_fault_time = 0.5; // [s] contiguous full saturation of any joint; latches strictly
                                     //     after the accumulated time exceeds this value (see filter())
  double brake_kd = 25.0;             // [N m s/rad] stop damping
  double reset_max_speed = 0.05;      // [rad/s]
};

SupervisorConfig defaultSupervisorConfig(const RobotSpec& spec);

struct SupervisorInput {
  double t = 0;
  JointState js;                  // measured
  Wrench contact;                 // estimated/sensed contact wrench (world)
  bool collision = false;         // from the simulated collision detector (documented simulator dependency)
  double controller_heartbeat = 0;  // time stamp of the controller's last update
  VecN tau_request = VecN::Zero();
  // Explicit supervisory braking request (e.g. episode reset recovery before a fresh
  // finite controller command): applies the same gravity+damping stop law as a fault
  // without latching a fault and without changing the supervisor state.
  bool brake_request = false;
};

struct SupervisorOutput {
  SafeTorque tau;
  SafetyState state = SafetyState::Normal;
  FaultCode fault = FaultCode::None;   // latched
  bool clamped = false;                // some joint torque was limited
  bool saturated = false;              // clamp or soft-limit modification active
  bool braking = false;
};

struct ResetRequest { bool operator_ack = false; };
enum class ResetResult { Accepted, RejectedNoAck, RejectedStillUnsafe, RejectedEStopActive, NotFaulted };

class SafetySupervisor {
 public:
  SafetySupervisor(const RobotSpec& spec, const SupervisorConfig& cfg);
  SupervisorOutput filter(const SupervisorInput& in, double dt);
  void triggerEStop() { estop_ = true; latch(FaultCode::EStop); }
  void releaseEStop() { estop_ = false; }
  // Explicit reset semantics: needs operator ack, e-stop released and a currently-safe state.
  ResetResult reset(const ResetRequest& req, const SupervisorInput& current);
  FaultCode fault() const { return fault_; }
  SafetyState state() const { return fault_ == FaultCode::None ? SafetyState::Normal : SafetyState::Faulted; }
  const SupervisorConfig& config() const { return cfg_; }
  int clampCount() const { return clamp_count_; }
 private:
  void latch(FaultCode f) { fault_ = fault_ | f; }
  FaultCode violations(const SupervisorInput& in, bool update_timers, double dt);
  SafeTorque make(const VecN& t) const { return SafeTorque(t); }
  SupervisorConfig cfg_;
  Dynamics dyn_;
  FaultCode fault_ = FaultCode::None;
  bool estop_ = false;
  double force_over_t_ = 0, sat_t_ = 0;
  int clamp_count_ = 0;
};

}  // namespace kinetra
