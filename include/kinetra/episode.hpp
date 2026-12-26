// Episode: wires one closed-loop run.  Per control tick (information flow, left to right):
//   encoders + raw F/T (sensor-level)  ->  F/T sensor model -> contact estimator
//   -> Task (reference) -> Controller -> SafetySupervisor (only minter of SafeTorque) -> Simulator
// Ground truth (Simulator::groundTruth) is used ONLY for (a) telemetry/evaluation and (b) the supervisor's
// `collision` input, which models an independent simulated collision detector (documented dependency).
#pragma once
#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include "kinetra/contact.hpp"
#include "kinetra/controllers.hpp"
#include "kinetra/ik.hpp"
#include "kinetra/safety.hpp"
#include "kinetra/sim.hpp"
#include "kinetra/telemetry.hpp"

namespace kinetra {

enum class Phase : int { Tare = 0, Reposition, Approach, Contact, Track, Search, Insert, Retreat, Hold, Done, Fault };

enum class TaskStatus { Running, Succeeded, Failed };

// Structured cause of a task failure, so consumers match on a value instead of a message substring.
// None: the task has not reported a failure cause (running, or a failure without a known cause).
enum class TaskFailure { None, ForceLimitExceeded, ContactStateMachineFault, SearchExhausted, InsertionStalled };

inline const char* taskFailureName(TaskFailure f) {
  switch (f) {
    case TaskFailure::None: return "none";
    case TaskFailure::ForceLimitExceeded: return "force_limit_exceeded";
    case TaskFailure::ContactStateMachineFault: return "contact_state_machine_fault";
    case TaskFailure::SearchExhausted: return "search_exhausted";
    case TaskFailure::InsertionStalled: return "insertion_stalled";
  }
  return "none";
}

struct TaskContext {
  double t = 0;            // task time (starts after tare)
  double dt = 0.001;
  JointState js;           // encoders
  Pose tcp;                // native FK of the encoder state
  const ContactEstimate* est = nullptr;
  const Kinematics* kin = nullptr;
  ControllerKind controller = ControllerKind::HybridForcePosition;
};

class Task {
 public:
  virtual ~Task() = default;
  virtual void begin(const TaskContext& c) = 0;
  virtual Reference update(const TaskContext& c) = 0;
  virtual TaskStatus status() const { return TaskStatus::Running; }
  virtual std::string failureReason() const { return ""; }
  // Typed counterpart of failureReason(): stable machine-readable cause for verdict logic.
  virtual TaskFailure failureCause() const { return TaskFailure::None; }
  virtual Phase phase() const { return Phase::Track; }
  virtual ContactState contactState() const { return ContactState::FreeMotion; }
  virtual Vec3 contactNormal() const { return Vec3::UnitZ(); }
  virtual double desiredNormalForce() const { return 0; }
};

struct EpisodeConfig {
  RobotSpec nominal = makeKr7();   // model available to the controller / estimator
  RobotSpec plant = makeKr7();     // model compiled into the simulator (may deviate: robustness studies)
  SceneSpec scene = sceneEmpty();
  PhysicsParams phys;
  FtSensorConfig ft;
  EstimatorConfig est;
  SupervisorConfig sup = defaultSupervisorConfig(makeKr7());
  ControllerKind controller = ControllerKind::HybridForcePosition;
  ControllerParams ctrl_params;
  double control_dt = 0.001;
  double tare_time = 0.3;
  double max_time = 30.0;          // task-time timeout [s]
  VecN q0 = makeKr7().q_home;
  uint64_t seed = 1;
  bool stop_on_fault = true;
};

// Consistent defaults: estimator/supervisor derived from the nominal robot model.
EpisodeConfig makeEpisodeConfig(const RobotSpec& robot, const SceneSpec& scene);

class Episode {
 public:
  Episode(const EpisodeConfig& cfg, std::unique_ptr<Task> task);
  // One control tick. `controller_alive=false` simulates a stalled controller (watchdog tests).
  // Returns false once the episode is over (task finished, fault latched, timeout).
  bool tick(bool controller_alive = true);
  const TelemetryFrame& frame() const { return frame_; }
  double time() const { return sim_.time(); }
  bool finished() const { return finished_; }
  TaskStatus taskStatus() const { return task_->status(); }
  bool timedOut() const { return timed_out_; }
  FaultCode fault() const { return sup_.fault(); }
  const EpisodeConfig& config() const { return cfg_; }
  Simulator& sim() { return sim_; }
  Task& task() { return *task_; }
  SafetySupervisor& supervisor() { return sup_; }
  const Kinematics& kin() const { return kin_; }
  const Dynamics& dyn() const { return dyn_; }
  Controller& controller() { return *ctrl_; }
  void setDisturbance(std::function<Wrench(double t)> fn) { disturbance_ = std::move(fn); }
  void setFrameCallback(std::function<void(const TelemetryFrame&)> fn) { on_frame_ = std::move(fn); }
  // Interactive/runtime support
  void triggerEStop() { sup_.triggerEStop(); }
  void releaseEStop() { sup_.releaseEStop(); }
  ResetResult requestReset(bool operator_ack);
  const ContactEstimate& estimate() const { return estimator_.estimate(); }
  const SupervisorOutput* lastSupervisor() const { return sup_out_ ? &*sup_out_ : nullptr; }
  // Simulation-integrity diagnostics since reset (MuJoCo warnings, auto-recovered non-finite state,
  // clock discontinuities). Evaluation only: a run with integrity.clean()==false is qualified.
  SimIntegrity simIntegrity() const { return sim_.groundTruth().integrity; }

 private:
  EpisodeConfig cfg_;
  Kinematics kin_;
  Dynamics dyn_;
  Simulator sim_;
  SimulatedFtSensor ft_;
  ContactEstimator estimator_;
  SafetySupervisor sup_;
  std::unique_ptr<Controller> ctrl_;
  std::unique_ptr<Task> task_;
  std::function<Wrench(double)> disturbance_;
  std::function<void(const TelemetryFrame&)> on_frame_;
  TelemetryFrame frame_;
  std::optional<SupervisorOutput> sup_out_;
  bool last_saturated_ = false;
  bool reset_recovery_pending_ = false;
  VecN last_tau_req_ = VecN::Zero();
  double last_heartbeat_ = 0;
  bool task_started_ = false, finished_ = false, timed_out_ = false;
  double task_t0_ = 0;
  int substeps_ = 2;
  Reference hold_ref_;
  bool hold_ref_ready_ = false;
};

}  // namespace kinetra
