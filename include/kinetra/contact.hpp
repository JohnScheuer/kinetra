// Simulated F/T sensing, contact-wrench estimation and the contact interaction state machine.
// The estimator consumes ONLY sensor-level data (raw F/T, encoders). It never reads simulator ground truth.
#pragma once
#include <cstdint>
#include <random>
#include "kinetra/kinematics.hpp"

namespace kinetra {

struct FtSensorConfig {
  double noise_force_std = 0.05;    // [N] per sample (white)
  double noise_torque_std = 0.003;  // [N m]
  Vec3 bias_force = Vec3(0.12, -0.08, 0.15);    // [N] constant offset (unknown to the estimator until tared)
  Vec3 bias_torque = Vec3(0.004, 0.003, -0.002);
  double sample_rate_hz = 1000.0;   // sensor sample-and-hold rate
  uint64_t seed = 1;
};

// Applies bias, white noise and sample-and-hold to the raw simulated wrench (sensor frame).
class SimulatedFtSensor {
 public:
  explicit SimulatedFtSensor(const FtSensorConfig& c = FtSensorConfig()) : cfg_(c), rng_(c.seed) { reset(); }
  void reset();
  // t: simulation time; returns sensor-frame wrench in the F/T sign convention of the simulator
  Wrench measure(const Wrench& raw, double t);
  const FtSensorConfig& config() const { return cfg_; }
 private:
  FtSensorConfig cfg_;
  std::mt19937_64 rng_;
  std::normal_distribution<double> n_{0.0, 1.0};
  Wrench held_;
  double next_sample_t_ = 0;
};

struct EstimatorConfig {
  double update_rate_hz = 1000.0;
  double lowpass_hz = 80.0;       // 2nd-order Butterworth cutoff
  double tool_mass = 0.30;        // [kg] load compensation parameters (nominal, may be mis-set deliberately)
  Vec3 tool_com_in_sensor = Vec3(0, 0, 0.06);
  double on_threshold = 2.0;      // [N] contact detected when |f| exceeds
  double off_threshold = 0.8;     // [N] contact released when |f| falls below
  double on_dwell = 0.008;        // [s]
  double off_dwell = 0.03;        // [s]
  int tare_samples = 150;
};

struct ContactEstimate {
  Wrench wrench;                  // env-on-robot, world frame, about TCP (filtered, bias & load compensated)
  Vec3 f_unfiltered = Vec3::Zero();
  double force_norm = 0;
  bool in_contact = false;        // debounced with hysteresis
  bool valid = false;             // false until tared
};

class ContactEstimator {
 public:
  ContactEstimator(const RobotSpec& spec, const EstimatorConfig& c = EstimatorConfig());
  void reset();
  // Collect free-space samples to estimate sensor offsets. Returns true once tare is complete.
  bool tare(const Wrench& sensor_meas, const Pose& flange_pose);
  bool tared() const { return tared_; }
  // flange: pose of the sensor frame in world (from encoders + native FK); tcp: TCP pose.
  const ContactEstimate& update(const Wrench& sensor_meas, const Pose& flange, const Pose& tcp, double t);
  const ContactEstimate& estimate() const { return est_; }
 private:
  Wrench compensate(const Wrench& meas, const Pose& flange) const;  // -> env wrench, sensor frame
  EstimatorConfig cfg_;
  RobotSpec spec_;
  ContactEstimate est_;
  bool tared_ = false;
  int tare_n_ = 0;
  Vec6 offset_sum_ = Vec6::Zero(), offset_ = Vec6::Zero();
  // biquad state per channel
  struct Biquad { double b0, b1, b2, a1, a2; double z1 = 0, z2 = 0; double step(double x) { double y = b0 * x + z1; z1 = b1 * x - a1 * y + z2; z2 = b2 * x - a2 * y; return y; } };
  Biquad bq_[6];
  bool filt_init_ = false;
  double next_update_t_ = 0;
  double above_t_ = 0, below_t_ = 0;
  double last_t_ = 0;
};

enum class ContactState { FreeMotion, Approach, ContactAcquisition, StableContact, ContactLoss, Recovery, Fault };
const char* contactStateName(ContactState s);

struct ContactSmConfig {
  double blend_time = 0.15;        // [s] time to blend position->force (and back)
  double settle_band = 0.25;       // |f - f_des| <= band*f_des counts as settled
  double settle_time = 0.15;       // [s]
  double reacquire_window = 0.35;  // [s] after loss before declaring recovery
  double recovery_time = 0.5;      // [s] retreat duration
  int max_recoveries = 3;
  double approach_timeout = 8.0;   // [s]
  double force_limit = 60.0;       // [N] -> Fault
};

struct ContactSmInput {
  double t = 0;
  bool request_contact = false;    // task wants to make/keep contact
  bool in_contact = false;         // from estimator (hysteresis applied there)
  double normal_force = 0;         // estimated force along the contact normal [N]
  double f_des = 0;                // desired normal force [N]
};

struct ContactSmOutput {
  ContactState state = ContactState::FreeMotion;
  double force_weight = 0;         // 0 = pure position control, 1 = force control on the normal axis (rate-limited)
  double f_scale = 0;              // desired-force ramp factor
  bool retreat = false;            // task should retreat along the normal (Recovery)
  int recoveries = 0;
};

class ContactStateMachine {
 public:
  explicit ContactStateMachine(const ContactSmConfig& c = ContactSmConfig()) : cfg_(c) {}
  void reset();
  const ContactSmOutput& update(const ContactSmInput& in, double dt);
  const ContactSmOutput& output() const { return out_; }
  // Faults are latched until reset()
  void forceFault() { enter(ContactState::Fault, last_t_); }
 private:
  void enter(ContactState s, double t);
  ContactSmConfig cfg_;
  ContactSmOutput out_;
  double state_t0_ = 0, last_t_ = 0, settled_since_ = -1, contact_lost_since_ = -1;
};

}  // namespace kinetra
