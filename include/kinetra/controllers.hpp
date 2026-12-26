// Interchangeable torque controllers. All use the NOMINAL native model (kinetra::Dynamics); the plant
// (MuJoCo) additionally has joint friction/damping and contact that the model does not know about.
//
// Conventions: world frame; twists/wrenches [linear; angular]; the contact wrench is the wrench exerted
// by the ENVIRONMENT ON THE ROBOT (F/T-sensor sign convention) at the TCP.  Actuator-generated TCP
// wrench F maps to joint torque as tau = J^T F; in static contact F = -w_env.
#pragma once
#include <memory>
#include <string>
#include "kinetra/dynamics.hpp"

namespace kinetra {

struct Reference {
  // joint-space reference (PD, computed torque)
  VecN q = VecN::Zero(), qd = VecN::Zero(), qdd = VecN::Zero();
  // Cartesian reference (impedance, hybrid): pose, twist, acceleration of the TCP in world
  Pose x;
  Vec6 v = Vec6::Zero();
  Vec6 a = Vec6::Zero();
  // hybrid force/position specification, expressed in contact frame C (orientation R_c in world)
  Mat3 R_c = Mat3::Identity();
  Vec6 select = Vec6::Ones();   // per-axis position weight s in [0,1] (1 = position, 0 = force)
  Vec6 f_des = Vec6::Zero();    // desired contact wrench (env on robot) in C, about TCP
  // null-space posture target
  VecN q_null = VecN::Zero();
  // per-axis stiffness scaling for position-controlled axes in C (compliance shaping), 1 = nominal
  Vec6 stiffness_scale = Vec6::Ones();
};

struct Observation {
  double t = 0;
  JointState js;                  // encoder measurements
  Wrench contact;                 // estimated env-on-robot wrench at TCP, world frame
  bool torque_saturated = false;  // supervisor clamped the previous command (anti-windup input)
};

struct ControllerDiag {
  Vec6 pose_err = Vec6::Zero();    // desired - actual, world
  Vec6 force_err_c = Vec6::Zero(); // desired - measured wrench in C (force axes)
  Vec6 force_int = Vec6::Zero();
  double manip_sigma_min = 0;
  // adaptive-contact scheduler state (0 for all other controllers); bounded by construction
  double adapt_osc = 0;  // low-passed normal-force oscillation amplitude [N]
  double adapt_s = 0;    // bandwidth de-rating factor in [0, 1]
  double adapt_wn = 0;   // scheduled linear position-loop natural frequency [rad/s]
  double adapt_kfp = 0;  // scheduled force proportional gain
};

class Controller {
 public:
  virtual ~Controller() = default;
  virtual const char* name() const = 0;
  virtual void reset() = 0;
  virtual VecN compute(const Observation& obs, const Reference& ref, double dt) = 0;
  const ControllerDiag& diag() const { return diag_; }
 protected:
  ControllerDiag diag_;
};

struct JointGains { VecN kp, kd; };
JointGains defaultJointGains();

class PdGravityController : public Controller {
 public:
  PdGravityController(const Dynamics& dyn, JointGains g = defaultJointGains()) : dyn_(dyn), g_(g) {}
  const char* name() const override { return "pd_gravity"; }
  void reset() override {}
  // tau = Kp (q_d - q) + Kd (qd_d - qd) + g(q)
  VecN compute(const Observation& obs, const Reference& ref, double dt) override;
 private:
  const Dynamics& dyn_;
  JointGains g_;
};

class ComputedTorqueController : public Controller {
 public:
  ComputedTorqueController(const Dynamics& dyn, double wn = 30.0) : dyn_(dyn), wn_(wn) {}
  const char* name() const override { return "computed_torque"; }
  void reset() override {}
  // tau = M(q) (qdd_d + 2 wn e_d + wn^2 e) + C(q,qd) qd + g(q)
  VecN compute(const Observation& obs, const Reference& ref, double dt) override;
 private:
  const Dynamics& dyn_;
  double wn_;
};

struct CartesianGains {
  Vec3 kp_lin = Vec3::Constant(1500.0);   // [N/m]
  Vec3 kp_rot = Vec3::Constant(80.0);     // [N m/rad]
  double zeta = 1.0;
  double null_kp = 20.0, null_kd = 4.0;
  double lambda_damping = 1e-3;           // regularisation of J M^-1 J^T
  double null_limit_gain = 5.0;
};

class CartesianImpedanceController : public Controller {
 public:
  CartesianImpedanceController(const Dynamics& dyn, CartesianGains g = CartesianGains()) : dyn_(dyn), g_(g) {}
  const char* name() const override { return "cartesian_impedance"; }
  void reset() override {}
  // tau = b(q,qd) + J^T [ Lambda (a_d - Jdot qd) + K e + D ed ] + N tau_null
  VecN compute(const Observation& obs, const Reference& ref, double dt) override;
 private:
  const Dynamics& dyn_;
  CartesianGains g_;
};

struct HybridGains {
  double wn_lin = 45.0, wn_rot = 35.0;   // position-loop natural frequency (acceleration gains) [rad/s]
  double kfp = 0.25;                     // force proportional gain (dimensionless)
  double kfi = 8.0;                      // force integral gain [1/s]
  double i_max = 15.0;                   // integrator clamp [N or N m]
  double d_force_lin = 60.0;             // damping on force-controlled axes [N s/m]
  double d_force_rot = 2.0;              // [N m s/rad]
  double lambda_damping = 1e-3;
  double null_kp = 20.0, null_kd = 4.0;
  double null_limit_gain = 5.0;
  double max_force_cmd = 150.0;          // bound on commanded TCP force [N]
};

class HybridForcePositionController : public Controller {
 public:
  HybridForcePositionController(const Dynamics& dyn, HybridGains g = HybridGains()) : dyn_(dyn), g_(g) {}
  const char* name() const override { return "hybrid_force_position"; }
  void reset() override { int_ = Vec6::Zero(); }
  // tau = b + J^T [ Lambda S (a_cmd - Jdot qd) + (I - S)( -(f_d + Kfp e_f + Kfi int e_f) - D_f v ) ] + N tau_null
  VecN compute(const Observation& obs, const Reference& ref, double dt) override;
  const HybridGains& gains() const { return g_; }
 private:
  const Dynamics& dyn_;
  HybridGains g_;
  Vec6 int_ = Vec6::Zero();
};

// Bounded adaptive contact control. Extends the hybrid force/position structure with a scheduler
// driven only by MEASURED contact quantities: the low-passed oscillation amplitude of the normal
// contact force modulates the linear position-loop bandwidth and the force proportional gain
// between fixed limits, and it is active only while the contact estimator reports contact. All
// state is bounded and reset with reset(); no learning, no plant model update.
struct AdaptiveGains {
  // base starts from the hybrid defaults, with a stronger force integral gain: at the de-rated
  // bandwidth the force loop is clean enough that kfi = 12 removes the residual offset
  HybridGains base = [] { HybridGains b; b.kfi = 12.0; return b; }();
  double wn_lin_min = 5.0;               // lower clamp of the scheduled bandwidth [rad/s]
  double osc_lp_hz = 6.0;                // low-pass corner of the oscillation detector [Hz]
  double osc_full = 2.5;                 // oscillation amplitude [N] at which de-rating saturates
  double kfp_max = 0.5;                  // upper clamp of the scheduled force proportional gain
  double kfp_boost = 2.0;                // gain multiplier applied at full de-rating
  double recover_rate = 0.05;            // 1/s rate at which the detector amplitude recovers once oscillation drops
  double settle_rate = 2.0;              // 1/s maximum decay rate of the effective de-rating (gain continuity)
};

class AdaptiveContactController : public Controller {
 public:
  AdaptiveContactController(const Dynamics& dyn, AdaptiveGains g = AdaptiveGains()) : dyn_(dyn), g_(g) {}
  const char* name() const override { return "adaptive_contact"; }
  // integrator, oscillation detector and scheduler state are cleared
  void reset() override;
  // hybrid force/position OSC with bandwidth/force-gain scheduling from measured force oscillation
  VecN compute(const Observation& obs, const Reference& ref, double dt) override;
  const AdaptiveGains& gains() const { return g_; }
 private:
  const Dynamics& dyn_;
  AdaptiveGains g_;
  Vec6 int_ = Vec6::Zero();
  double f_mean_lp_ = 0, f_base_lp_ = 0, f_var_lp_ = 0, osc_ = 0, s_ = 0;
  bool primed_ = false;
  // Contact gate with a release dwell: contact is lost only after the normal force has stayed
  // below the release threshold (the estimator's off_threshold) for off_dwell, so a force that
  // momentarily crosses zero inside a real contact does not clear the state twice per cycle.
  double below_n_ = 0;  // [s] time below the release threshold
  bool gate_in_ = false;
};

enum class ControllerKind { PdGravity, ComputedTorque, CartesianImpedance, HybridForcePosition, AdaptiveContact };
const char* controllerKindName(ControllerKind k);
struct ControllerParams {
  JointGains pd = defaultJointGains();
  double ct_wn = 30.0;
  CartesianGains imp;
  HybridGains hyb;
  AdaptiveGains adp;
};
std::unique_ptr<Controller> makeController(ControllerKind k, const Dynamics& dyn, const ControllerParams& p = ControllerParams());

// Shared helpers
// Operational-space inertia Lambda = (J M^-1 J^T + mu I)^-1
Mat6 operationalInertia(const MatN& M, const Jac6N& J, double mu);
// Null-space projector N = I - J^T Jbar^T with Jbar = M^-1 J^T Lambda
MatN dynamicNullProjector(const MatN& M, const Jac6N& J, const Mat6& Lambda);

}  // namespace kinetra
