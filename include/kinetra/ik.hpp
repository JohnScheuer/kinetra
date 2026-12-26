// Numerical inverse kinematics: adaptive-damping least squares (Nakamura-Hanafusa / Maciejewski-Klein
// style singular-value-dependent damping) with active-set joint limits and null-space optimisation.
#pragma once
#include <functional>
#include <vector>
#include "kinetra/kinematics.hpp"

namespace kinetra {

enum class IkStatus {
  Converged,         // both tolerances met (the ONLY success state)
  MaxIterations,     // iteration limit reached without meeting tolerances
  UnreachableTarget, // target position provably outside the kinematic reach sphere
  JointLimitStall,   // progress stopped with active joint limits blocking the task direction
  LocalMinimum,      // progress stopped away from limits/singularity (infeasible orientation or local minimum)
  Singular,          // progress stopped near a kinematic singularity
  NumericalFailure   // non-finite input/intermediate
};
const char* ikStatusName(IkStatus s);

struct IkOptions {
  double pos_tol = 1e-6;       // [m]
  double rot_tol = 1e-6;       // [rad]
  int max_iter = 300;
  double lambda_max = 0.08;    // max damping
  double sigma_eps = 0.06;     // damping activates below this singular value
  double step_max = 0.25;      // per-iteration max |dq|_inf [rad]
  double limit_margin = 1e-4;  // [rad] distance treated as "at limit"
  // Null-space objective: minimise  w_posture*|q - q_ref|^2 + w_limit*limit_cost + custom
  double w_posture = 0.0;
  double w_limit = 0.0;
  double nullspace_gain = 0.5;
  VecN q_ref = VecN::Zero();
  std::function<VecN(const VecN&)> custom_gradient;  // gradient of an extra cost (optional)
};

struct IkResult {
  VecN q = VecN::Zero();
  IkStatus status = IkStatus::MaxIterations;
  int iterations = 0;
  double pos_err = 0, rot_err = 0;
  double min_sigma = 0;
  bool ok() const { return status == IkStatus::Converged; }
};

class InverseKinematics {
 public:
  explicit InverseKinematics(const Kinematics& kin) : kin_(kin) {}
  IkResult solve(const Pose& target, const VecN& q0, const IkOptions& opt = IkOptions()) const;
  // Deterministic multi-start: seeds derived from `seed`. Returns converged, mutually distinct solutions.
  std::vector<IkResult> solveMany(const Pose& target, const VecN& q_hint, int n_starts, uint64_t seed,
                                  const IkOptions& opt = IkOptions()) const;

 private:
  Kinematics kin_;
};

// Gradient of the joint-limit penalty sum(((q-mid)/half)^(2k)), pushes towards the middle.
VecN jointLimitGradient(const RobotSpec& spec, const VecN& q);

}  // namespace kinetra
