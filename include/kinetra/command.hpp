// SafeTorque: the only type the simulation plant accepts as an actuation command.
// Its constructor is private; only SafetySupervisor can mint one, so a controller (which only produces
// plain VecN torque requests) cannot reach the plant without passing through the supervisor.
#pragma once
#include "kinetra/common.hpp"

namespace kinetra {

class SafetySupervisor;

class SafeTorque {
 public:
  const VecN& value() const { return tau_; }
 private:
  friend class SafetySupervisor;
  explicit SafeTorque(const VecN& tau) : tau_(tau) {}
  VecN tau_;
};

}  // namespace kinetra
