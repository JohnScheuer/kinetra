// Scene description (static obstacles, contact surfaces, assembly fixtures) and MJCF generation.
#pragma once
#include <string>
#include <vector>
#include "kinetra/robot_model.hpp"

namespace kinetra {

struct BoxObstacle {
  std::string name;
  Pose pose;        // world
  Vec3 half;        // half extents [m]
  bool contact_surface = false;  // gets task contact properties instead of default
  std::array<float, 4> rgba{0.35f, 0.38f, 0.45f, 1.0f};
};
struct SphereObstacle {
  std::string name;
  Vec3 center;
  double radius;
  std::array<float, 4> rgba{0.75f, 0.35f, 0.3f, 1.0f};
};

// Square-peg / square-hole fixture. Hole frame: origin at hole-mouth centre, z axis out of the hole.
struct HoleFixture {
  bool enabled = false;
  Pose pose;                   // TRUE pose in world
  double hole_side = 0.0205;   // inner square side [m] (peg side 0.020 + clearance)
  double depth = 0.030;        // [m]
  double wall = 0.025;         // wall thickness [m]
};

// Contact / plant parameters that scenario studies vary.
struct PhysicsParams {
  double timestep = 0.0005;        // [s]
  // MuJoCo direct solref coefficients (negative form) are constraint-space, mass-normalised
  // stiffness [1/s^2] and damping [1/s], NOT physical N/m and N*s/m. The original defaults
  // (5e4, 600) therefore produced an effectively rigid contact (~3e6 N/m tangent stiffness at
  // the KR7 TCP) and sustained force chatter under sliding friction (true normal force
  // 0..128 N, ~18% contact duty). These values were calibrated so the TCP contact tangent
  // stiffness is ~4e4 N/m (close to the intended 5e4 N/m) and force tracking is stable.
  double contact_stiffness = 300.0;
  double contact_damping = 5.0;
  double contact_mu = 0.4;         // Coulomb friction coefficient tool/surface
  double joint_friction_scale = 1.0;
  double gravity = kGravity;
  std::string integrator = "implicitfast";
  std::string cone = "elliptic";
  double impratio = 10.0;
};

struct SceneSpec {
  std::vector<BoxObstacle> boxes;
  std::vector<SphereObstacle> spheres;
  HoleFixture fixture;
  std::string name = "empty";
};

SceneSpec sceneEmpty();
SceneSpec sceneSurface(double tilt_deg);       // tilted work surface at about (0.62, 0, 0.12)
SceneSpec scenePegInHole(const HoleFixture& f);
SceneSpec sceneObstacles();                    // cluttered workspace for planning (Experiment D)
SceneSpec sceneAvoidance();                    // obstacle-course workspace with a barrier between start and goal

// Surface helpers for the surface scene
Pose surfaceFrame(double tilt_deg);            // frame on the surface, z = outward normal

std::string buildMjcf(const RobotSpec& robot, const SceneSpec& scene, const PhysicsParams& phys);

}  // namespace kinetra
