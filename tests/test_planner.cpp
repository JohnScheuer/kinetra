// Collision-aware planning and redundancy validation (Experiment D support).
#include <doctest.h>
#include <memory>
#include "kinetra/planner.hpp"

using namespace kinetra;

namespace {
struct Scenario {
  RobotSpec robot = makeKr7();
  SceneSpec scene = sceneAvoidance();
  Kinematics kin{robot};
  InverseKinematics ik{kin};
  CollisionChecker cc{robot, scene};
  VecN q_start, q_goal;
  bool ok = false;

  Scenario() {
    const Mat3 R0 = kin.tcpPose(robot.q_home).R;
    auto solve = [&](const Vec3& p) -> VecN {
      auto sols = ik.solveMany(Pose(R0, p), robot.q_home, 20, 11);
      for (const auto& s : sols) {
        if (cc.clearance(s.q) > 0.02) return s.q;
      }
      return VecN::Zero();
    };
    q_start = solve(Vec3(0.52, -0.20, 0.38));
    q_goal = solve(Vec3(0.52, 0.20, 0.38));
    ok = cc.clearance(q_start) > 0.02 && cc.clearance(q_goal) > 0.02;
  }
};
}  // namespace

TEST_CASE("collision checker separates free and intersecting configurations") {
  Scenario s;
  REQUIRE(s.ok);
  CHECK(s.cc.clearance(s.q_start) > 0.02);
  CHECK(s.cc.clearance(s.q_goal) > 0.02);
  SceneSpec box = sceneEmpty();
  BoxObstacle b;
  b.name = "block"; b.half = Vec3(0.03, 0.30, 0.30);
  b.pose = Pose(Mat3::Identity(), Vec3(0.0, 0.0, 0.80));
  box.boxes.push_back(b);
  CollisionChecker cc(s.robot, box);
  CHECK(cc.clearance(VecN::Zero()) < 0.0);          // stretched-up arm passes through the block
  CHECK(cc.clearance(s.robot.q_home) > 0.02);       // home posture clears the block
}

TEST_CASE("deterministic RRT-Connect plans around barrier and validates trajectory") {
  Scenario s;
  REQUIRE(s.ok);
  JointLimits lim = JointLimits::fromSpec(s.robot, 0.5, 3.0);
  PlannerConfig pc;
  pc.seed = 7;
  pc.max_iterations = 4000;
  pc.safety_margin = 0.008;
  Planner planner(s.robot, s.scene, pc);
  const PlanResult a = planner.plan(s.q_start, s.q_goal, lim);
  REQUIRE(a.success);
  CHECK(a.path.size() >= 2);
  CHECK((a.path.front() - s.q_start).norm() < 1e-9);
  CHECK((a.path.back() - s.q_goal).norm() < 1e-9);
  CHECK(a.metrics.valid);
  CHECK(a.metrics.min_clearance > pc.safety_margin);
  CHECK(a.metrics.tcp_path_length > 0.45);  // straight-line separation is 0.40 m; path detours around barrier
  CHECK(a.metrics.min_joint_margin >= 0.0);
  CHECK(a.metrics.max_vel_ratio <= 1.0 + 1e-9);
  CHECK(a.metrics.max_acc_ratio <= 1.0 + 1e-9);
  CHECK(a.metrics.min_manipulability > 0.0);
  CHECK(a.metrics.duration < 5.0);
  const PlanResult b = planner.plan(s.q_start, s.q_goal, lim);
  REQUIRE(b.success);
  CHECK(a.path.size() == b.path.size());
  CHECK((a.path.back() - b.path.back()).norm() < 1e-12);
}

TEST_CASE("planner rejects a state inside the safety margin") {
  Scenario s;
  REQUIRE(s.ok);
  SceneSpec blocked = sceneAvoidance();
  BoxObstacle b;
  b.name = "block"; b.half = Vec3(0.05, 0.30, 0.30);
  b.pose = Pose(Mat3::Identity(), Vec3(0.45, 0.0, 0.40));
  blocked.boxes.push_back(b);
  Planner planner(s.robot, blocked);
  const PlanResult r = planner.plan(s.q_start, s.q_goal, JointLimits::fromSpec(s.robot));
  CHECK(!r.success);
  CHECK(r.reason.find("collision") != std::string::npos);
}
