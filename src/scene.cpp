#include "kinetra/scene.hpp"
#include <iomanip>
#include <sstream>

namespace kinetra {

SceneSpec sceneEmpty() {
  SceneSpec s;
  s.name = "empty";
  BoxObstacle floor;
  floor.name = "floor"; floor.pose = Pose(Mat3::Identity(), Vec3(0, 0, -0.05)); floor.half = Vec3(1.5, 1.5, 0.05);
  floor.rgba = {0.16f, 0.17f, 0.2f, 1.f};
  s.boxes.push_back(floor);
  return s;
}

Pose surfaceFrame(double tilt_deg) {
  // surface point at (0.60, 0, 0.12), normal tilted about world y by tilt_deg (towards +x)
  return Pose(rotY(tilt_deg * kPi / 180.0), Vec3(0.60, 0.0, 0.12));
}

SceneSpec sceneSurface(double tilt_deg) {
  SceneSpec s = sceneEmpty();
  s.name = "surface";
  BoxObstacle b;
  b.name = "work_surface";
  const Pose F = surfaceFrame(tilt_deg);
  b.half = Vec3(0.22, 0.22, 0.03);
  b.pose = F * Pose(Mat3::Identity(), Vec3(0, 0, -b.half.z()));
  b.contact_surface = true;
  b.rgba = {0.25f, 0.45f, 0.55f, 1.f};
  s.boxes.push_back(b);
  return s;
}

SceneSpec scenePegInHole(const HoleFixture& f) {
  SceneSpec s = sceneEmpty();
  s.name = "peg_in_hole";
  s.fixture = f;
  s.fixture.enabled = true;
  return s;
}

SceneSpec sceneObstacles() {
  SceneSpec s = sceneEmpty();
  s.name = "obstacles";
  BoxObstacle table;
  table.name = "table"; table.half = Vec3(0.3, 0.45, 0.02);
  table.pose = Pose(Mat3::Identity(), Vec3(0.55, 0.0, 0.0));
  table.rgba = {0.22f, 0.24f, 0.28f, 1.f};
  s.boxes.push_back(table);
  BoxObstacle wall;
  wall.name = "wall"; wall.half = Vec3(0.02, 0.10, 0.30);
  wall.pose = Pose(Mat3::Identity(), Vec3(0.55, 0.0, 0.32));
  wall.rgba = {0.7f, 0.35f, 0.3f, 1.f};
  s.boxes.push_back(wall);
  BoxObstacle bar;
  bar.name = "overhead_bar"; bar.half = Vec3(0.2, 0.03, 0.03);
  bar.pose = Pose(Mat3::Identity(), Vec3(0.40, -0.25, 0.62));
  bar.rgba = {0.7f, 0.5f, 0.25f, 1.f};
  s.boxes.push_back(bar);
  s.spheres.push_back({"ball", Vec3(0.35, 0.28, 0.40), 0.10, {0.7f, 0.35f, 0.3f, 1.f}});
  return s;
}

SceneSpec sceneAvoidance() {
  SceneSpec s = sceneEmpty();
  s.name = "avoidance";
  BoxObstacle table;
  table.name = "table"; table.half = Vec3(0.30, 0.45, 0.02);
  table.pose = Pose(Mat3::Identity(), Vec3(0.55, 0.0, 0.0));
  table.rgba = {0.22f, 0.24f, 0.28f, 1.f};
  s.boxes.push_back(table);
  BoxObstacle barrier;
  barrier.name = "barrier"; barrier.half = Vec3(0.05, 0.04, 0.13);
  barrier.pose = Pose(Mat3::Identity(), Vec3(0.52, 0.0, 0.40));
  barrier.rgba = {0.80f, 0.35f, 0.25f, 1.f};
  s.boxes.push_back(barrier);
  return s;
}

namespace {
void num(std::ostream& o, double v) { o << std::setprecision(10) << v; }
void vec(std::ostream& o, const Vec3& v) { num(o, v.x()); o << " "; num(o, v.y()); o << " "; num(o, v.z()); }
void quat(std::ostream& o, const Pose& p) {
  const Quat q = p.quat();
  num(o, q.w()); o << " "; num(o, q.x()); o << " "; num(o, q.y()); o << " "; num(o, q.z());
}
std::string rgba(const std::array<float, 4>& c) {
  std::ostringstream o; o << c[0] << " " << c[1] << " " << c[2] << " " << c[3]; return o.str();
}
}  // namespace

std::string buildMjcf(const RobotSpec& robot, const SceneSpec& scene, const PhysicsParams& phys) {
  std::ostringstream o;
  o << "<mujoco model=\"kinetra_kr7\">\n";
  o << "  <compiler angle=\"radian\" autolimits=\"true\" fusestatic=\"false\"/>\n";
  o << "  <option timestep=\"" << phys.timestep << "\" integrator=\"" << phys.integrator << "\" gravity=\"0 0 -" << phys.gravity
    << "\" cone=\"" << phys.cone << "\" impratio=\"" << phys.impratio << "\"/>\n";
  o << "  <default>\n";
  o << "    <geom contype=\"1\" conaffinity=\"2\" condim=\"3\" friction=\"" << phys.contact_mu
    << " 0.005 0.0001\" solref=\"-" << phys.contact_stiffness << " -" << phys.contact_damping << "\"/>\n";
  o << "  </default>\n";
  o << "  <worldbody>\n";
  o << "    <light pos=\"0 0 2.5\" dir=\"0 0 -1\"/>\n";
  // world geometry (collides with robot: contype 2 / conaffinity 1)
  auto world_geom_attrs = [&](const BoxObstacle& b) {
    std::ostringstream a;
    a << "contype=\"2\" conaffinity=\"1\"";
    if (b.contact_surface) a << " friction=\"" << phys.contact_mu << " 0.005 0.0001\"";
    return a.str();
  };
  for (const auto& b : scene.boxes) {
    o << "    <geom name=\"" << b.name << "\" type=\"box\" size=\""; vec(o, b.half);
    o << "\" pos=\""; vec(o, b.pose.p); o << "\" quat=\""; quat(o, b.pose);
    o << "\" rgba=\"" << rgba(b.rgba) << "\" " << world_geom_attrs(b) << "/>\n";
  }
  for (const auto& s : scene.spheres) {
    o << "    <geom name=\"" << s.name << "\" type=\"sphere\" size=\"" << s.radius << "\" pos=\"";
    vec(o, s.center); o << "\" rgba=\"" << rgba(s.rgba) << "\" contype=\"2\" conaffinity=\"1\"/>\n";
  }
  if (scene.fixture.enabled) {
    const HoleFixture& f = scene.fixture;
    const double h = 0.5 * f.hole_side, w = 0.5 * f.wall, d = 0.5 * f.depth;
    struct W { const char* n; Vec3 c; Vec3 half; };
    const W walls[4] = {
        {"fx_px", Vec3(h + w, 0, -d), Vec3(w, h + f.wall, d)},
        {"fx_nx", Vec3(-(h + w), 0, -d), Vec3(w, h + f.wall, d)},
        {"fx_py", Vec3(0, h + w, -d), Vec3(h, w, d)},
        {"fx_ny", Vec3(0, -(h + w), -d), Vec3(h, w, d)}};
    for (const W& wl : walls) {
      const Pose P = f.pose * Pose(Mat3::Identity(), wl.c);
      o << "    <geom name=\"" << wl.n << "\" type=\"box\" size=\""; vec(o, wl.half);
      o << "\" pos=\""; vec(o, P.p); o << "\" quat=\""; quat(o, P);
      o << "\" rgba=\"0.55 0.58 0.62 1\" contype=\"2\" conaffinity=\"1\"/>\n";
    }
    const Pose Pb = f.pose * Pose(Mat3::Identity(), Vec3(0, 0, -f.depth - 0.01));
    o << "    <geom name=\"fx_base\" type=\"box\" size=\"" << (h + f.wall) << " " << (h + f.wall) << " 0.01\" pos=\"";
    vec(o, Pb.p); o << "\" quat=\""; quat(o, Pb);
    o << "\" rgba=\"0.45 0.48 0.52 1\" contype=\"2\" conaffinity=\"1\"/>\n";
  }
  // robot
  int depth = 2;
  auto ind = [&](int n) { return std::string(2 * n, ' '); };
  for (int i = 0; i < kDof; ++i) {
    const JointSpec& j = robot.joints[i];
    o << ind(depth) << "<body name=\"link" << i + 1 << "\" pos=\""; vec(o, j.parent_to_joint.p); o << "\">\n";
    const bool l7 = (i == kDof - 1);
    o << ind(depth + 1) << "<inertial pos=\""; vec(o, l7 ? robot.link7_bare_com : j.com);
    o << "\" mass=\"" << (l7 ? robot.link7_bare_mass : j.mass);
    o << "\" diaginertia=\""; vec(o, l7 ? robot.link7_bare_inertia : j.inertia); o << "\"/>\n";
    o << ind(depth + 1) << "<joint name=\"" << j.name << "\" type=\"hinge\" axis=\""; vec(o, j.axis);
    o << "\" range=\"" << j.q_min << " " << j.q_max << "\" damping=\"" << j.damping * phys.joint_friction_scale
      << "\" frictionloss=\"" << j.frictionloss * phys.joint_friction_scale << "\" armature=\"" << j.armature << "\"/>\n";
    for (size_t k = 0; k < j.capsules.size(); ++k) {
      const Capsule& c = j.capsules[k];
      if ((c.b - c.a).norm() < 1e-9) {
        o << ind(depth + 1) << "<geom type=\"sphere\" size=\"" << c.radius << "\" pos=\""; vec(o, c.a);
      } else {
        o << ind(depth + 1) << "<geom type=\"capsule\" size=\"" << c.radius << "\" fromto=\"";
        vec(o, c.a); o << " "; vec(o, c.b);
      }
      o << "\" rgba=\"0.78 0.8 0.84 1\" mass=\"0\"" << (i == 0 ? " contype=\"0\" conaffinity=\"0\"" : "") << "/>\n";
    }
    ++depth;
  }
  // tool body (welded to link 7 at the flange); its inertial is split out of the native merged link-7 inertia
  {
    const ToolSpec& t = robot.tool;
    const Vec3 ct(0, 0, 0.5 * t.ft_to_tcp);
    o << ind(depth) << "<body name=\"tool\" pos=\"0 0 0.08\">\n";
    o << ind(depth + 1) << "<inertial pos=\""; vec(o, ct); o << "\" mass=\"" << t.mass << "\" diaginertia=\"";
    vec(o, cylinderInertia(t.mass, 0.012, t.ft_to_tcp)); o << "\"/>\n";
    o << ind(depth + 1) << "<site name=\"ft_site\" pos=\"0 0 0\" size=\"0.004\" rgba=\"0.2 0.8 0.9 1\"/>\n";
    if (t.type == ToolType::Stylus) {
      o << ind(depth + 1) << "<geom type=\"capsule\" size=\"0.008\" fromto=\"0 0 0 0 0 " << (t.ft_to_tcp - t.tip_radius)
        << "\" rgba=\"0.3 0.75 0.85 1\" mass=\"0\" contype=\"0\" conaffinity=\"0\"/>\n";
      o << ind(depth + 1) << "<geom name=\"tip\" type=\"sphere\" size=\"" << t.tip_radius << "\" pos=\"0 0 " << t.ft_to_tcp
        << "\" rgba=\"0.95 0.75 0.2 1\" mass=\"0\"/>\n";
    } else {
      const double zc = t.ft_to_tcp - t.peg_half.z();
      o << ind(depth + 1) << "<geom type=\"cylinder\" size=\"0.012 " << 0.5 * (t.ft_to_tcp - 2 * t.peg_half.z())
        << "\" pos=\"0 0 " << 0.5 * (t.ft_to_tcp - 2 * t.peg_half.z()) << "\" rgba=\"0.3 0.75 0.85 1\" mass=\"0\" contype=\"0\" conaffinity=\"0\"/>\n";
      o << ind(depth + 1) << "<geom name=\"peg\" type=\"box\" size=\""; vec(o, t.peg_half);
      o << "\" pos=\"0 0 " << zc << "\" rgba=\"0.95 0.75 0.2 1\" mass=\"0\"/>\n";
    }
    o << ind(depth) << "</body>\n";
  }
  for (int i = kDof - 1; i >= 0; --i) { --depth; o << ind(depth) << "</body>\n"; }
  o << "  </worldbody>\n  <actuator>\n";
  for (int i = 0; i < kDof; ++i) {
    const JointSpec& j = robot.joints[i];
    // actuator range is generous; the supervisor enforces the true torque limits
    o << "    <motor name=\"m_" << j.name << "\" joint=\"" << j.name << "\" gear=\"1\" ctrllimited=\"true\" ctrlrange=\""
      << -j.tau_max << " " << j.tau_max << "\"/>\n";
  }
  o << "  </actuator>\n  <sensor>\n";
  o << "    <force name=\"ft_force\" site=\"ft_site\"/>\n    <torque name=\"ft_torque\" site=\"ft_site\"/>\n";
  o << "  </sensor>\n</mujoco>\n";
  return o.str();
}

}  // namespace kinetra
