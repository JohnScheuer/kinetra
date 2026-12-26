#include "kinetra/robot_model.hpp"

namespace kinetra {

Vec3 cylinderInertia(double m, double r, double len) {
  const double ixy = m * (3 * r * r + len * len) / 12.0;
  return Vec3(ixy, ixy, 0.5 * m * r * r);
}

double RobotSpec::maxReach() const {
  // Conservative: sum of link-origin offsets + TCP offset
  double s = 0;
  for (auto& j : joints) s += j.parent_to_joint.p.norm();
  s += tcp_in_link7.p.norm();
  return s;
}

namespace {
JointSpec J(const char* name, bool pitch, double z_off, double lo, double hi, double qd, double tau,
            double damp, double fric, double arm, double mass, Vec3 com, Vec3 inertia, std::vector<Capsule> caps) {
  JointSpec j;
  j.name = name;
  j.axis = pitch ? Vec3::UnitY() : Vec3::UnitZ();
  j.parent_to_joint = Pose(Mat3::Identity(), Vec3(0, 0, z_off));
  j.q_min = lo; j.q_max = hi; j.qd_max = qd; j.tau_max = tau;
  j.damping = damp; j.frictionloss = fric; j.armature = arm;
  j.mass = mass; j.com = com; j.inertia = inertia; j.capsules = std::move(caps);
  return j;
}
}  // namespace

RobotSpec makeKr7(const ToolSpec& tool) {
  RobotSpec r;
  r.tool = tool;
  const double d = kPi / 180.0;
  auto C = [](double ax, double ay, double az, double bx, double by, double bz, double rad) {
    return Capsule{Vec3(ax, ay, az), Vec3(bx, by, bz), rad};
  };
  //          name  pitch zoff   qmin      qmax       qd   tau  damp fric arm   mass com               inertia                      capsules
  r.joints[0] = J("j1", false, 0.00, -170 * d, 170 * d, 2.0, 200, 1.0, 0.6, 0.40, 5.0, Vec3(0, 0, 0.15), cylinderInertia(5.0, 0.08, 0.30), {C(0, 0, 0, 0, 0, 0.30, 0.08)});
  r.joints[1] = J("j2", true, 0.30, -115 * d, 115 * d, 2.0, 200, 1.0, 0.6, 0.40, 3.0, Vec3(0, 0, 0.0), Vec3(0.02, 0.02, 0.02), {C(0, 0, 0, 0, 0, 0, 0.075)});
  r.joints[2] = J("j3", false, 0.00, -170 * d, 170 * d, 2.4, 110, 0.8, 0.4, 0.25, 4.0, Vec3(0, 0, 0.20), cylinderInertia(4.0, 0.06, 0.40), {C(0, 0, 0, 0, 0, 0.40, 0.06)});
  r.joints[3] = J("j4", true, 0.40, -140 * d, 140 * d, 2.4, 110, 0.8, 0.4, 0.25, 2.5, Vec3(0, 0, 0.08), cylinderInertia(2.5, 0.055, 0.20), {C(0, 0, 0, 0, 0, 0.20, 0.055)});
  r.joints[4] = J("j5", false, 0.20, -170 * d, 170 * d, 3.0, 60, 0.5, 0.25, 0.12, 2.0, Vec3(0, 0, 0.10), cylinderInertia(2.0, 0.045, 0.20), {C(0, 0, 0, 0, 0, 0.20, 0.045)});
  r.joints[5] = J("j6", true, 0.20, -120 * d, 120 * d, 3.0, 40, 0.4, 0.2, 0.12, 1.5, Vec3(0, 0, 0.0), Vec3(0.008, 0.008, 0.008), {C(0, 0, 0, 0, 0, 0, 0.05)});
  r.joints[6] = J("j7", false, 0.00, -170 * d, 170 * d, 3.5, 30, 0.3, 0.15, 0.06, 0.8, Vec3(0, 0, 0.04), cylinderInertia(0.8, 0.04, 0.08), {C(0, 0, 0, 0, 0, 0.08, 0.04)});
  r.flange_in_link7 = Pose(Mat3::Identity(), Vec3(0, 0, 0.08));
  r.tcp_in_link7 = Pose(Mat3::Identity(), Vec3(0, 0, 0.08 + tool.ft_to_tcp));

  // Merge tool inertia (uniform bar from flange to TCP, approximate) into link 7 for the native model.
  {
    JointSpec& j = r.joints[6];
    r.link7_bare_mass = j.mass; r.link7_bare_com = j.com; r.link7_bare_inertia = j.inertia;
    const double mt = tool.mass;
    const Vec3 ct(0, 0, 0.08 + 0.5 * tool.ft_to_tcp);
    const double len = tool.ft_to_tcp;
    const Vec3 It = cylinderInertia(mt, 0.012, len);
    const double mtot = j.mass + mt;
    const Vec3 cnew = (j.mass * j.com + mt * ct) / mtot;
    auto shift = [](const Vec3& I, double m, const Vec3& dv) {
      Mat3 Im = I.asDiagonal();
      return Mat3(Im + m * (dv.squaredNorm() * Mat3::Identity() - dv * dv.transpose()));
    };
    Mat3 Itot = shift(j.inertia, j.mass, j.com - cnew) + shift(It, mt, ct - cnew);
    j.mass = mtot;
    j.com = cnew;
    j.inertia = Itot.diagonal();  // off-diagonals vanish (all offsets along z)
  }
  r.q_home << 0.0, 0.85, 0.0, 1.35, 0.0, 0.0, 0.0;
  r.q_home[5] = kPi - (r.q_home[1] + r.q_home[3]);
  return r;
}

}  // namespace kinetra
