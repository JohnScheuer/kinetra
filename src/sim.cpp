#include "kinetra/sim.hpp"
#include <mujoco/mujoco.h>
#include <cmath>
#include <stdexcept>

namespace kinetra {

Simulator::Simulator(const RobotSpec& robot, const SceneSpec& scene, const PhysicsParams& phys)
    : robot_(robot), scene_(scene) {
  const std::string xml = buildMjcf(robot, scene, phys);
  char err[1024] = {0};
  mjSpec* spec = mj_parseXMLString(xml.c_str(), nullptr, err, sizeof(err));
  if (!spec) throw std::runtime_error(std::string("MJCF parse error: ") + err);
  model_ = mj_compile(spec, nullptr);
  mj_deleteSpec(spec);
  if (!model_) throw std::runtime_error("MJCF compile failed");
  data_ = mj_makeData(model_);
  tool_body_ = mj_name2id(model_, mjOBJ_BODY, "tool");
  const int sf = mj_name2id(model_, mjOBJ_SENSOR, "ft_force");
  const int st = mj_name2id(model_, mjOBJ_SENSOR, "ft_torque");
  if (tool_body_ < 0 || sf < 0 || st < 0) throw std::runtime_error("model missing tool/sensors");
  ft_force_adr_ = model_->sensor_adr[sf];
  ft_torque_adr_ = model_->sensor_adr[st];
  tool_geom_ = mj_name2id(model_, mjOBJ_GEOM, robot_.tool.type == ToolType::Stylus ? "tip" : "peg");
  first_link_body_ = mj_name2id(model_, mjOBJ_BODY, "link1");
  last_link_body_ = mj_name2id(model_, mjOBJ_BODY, "link7");
  reset(robot_.q_home);
}

Simulator::~Simulator() {
  if (data_) mj_deleteData(data_);
  if (model_) mj_deleteModel(model_);
}

void Simulator::setState(const VecN& q, const VecN& qd) {
  for (int i = 0; i < kDof; ++i) { data_->qpos[i] = q[i]; data_->qvel[i] = qd[i]; }
  mj_forward(model_, data_);
}

void Simulator::reset(const VecN& q0, const VecN& qd0) {
  mj_resetData(model_, data_);
  for (int i = 0; i < 6; ++i) data_->xfrc_applied[6 * tool_body_ + i] = 0;
  setState(q0, qd0);
  for (int w = 0; w < kNumSimWarnings; ++w) warn_seen_[w] = data_->warning[w].number;
  nan_resets_ = 0;
  time_discontinuities_ = 0;
  last_time_gap_ = 0;
}

void Simulator::sampleIntegrity() {
  // MuJoCo raises a warning (once per occurrence) when it has to reset a non-finite or huge
  // state element; it then continues with the reset value, so the run can look clean afterwards.
  for (int w = 0; w < kNumSimWarnings; ++w) {
    const int n = data_->warning[w].number;
    if (n > warn_seen_[w]) {
      if (w == mjWARN_BADQPOS || w == mjWARN_BADQVEL || w == mjWARN_BADQACC || w == mjWARN_BADCTRL)
        nan_resets_ += n - warn_seen_[w];
      warn_seen_[w] = n;
    }
  }
}

void Simulator::step(const SafeTorque& tau, int substeps) {
  for (int i = 0; i < kDof; ++i) data_->ctrl[i] = tau.value()[i];
  for (int k = 0; k < substeps; ++k) {
    const double t0 = data_->time;
    mj_step(model_, data_);
    const double gap = data_->time - t0;
    if (!(std::abs(gap - model_->opt.timestep) <= 1e-9 * model_->opt.timestep)) {
      ++time_discontinuities_;
      last_time_gap_ = gap;
    }
    sampleIntegrity();
  }
}

double Simulator::timestep() const { return model_->opt.timestep; }
double Simulator::time() const { return data_->time; }

JointState Simulator::encoders() const {
  JointState s;
  for (int i = 0; i < kDof; ++i) { s.q[i] = data_->qpos[i]; s.qd[i] = data_->qvel[i]; }
  return s;
}

Wrench Simulator::rawForceTorque() const {
  Wrench w;
  for (int i = 0; i < 3; ++i) {
    w.f[i] = data_->sensordata[ft_force_adr_ + i];
    w.n[i] = data_->sensordata[ft_torque_adr_ + i];
  }
  return w;
}

void Simulator::setExternalWrench(const Wrench& w) {
  // xfrc_applied acts at the body COM in world frame: shift the moment from the TCP to the tool COM.
  const double* xp = &data_->xpos[3 * tool_body_];
  const double* xi = &data_->xipos[3 * tool_body_];
  const double* R = &data_->xmat[9 * tool_body_];
  Mat3 Rm;
  Rm << R[0], R[1], R[2], R[3], R[4], R[5], R[6], R[7], R[8];
  const Vec3 com(xi[0], xi[1], xi[2]);
  const Vec3 tcp_w = Vec3(xp[0], xp[1], xp[2]) + Rm * Vec3(0, 0, robot_.tool.ft_to_tcp);
  const Vec3 n_com = w.n + (tcp_w - com).cross(w.f);
  double* x = &data_->xfrc_applied[6 * tool_body_];
  for (int i = 0; i < 3; ++i) { x[i] = w.f[i]; x[3 + i] = n_com[i]; }
}

GroundTruth Simulator::groundTruth() const {
  GroundTruth g;
  const JointState s = encoders();
  g.q = s.q; g.qd = s.qd; g.time = data_->time;
  const double* xp = &data_->xpos[3 * tool_body_];
  const double* R = &data_->xmat[9 * tool_body_];
  Mat3 Rm;
  Rm << R[0], R[1], R[2], R[3], R[4], R[5], R[6], R[7], R[8];
  g.tcp = Pose(Rm, Vec3(xp[0], xp[1], xp[2]) + Rm * Vec3(0, 0, robot_.tool.ft_to_tcp));
  Vec3 f = Vec3::Zero(), n = Vec3::Zero();
  double fn = 0, fnorm_sum = 0;
  double minpen = 0;
  for (int i = 0; i < data_->ncon; ++i) {
    const mjContact& c = data_->contact[i];
    const int b1 = model_->geom_bodyid[c.geom1], b2 = model_->geom_bodyid[c.geom2];
    const bool t1 = (c.geom1 == tool_geom_), t2 = (c.geom2 == tool_geom_);
    mjtNum fl[6];
    mj_contactForce(model_, data_, i, fl);
    if (t1 || t2) {
      Mat3 F;  // rows: normal, tangent1, tangent2 in world
      F << c.frame[0], c.frame[1], c.frame[2], c.frame[3], c.frame[4], c.frame[5], c.frame[6], c.frame[7], c.frame[8];
      Vec3 fw = F.transpose() * Vec3(fl[0], fl[1], fl[2]);  // force on geom2 from geom1
      if (t1) fw = -fw;                                      // force on tool
      const Vec3 pos(c.pos[0], c.pos[1], c.pos[2]);
      f += fw;
      n += (pos - g.tcp.p).cross(fw);
      fnorm_sum += fw.norm();
      ++g.tool_contacts;
      fn += fl[0];
    } else if ((b1 >= first_link_body_ && b1 <= last_link_body_) || (b2 >= first_link_body_ && b2 <= last_link_body_)) {
      if (b1 == 0 || b2 == 0) {
        ++g.link_world_contacts;
        minpen = std::min(minpen, static_cast<double>(c.dist));
      }
    }
  }
  g.tool_contact.f = f;
  g.tool_contact.n = n;
  g.tool_contact_force_norm = f.norm();
  g.tool_normal_force = fn;
  g.min_link_penetration = minpen;
  for (int w = 0; w < kNumSimWarnings; ++w) g.integrity.warning_count[w] = data_->warning[w].number;
  g.integrity.nan_resets = nan_resets_;
  g.integrity.time_discontinuities = time_discontinuities_;
  g.integrity.last_time_gap = last_time_gap_;
  return g;
}

}  // namespace kinetra
