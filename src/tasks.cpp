#include "kinetra/tasks.hpp"

namespace kinetra {

namespace {
double slewTo(double cur, double target, double a_max, double dt, double& acc_out) {
  const double d = target - cur, m = a_max * dt;
  const double nv = cur + std::max(-m, std::min(m, d));
  acc_out = (nv - cur) / dt;
  return nv;
}
Reference baseRef(const Pose& x, const Vec3& v, const Vec3& a, const VecN& q_null) {
  Reference r;
  r.x = x;
  r.v.head<3>() = v;
  r.a.head<3>() = a;
  r.q_null = q_null;
  return r;
}
}  // namespace

void PoseMove::sample(double t, Pose& x, Vec6& v, Vec6& acc) const {
  double s, sd, sdd;
  minJerk(t / T, s, sd, sdd);
  x = interpolate(a, b, s);
  const Vec3 dp = b.p - a.p;
  const Vec3 w = so3Log(a.R.transpose() * b.R);
  // rotation axis in world: R_a * w
  const Vec3 ww = a.R * w;
  v << dp * (sd / T), ww * (sd / T);
  acc << dp * (sdd / (T * T)), ww * (sdd / (T * T));
}

// ---------------------------------------------------------------------------------------------------
Reference TrackingTask::update(const TaskContext& c) {
  Reference r;
  const JointSample js = tab_.jointAt(c.t);
  const CartesianSample cs = tab_.cartAt(c.t);
  r.q = js.q; r.qd = js.qd; r.qdd = js.qdd;
  r.x = cs.x; r.v = cs.v; r.a = cs.a;
  r.q_null = q_null_;
  r.R_c = Mat3::Identity();
  r.select = Vec6::Ones();
  if (c.t > tab_.duration() + settle_) done_ = true;
  return r;
}

Reference JointTrajectoryTask::update(const TaskContext& c) {
  Reference r;
  const JointSample js = tr_.sample(c.t);
  r.q = js.q; r.qd = js.qd; r.qdd = js.qdd;
  const FkResult fk = c.kin->forward(js.q);
  const Jac6N J = c.kin->jacobian(fk);
  r.x = fk.tcp;
  r.v = J * js.qd;
  r.a = J * js.qdd + c.kin->jacobianDot(js.q, js.qd) * js.qd;
  r.q_null = js.q;
  r.select = Vec6::Ones();
  if (c.t > tr_.duration() + settle_) done_ = true;
  return r;
}

// ---------------------------------------------------------------------------------------------------
SurfaceTask::SurfaceTask(const SurfaceTaskConfig& cfg) : cfg_(cfg), sm_(cfg.sm) {
  F_ = surfaceFrame(cfg.tilt_deg);
  n_ = F_.R.col(2);
  R_tool_ = F_.R * rotY(kPi);  // tool z into the surface; roll matches the robot home orientation
  path_len_ = 2 * kPi * cfg.circle_radius * cfg.laps;
}

Vec3 SurfaceTask::pathPoint(double s) const {
  const double th = s / cfg_.circle_radius;
  const Vec3 e1 = F_.R.col(0), e2 = F_.R.col(1);
  return F_.p + cfg_.circle_radius * (std::cos(th) * e1 + std::sin(th) * e2);
}

void SurfaceTask::begin(const TaskContext& c) {
  start_ = c.tcp;
  sm_.reset();
  n_ref_ = cfg_.approach_clearance;
  const Pose goal(R_tool_, pathPoint(0) + cfg_.approach_clearance * n_);
  reposition_.a = start_;
  reposition_.b = goal;
  const double dl = (goal.p - start_.p).norm();
  const double da = so3Log(start_.R.transpose() * goal.R).norm();
  reposition_.T = std::max(2.0, 1.875 * std::max(dl / 0.2, da / 0.8));
  phase_ = Phase::Reposition;
}

Reference SurfaceTask::update(const TaskContext& c) {
  const double dt = c.dt;
  const double t = c.t;
  Reference r;
  if (phase_ == Phase::Reposition) {
    Pose x; Vec6 v, a;
    reposition_.sample(std::min(t, reposition_.T), x, v, a);
    if (t >= reposition_.T) { v.setZero(); a.setZero(); }
    r = baseRef(x, v.head<3>(), a.head<3>(), cfg_.q_null);
    r.x = x;
    r.v = v; r.a = a;
    r.R_c = F_.R;
    if (t >= reposition_.T + 0.3) { phase_ = Phase::Approach; v_prev_.setZero(); }
    return r;
  }

  const double n_meas = (c.tcp.p - F_.p).dot(n_);
  const Wrench& w = c.est->wrench;
  const bool path_done = s_ >= path_len_ - 1e-9;

  ContactSmInput in;
  in.t = t;
  in.request_contact = !path_done;
  in.in_contact = c.est->in_contact;
  in.normal_force = w.f.dot(n_);
  in.f_des = cfg_.f_des;
  const ContactState prev = sm_.output().state;
  const ContactSmOutput& so = sm_.update(in, dt);
  const ContactState st = so.state;
  if (st == ContactState::Fault) {
    status_ = TaskStatus::Failed;
    cause_ = TaskFailure::ContactStateMachineFault;
    reason_ = "contact state machine fault (force limit / acquisition timeout / recoveries exhausted)";
  }
  if (st == ContactState::ContactAcquisition && prev != ContactState::ContactAcquisition && prev != ContactState::ContactLoss) {
    n_ref_ = n_meas;  // anchor the normal position reference where contact was made
    vn_ = 0;
    acquired_ = true;
  }
  if (prev == ContactState::Recovery && st == ContactState::Approach) acquired_ = false;

  // normal reference motion (velocity-slewed => continuous velocity, bounded acceleration)
  double vn_target = 0;
  if (st == ContactState::Approach || st == ContactState::FreeMotion) vn_target = path_done ? cfg_.retreat_speed : -cfg_.descend_speed;
  if (st == ContactState::Recovery) { vn_target = cfg_.retreat_speed; if (n_ref_ < n_meas) n_ref_ = n_meas; }
  if (path_done && st != ContactState::Fault) vn_target = cfg_.retreat_speed;
  if (path_done && n_ref_ >= cfg_.approach_clearance) vn_target = 0;
  double an = 0;
  if (st == ContactState::ContactAcquisition || st == ContactState::StableContact || st == ContactState::ContactLoss) vn_target = 0;
  vn_ = slewTo(vn_, vn_target, 0.5, dt, an);
  n_ref_ += vn_ * dt;
  if (st == ContactState::Approach && n_ref_ < -0.03) n_ref_ = -0.03;

  // tangential progress only in StableContact
  const bool advance = (st == ContactState::StableContact) && !path_done;
  double as = 0;
  sdot_ = slewTo(sdot_, advance ? cfg_.tangential_speed : 0.0, 0.1, dt, as);
  if (advance && t_track_start_ < 0) t_track_start_ = t;
  s_ = std::min(path_len_, s_ + sdot_ * dt);
  if (path_done && sdot_ < 1e-9) { sdot_ = 0; as = 0; }

  const double th = s_ / cfg_.circle_radius;
  const Vec3 tang_dir = -std::sin(th) * F_.R.col(0) + std::cos(th) * F_.R.col(1);
  const Vec3 centripetal = -(std::cos(th) * F_.R.col(0) + std::sin(th) * F_.R.col(1));
  const Vec3 v_t = sdot_ * tang_dir;
  const Vec3 a_t = as * tang_dir + (sdot_ * sdot_ / cfg_.circle_radius) * centripetal;

  f_cmd_ = cfg_.force_control ? cfg_.f_des * so.f_scale : 0.0;
  double n_pos = n_ref_;
  if (!cfg_.force_control && so.f_scale > 0) n_pos = n_ref_ - cfg_.f_des * so.f_scale / cfg_.impedance_kz;  // open-loop push via offset
  const Vec3 p_ref = pathPoint(s_) + n_pos * n_;
  r = baseRef(Pose(R_tool_, p_ref), v_t + vn_ * n_, a_t + an * n_, cfg_.q_null);
  r.R_c = F_.R;
  r.select = Vec6::Ones();
  r.select[2] = cfg_.force_control ? (1.0 - so.force_weight) : 1.0;
  r.f_des.setZero();
  r.f_des[2] = f_cmd_;

  if (path_done && sdot_ == 0) {
    phase_ = Phase::Retreat;
    if (n_meas > 0.03 && status_ == TaskStatus::Running) status_ = TaskStatus::Succeeded;
  } else {
    switch (st) {
      case ContactState::Approach: case ContactState::FreeMotion: phase_ = Phase::Approach; break;
      case ContactState::ContactAcquisition: phase_ = Phase::Contact; break;
      case ContactState::StableContact: phase_ = advance ? Phase::Track : Phase::Hold; break;
      case ContactState::Recovery: phase_ = Phase::Retreat; break;
      case ContactState::ContactLoss: phase_ = Phase::Contact; break;
      case ContactState::Fault: phase_ = Phase::Fault; break;
    }
  }
  return r;
}

// ---------------------------------------------------------------------------------------------------
void PegTask::begin(const TaskContext& c) {
  start_ = c.tcp;
  R_tool_ = cfg_.nominal_hole.R * rotY(kPi);
  const Vec3 zh = cfg_.nominal_hole.R.col(2);
  const Pose goal(R_tool_, cfg_.nominal_hole.p + cfg_.pre_height * zh);
  reposition_.a = start_;
  reposition_.b = goal;
  const double dl = (goal.p - start_.p).norm();
  const double da = so3Log(start_.R.transpose() * goal.R).norm();
  reposition_.T = std::max(2.0, 1.875 * std::max(dl / 0.2, da / 0.8));
  phase_ = Phase::Reposition;
  cstate_ = ContactState::FreeMotion;
}

Reference PegTask::update(const TaskContext& c) {
  const double dt = c.dt, t = c.t;
  const Mat3& Rh = cfg_.nominal_hole.R;
  const Vec3 zh = Rh.col(2);
  Reference r;
  if (phase_ == Phase::Reposition) {
    Pose x; Vec6 v, a;
    reposition_.sample(std::min(t, reposition_.T), x, v, a);
    if (t >= reposition_.T) { v.setZero(); a.setZero(); }
    r = baseRef(x, v.head<3>(), a.head<3>(), cfg_.q_null);
    r.v = v; r.a = a;
    r.R_c = Rh;
    if (t >= reposition_.T + 0.3) {
      enter(Phase::Approach, t);
      z_ref_ = cfg_.pre_height;
      lat_ref_ = c.tcp.p - cfg_.nominal_hole.p;
      lat_ref_ -= lat_ref_.dot(zh) * zh;
      vz_ = 0;
      cstate_ = ContactState::Approach;
    }
    return r;
  }

  const Vec3 rel = c.tcp.p - cfg_.nominal_hole.p;
  const double n_h = rel.dot(zh);
  const Vec3 lat_meas = rel - n_h * zh;
  const Wrench& we = c.est->wrench;
  const double fz = we.f.dot(zh);  // env-on-robot force along the hole axis (positive when pushing the peg out)
  double az = 0;
  double vz_target = 0, w_target = 0, f_target = 0;
  Vec3 lat_target = Vec3::Zero();
  Vec6 sc = Vec6::Ones();

  if (status_ == TaskStatus::Running && we.f.norm() > cfg_.force_limit) {
    status_ = TaskStatus::Failed;
    cause_ = TaskFailure::ForceLimitExceeded;
    reason_ = "estimated contact force exceeded task limit";
    phase_ = Phase::Fault;
    cstate_ = ContactState::Fault;
  }

  switch (phase_) {
    case Phase::Approach:
      vz_target = -cfg_.descend_speed;
      lat_target = lat_center_;
      if (c.est->in_contact) {
        if (n_h <= -cfg_.hole_depth * cfg_.success_depth_frac) {
          enter(Phase::Hold, t);  // entered the hole without rim contact; already deep enough
          z_ref_ = n_h;
          z_contact_ = n_h;
          vz_ = 0;
          vz_target = 0;
          cstate_ = ContactState::StableContact;
        } else {
          enter(Phase::Contact, t);
          z_ref_ = n_h;
          z_contact_ = n_h;
          vz_ = 0;
          cstate_ = ContactState::ContactAcquisition;
        }
      }
      break;
    case Phase::Contact:
      vz_target = 0; w_target = 1; f_target = cfg_.f_push;
      lat_target = lat_ref_;
      if (n_h <= -cfg_.hole_depth * cfg_.success_depth_frac) {
        enter(Phase::Hold, t);
      } else if (!c.est->in_contact && t - phase_t0_ > 0.1) { enter(Phase::Approach, t); cstate_ = ContactState::Approach; }
      else if (t - phase_t0_ > 0.3) {
        enter(Phase::Search, t);
        spiral_r_ = 0;
        spiral_theta_ = retries_ * 2.399963;
        cstate_ = ContactState::StableContact;
        prog_z_ = n_h; prog_t_ = t;
      }
      break;
    case Phase::Search: {
      w_target = 1; f_target = cfg_.f_push;
      const double rr = std::max(spiral_r_, 0.0015);
      spiral_theta_ += cfg_.spiral_speed / rr * dt;
      spiral_r_ = cfg_.spiral_pitch * spiral_theta_ / (2 * kPi) - cfg_.spiral_pitch * retries_ * 2.399963 / (2 * kPi);
      spiral_r_ = std::max(0.0, spiral_r_);
      lat_target = lat_center_ + spiral_r_ * (std::cos(spiral_theta_) * Rh.col(0) + std::sin(spiral_theta_) * Rh.col(1));
      auto beginInsert = [&] {
        enter(Phase::Insert, t);
        z_ref_ = n_h;
        vz_ = 0;
        prog_z_ = n_h;
        prog_t_ = t;
        lat_ref_ = lat_meas;  // comply around where the peg entered the hole
      };
      if (n_h <= -cfg_.hole_depth * cfg_.success_depth_frac) {
        beginInsert();  // deep in the hole; Insert/Hold will finish
      } else if (n_h < z_contact_ - cfg_.drop_detect) {
        beginInsert();
      } else if (spiral_r_ > cfg_.spiral_r_max) {
        if (++retries_ > cfg_.max_retries) { status_ = TaskStatus::Failed; cause_ = TaskFailure::SearchExhausted; reason_ = "hole not found: spiral search exhausted"; phase_ = Phase::Fault; cstate_ = ContactState::Fault; }
        else { enter(Phase::Retreat, t); cstate_ = ContactState::Recovery; }
      }
      break;
    }
    case Phase::Insert:
      // Once the peg has entered the hole, descend under position control at bounded speed.
      // Pure force control along z has no equilibrium before the bottom stop and accelerates the
      // peg into the base. Low lateral stiffness lets the fixture walls centre the peg.
      w_target = 0; f_target = 0;
      vz_target = -cfg_.insert_speed;
      lat_target = lat_ref_;
      sc[0] = sc[1] = cfg_.lateral_stiffness_scale;
      sc[3] = sc[4] = cfg_.lateral_stiffness_scale;
      if (n_h < prog_z_ - cfg_.stall_progress) { prog_z_ = n_h; prog_t_ = t; }
      if (n_h <= -cfg_.hole_depth * cfg_.success_depth_frac) {
        enter(Phase::Hold, t);
        z_ref_ = n_h;  // hold the achieved depth under position control
        vz_ = 0;
      } else if (t - prog_t_ > cfg_.stall_window) {
        if (++retries_ > cfg_.max_retries) { status_ = TaskStatus::Failed; cause_ = TaskFailure::InsertionStalled; reason_ = "jam: insertion stalled, retries exhausted"; phase_ = Phase::Fault; cstate_ = ContactState::Fault; }
        else { enter(Phase::Retreat, t); cstate_ = ContactState::Recovery; }
      }
      break;
    case Phase::Hold:
      w_target = 0; f_target = 0; vz_target = 0;
      lat_target = lat_ref_;
      sc[0] = sc[1] = cfg_.lateral_stiffness_scale;
      sc[3] = sc[4] = cfg_.lateral_stiffness_scale;
      if (n_h > -cfg_.hole_depth * cfg_.success_depth_frac + 0.001) {
        // Lost depth during hold: resume controlled insertion rather than latching success.
        enter(Phase::Insert, t);
        z_ref_ = n_h;
        vz_ = 0;
        prog_z_ = n_h;
        prog_t_ = t;
      } else if (t - phase_t0_ > 0.4) {
        status_ = TaskStatus::Succeeded;
        phase_ = Phase::Done;
      }
      break;
    case Phase::Retreat:
      vz_target = 0.03;
      lat_target = lat_center_;
      if (n_h > z_contact_ + 0.006 || n_h > cfg_.pre_height * 0.5) {
        enter(Phase::Approach, t);
        cstate_ = ContactState::Approach;
        z_ref_ = std::max(z_ref_, n_h);
        vz_ = 0;
      }
      break;
    default:
      break;
  }

  if (status_ != TaskStatus::Running) { vz_target = 0; w_target = 0; f_target = 0; }
  w_ = std::max(0.0, std::min(1.0, w_ + ((w_target > w_) ? 1.0 : -1.0) * std::min(std::abs(w_target - w_), dt / 0.15)));
  f_cmd_ = f_target * w_;
  if (phase_ == Phase::Retreat && z_ref_ < n_h) z_ref_ = n_h;
  vz_ = slewTo(vz_, vz_target, 0.5, dt, az);
  z_ref_ += vz_ * dt;

  // lateral reference follows its target at a bounded speed
  Vec3 dl = lat_target - lat_ref_;
  const double vmax = std::max(0.002, 1.5 * cfg_.spiral_speed);
  const double dmax = vmax * dt;
  Vec3 vlat = Vec3::Zero();
  if (dl.norm() > dmax) { lat_ref_ += dl.normalized() * dmax; vlat = dl.normalized() * vmax; }
  else lat_ref_ = lat_target;

  const Vec3 p_ref = cfg_.nominal_hole.p + lat_ref_ + z_ref_ * zh;
  const Vec3 v_ref = vlat + vz_ * zh;
  const Vec3 a_ref = (v_ref - v_prev_) / dt;
  v_prev_ = v_ref;
  r = baseRef(Pose(R_tool_, p_ref), v_ref, a_ref.cwiseMin(Vec3::Constant(5.0)).cwiseMax(Vec3::Constant(-5.0)), cfg_.q_null);
  r.R_c = Rh;
  r.select = Vec6::Ones();
  r.select[2] = 1.0 - w_;
  r.f_des.setZero();
  r.f_des[2] = f_cmd_;
  r.stiffness_scale = sc;
  (void)fz;
  return r;
}

}  // namespace kinetra
