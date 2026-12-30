#include "line_approach/approach.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace line_approach {
namespace {
using V3 = Eigen::Vector3d;
using V2 = Eigen::Vector2d;
constexpr double kPi = 3.14159265358979323846;

double wrap(double a) { return std::remainder(a, 2 * kPi); }
double sq(double x) { return x * x; }
V3 axis(double yaw) { return V3(std::cos(yaw), std::sin(yaw), 0); }
V3 side(double yaw) { return V3(-std::sin(yaw), std::cos(yaw), 0); }

// Speed that still stops within distance d using half of the available acceleration.
double approach_speed(double d, double v_max, double a_max) {
  return std::min({v_max, d, std::sqrt(a_max * d)});
}

// One step towards a resting target. Velocity changes by at most a_max * dt.
template <class V>
void glide(V& p, V& v, V& a, const V& target, double v_max, double a_max, double dt) {
  a.setZero();
  if (!(dt > 0)) return;  // a = dv / dt below
  const V error = target - p;
  const double d = error.norm();
  V dv = (d > 1e-9 ? V(error / d * approach_speed(d, v_max, a_max)) : V(V::Zero())) - v;
  const double limit = a_max * dt;
  if (dv.norm() > limit) dv *= limit / dv.norm();
  a = dv / dt;
  v += dv;
  p += v * dt;
}

void glide(double& p, double& v, double& a, double target, double v_max, double a_max, double dt) {
  using V1 = Eigen::Matrix<double, 1, 1>;
  V1 p1(p), v1(v), a1(a);
  glide<V1>(p1, v1, a1, V1(target), v_max, a_max, dt);
  p = p1[0]; v = v1[0]; a = a1[0];
}

// Variance a scalar random-walk filter settles at when measured every dt seconds.
double steady_variance(double q, double r, double dt = 0.1) {
  const double a = q * dt;
  return 0.5 * (-a + std::sqrt(a * a + 4 * a * r));
}

// One Kalman step for a random-walk state: grow the variance, return the gain, shrink it.
double kalman_gain(double& var, double q, double r, double dt) {
  var += q * dt;
  const double k = var / (var + r);
  var *= 1 - k;
  return k;
}
}  // namespace

const char* name(Phase p) {
  constexpr const char* names[] = {"idle", "search", "align", "ascend", "hover", "retreat", "done"};
  return names[int(p)];
}

const char* name(Reason r) {
  constexpr const char* names[] = {"none", "finished", "no_line", "line_lost", "lateral",
                                   "inconsistent", "corridor", "gap", "fence", "abort",
                                   "takeover", "odometry", "refused", "timeout"};
  return names[int(r)];
}

bool valid_target_gap(const ApproachConfig& c, double gap, const char** why) {
  const char* reason = nullptr;
  if (!std::isfinite(gap)) reason = "gap is not a finite number";
  else if (gap <= c.min_gap + c.gap_margin + c.max_trim_z + c.hover_gap_tol)
    reason = "gap is too close to the minimum gap";
  else if (gap > c.max_target_gap) reason = "gap is above max_target_gap";
  if (why) *why = reason;
  return !reason;
}

Approach::Approach(const ApproachConfig& c) : cfg_(c), gap_goal_(c.target_gap), gap_cmd_(c.target_gap) {
  for (double x : {c.target_gap, c.min_gap, c.max_climb, c.final_climb, c.final_zone, c.max_far,
                   c.max_near, c.max_accel_xy, c.max_accel_z, c.max_yaw_rate, c.max_yaw_accel,
                   c.align_lateral, c.align_yaw, c.align_hold, c.abort_lateral, c.lost_near,
                   c.lost_far, c.max_age, c.search_timeout, c.align_timeout, c.jump_lateral, c.jump_z, c.jump_yaw,
                   c.hover_gap_tol, c.hover_speed_tol, c.hover_trim_boost, c.max_target_gap, c.gap_rate,
                   c.kf_meas_pos, c.kf_proc_pos, c.kf_meas_yaw, c.kf_proc_yaw})
    if (!std::isfinite(x) || x <= 0) throw std::invalid_argument("invalid approach limit");
  if (!(c.cone_base >= 0) || !(c.cone_slope >= 0) || !(c.start_margin >= 0) ||
      !(c.final_slack >= 0) || !(c.fence_retreat_margin >= 0) || !(c.gap_margin >= 0) || !(c.trim_rate >= 0) || !(c.max_trim_xy >= 0) || !(c.max_trim_z >= 0) ||
      !c.robot_top_body.allFinite())
    throw std::invalid_argument("invalid approach margin or robot top offset");
  const char* gap_err = nullptr;
  if (!valid_target_gap(c, c.target_gap, &gap_err))
    throw std::invalid_argument(gap_err);
  if (!c.fence_point.allFinite() || std::abs(c.fence_normal.norm() - 1) > 1e-6 ||
      std::abs(c.fence_normal.z()) > 1e-6)
    throw std::invalid_argument("a vertical fence with a unit normal is required");
}

V3 Approach::top_offset(double yaw) const {
  return cfg_.robot_top_body.x() * axis(yaw) + cfg_.robot_top_body.y() * side(yaw) +
         cfg_.robot_top_body.z() * V3::UnitZ();
}

void Approach::go(Phase phase, double now) {
  phase_ = phase;
  entered_ = aligned_since_ = now;
}

void Approach::retreat(Reason reason, double now) {
  reason_ = reason;
  // Stop sideways motion within the limits, then sink along the corridor already flown.
  const V2 v = sp_.v.head<2>();
  hold_.head<2>() = sp_.p.head<2>() + v * v.norm() / cfg_.max_accel_xy;
  // Keep every retreat inside the fence; on a fence violation pull back by a clear margin.
  const double min_clearance = reason == Reason::fence ? cfg_.fence_retreat_margin : 0.0;
  const double clearance = cfg_.fence_normal.head<2>().dot(
      hold_.head<2>() - cfg_.fence_point.head<2>());
  if (clearance < min_clearance)
    hold_.head<2>() += (min_clearance - clearance) * cfg_.fence_normal.head<2>();
  hold_.z() = std::min(start_z_, sp_.p.z());
  go(Phase::retreat, now);
}

void Approach::release() {
  phase_ = Phase::idle;
  line_.reset();
}

void Approach::observe(const Sighting& s, double now) {
  if (!(s.stamp > sighting_stamp_) || !(s.stamp <= now && now - s.stamp <= cfg_.max_age)) return;
  sighting_stamp_ = s.stamp;
  inconsistent_ = s.inconsistent;
  if (!s.confirmed || !s.foot.allFinite() || !std::isfinite(s.yaw)) return;
  blocked_ = s.corridor_clear ? 0 : blocked_ + 1;
  if (!line_) {
    // Of the two directions along the wire, keep the one closer to the current heading.
    const double yaw = sp_.yaw + std::remainder(s.yaw - sp_.yaw, kPi);
    line_ = Line{s.foot, yaw, s.foot.z(), s.stamp,
                 steady_variance(sq(cfg_.kf_proc_pos), sq(cfg_.kf_meas_pos)),
                 steady_variance(sq(cfg_.kf_proc_pos), sq(cfg_.kf_meas_pos)),
                 steady_variance(sq(cfg_.kf_proc_yaw), sq(cfg_.kf_meas_yaw))};
  } else {
    const double turn = std::remainder(s.yaw - line_->yaw, kPi);
    const V3 d = s.foot - line_->point;
    // A sudden move is a different wire or a localisation jump. Treat it as not seen.
    if (std::abs(side(line_->yaw).dot(d)) > cfg_.jump_lateral || std::abs(d.z()) > cfg_.jump_z ||
        std::abs(turn) > cfg_.jump_yaw) return;
    // The position along the wire follows the sighting. Sideways offset, height and yaw are
    // filtered. A long gap between sightings raises the variance, hence the gain.
    const double dt = std::clamp(s.stamp - line_->stamp, 0.0, 1.0);
    const V3 along = axis(line_->yaw) * axis(line_->yaw).dot(d);
    const V3 across = side(line_->yaw);
    const double k_side = kalman_gain(line_->var_side, sq(cfg_.kf_proc_pos), sq(cfg_.kf_meas_pos), dt);
    const double k_z = kalman_gain(line_->var_z, sq(cfg_.kf_proc_pos), sq(cfg_.kf_meas_pos), dt);
    const double k_yaw = kalman_gain(line_->var_yaw, sq(cfg_.kf_proc_yaw), sq(cfg_.kf_meas_yaw), dt);
    line_->point += along + across * (k_side * across.dot(d)) + V3(0, 0, k_z * d.z());
    line_->yaw = wrap(line_->yaw + k_yaw * turn);
    line_->stamp = s.stamp;
    line_->floor = std::min(line_->point.z(), s.foot.z());
  }
  seen_ = now;  // time without a usable result, so latency alone never counts as a loss
  ++sightings_;
}

ApproachOutput Approach::update(const ApproachInput& in) {
  ApproachOutput out;
  const bool rising = in.start && !last_start_;
  last_start_ = in.start;
  const auto report = [&] {
    out.phase = phase_;
    out.target_gap = gap_cmd_;
    out.reason = reason_;
    out.active = phase_ != Phase::idle;
    out.setpoint = sp_;
    return out;
  };
  const auto stop = [&](Reason reason) {
    release();
    reason_ = reason;
    return report();
  };
  const double now = in.stamp;
  // Pilot first, whatever the clock says. Nothing below may run once the pilot has the vehicle.
  if (in.takeover) return phase_ == Phase::idle ? report() : stop(Reason::takeover);
  if (!std::isfinite(now) || now <= last_) return report();
  const double dt = std::min(now - last_, 0.05);
  last_ = now;
  const bool vehicle_ok = in.odometry_ok && in.vehicle.p.allFinite() &&
                          in.vehicle.v.allFinite() && in.vehicle.R.isUnitary(1e-3);
  if (!vehicle_ok) return phase_ == Phase::idle ? report() : stop(Reason::odometry);

  // Hover height: accept a valid request, then slide the commanded gap towards it. Nothing here
  // touches the gap, fence, ceiling or retreat checks, which always use the measured geometry.
  if (std::isfinite(in.target_gap) && valid_target_gap(cfg_, in.target_gap)) gap_goal_ = in.target_gap;
  if (phase_ == Phase::idle) gap_cmd_ = gap_goal_;
  else gap_cmd_ += std::clamp(gap_goal_ - gap_cmd_, -cfg_.gap_rate * dt, cfg_.gap_rate * dt);

  const V3& fence = cfg_.fence_normal;
  if (phase_ == Phase::idle) {
    if (!rising) return report();
    const auto& r = in.reference;
    if (!r.p.allFinite() || !r.v.allFinite() || !std::isfinite(r.yaw) ||
        !std::isfinite(r.yaw_rate) || (r.p - in.vehicle.p).norm() > 0.5 || r.v.norm() > 1.0 ||
        fence.dot(r.p - cfg_.fence_point) < 0) return stop(Reason::refused);
    sp_ = r;
    sp_.a.setZero();
    line_.reset();
    trim_.setZero();
    sighting_stamp_ = -1;
    sightings_ = blocked_ = 0;
    inconsistent_ = false;
    reason_ = Reason::none;
    hold_.head<2>() = r.p.head<2>() + r.v.head<2>() * r.v.head<2>().norm() / cfg_.max_accel_xy;
    hold_.z() = r.p.z() + r.v.z() * std::abs(r.v.z()) / cfg_.max_accel_z;
    start_z_ = hold_.z();
    go(Phase::search, now);
  }
  if (in.sighting && phase_ != Phase::retreat && phase_ != Phase::done) observe(*in.sighting, now);

  const V3 top_offset_world = in.vehicle.R * cfg_.robot_top_body;
  const V3 top = in.vehicle.p + top_offset_world;
  // Never relax the hard ceiling when tilted (or leveling out would eat into min_gap),
  // while still tightening it if an off-center robot top tilts higher than level.
  const double safe_top_z = std::max(cfg_.robot_top_body.z(), top_offset_world.z());
  const double heading = std::atan2(in.vehicle.R(1, 0), in.vehicle.R(0, 0));
  if (line_) {
    out.gap = line_->point.z() - top.z();
    out.lateral = side(line_->yaw).dot(line_->point - top);
    out.yaw_error = wrap(line_->yaw - heading);
  }

  // Transitions.
  const bool near = phase_ == Phase::ascend || phase_ == Phase::hover;
  const bool flying = near || phase_ == Phase::search || phase_ == Phase::align;
  const double unseen = now - seen_ - 1e-6;
  if (flying && in.abort) {
    retreat(Reason::abort, now);
  } else if (flying && fence.dot(in.vehicle.p - cfg_.fence_point) < 0) {
    retreat(Reason::fence, now);
  } else if (near) {
    if (inconsistent_) retreat(Reason::inconsistent, now);
    else if (unseen > cfg_.lost_near) retreat(Reason::line_lost, now);
    else if (blocked_ >= 2) retreat(Reason::corridor, now);
    else if (std::abs(out.lateral) > cfg_.abort_lateral) retreat(Reason::lateral, now);
    else if (line_->floor - top.z() < cfg_.min_gap + cfg_.gap_margin) retreat(Reason::gap, now);
    else if (phase_ == Phase::hover && in.finish) retreat(Reason::finished, now);
    else if (phase_ == Phase::ascend && std::abs(out.gap - gap_cmd_) < cfg_.hover_gap_tol &&
             std::abs(sp_.v.z()) < cfg_.hover_speed_tol) go(Phase::hover, now);
  } else if (phase_ == Phase::search) {
    if (line_ && sightings_ >= 3 && unseen < cfg_.lost_near) {
      // Starting level with or above the hover height means the survey or map is wrong.
      if (out.gap < std::max(gap_cmd_, gap_goal_) + cfg_.start_margin) retreat(Reason::refused, now);
      else {
        hold_ = sp_.p;  // station along the wire
        go(Phase::align, now);
      }
    } else if (now - entered_ > cfg_.search_timeout) {
      retreat(Reason::no_line, now);
    }
  } else if (phase_ == Phase::align) {
    if (unseen > cfg_.lost_far) {
      line_.reset();
      sightings_ = 0;
      hold_.head<2>() = sp_.p.head<2>() + sp_.v.head<2>() * sp_.v.head<2>().norm() / cfg_.max_accel_xy;
      hold_.z() = start_z_;
      go(Phase::search, now);
    } else if (now - entered_ > cfg_.align_timeout) {
      retreat(blocked_ ? Reason::corridor : Reason::timeout, now);
    } else if (std::abs(out.lateral) > cfg_.align_lateral || std::abs(out.yaw_error) > cfg_.align_yaw ||
               blocked_ || inconsistent_ || unseen > cfg_.lost_near) {
      aligned_since_ = now;
    } else if (now - aligned_since_ >= cfg_.align_hold) {
      go(Phase::ascend, now);
    }
  } else if (phase_ == Phase::retreat && (sp_.p - hold_).norm() < 0.02 && sp_.v.norm() < 0.02) {
    go(Phase::done, now);
  }

  // Targets. px4ctrl has no integral action, so trim_ learns the standing offset of the
  // robot top (wind, thrust error, tilt) and shifts the target by it.
  const bool guided = phase_ == Phase::align || phase_ == Phase::ascend || phase_ == Phase::hover;
  V3 target = hold_;
  double yaw_target = sp_.yaw, climb = cfg_.max_climb, travel = cfg_.max_near;
  double ceiling = std::numeric_limits<double>::infinity();
  if (line_)
    ceiling = line_->floor - cfg_.min_gap - cfg_.gap_margin - safe_top_z;
  if (guided) {
    // Use the level yaw-only offset for feedforward centre/height so dynamic roll/pitch
    // accelerations do not create non-minimum-phase feedback on an elevated robot top;
    // trim_ smoothly absorbs any sustained wind tilt so top still settles with zero error.
    const V3 level_top = top_offset(sp_.yaw);
    const V3 offset = sp_.p + level_top - trim_ - top;
    // At hover the horizontal tracking offset is dominated by disturbances.
    // Follow a changing crosswind faster, without increasing the vertical gain.
    const double xy_rate = phase_ == Phase::hover ? cfg_.hover_trim_boost * cfg_.trim_rate : cfg_.trim_rate;
    trim_.head<2>() += std::min(1.0, xy_rate * dt) * offset.head<2>();
    trim_.z() += cfg_.trim_rate * dt * offset.z();
    if (trim_.head<2>().norm() > cfg_.max_trim_xy)
      trim_.head<2>() *= cfg_.max_trim_xy / trim_.head<2>().norm();
    trim_.z() = std::clamp(trim_.z(), -cfg_.max_trim_z, cfg_.max_trim_z);
    const V3 u = axis(line_->yaw);
    const V3 above = line_->point + u * u.dot(hold_ - line_->point);
    const V3 centre = above - level_top;
    target.head<2>() = centre.head<2>() + trim_.head<2>();
    yaw_target = line_->yaw;
    if (phase_ == Phase::align) {
      travel = cfg_.max_far;
      target.z() = start_z_ + trim_.z();
    } else {
      target.z() = line_->point.z() - gap_cmd_ - level_top.z() + trim_.z();
      // Slow to final_climb before the last metre begins, with room for estimate error and lag.
      const double left = target.z() - sp_.p.z() - cfg_.final_zone - cfg_.final_slack;
      climb = left > 0 ? std::min(cfg_.max_climb, std::sqrt(cfg_.final_climb * cfg_.final_climb +
                                                          cfg_.max_accel_z * left))
                       : cfg_.final_climb;
      // Approach cone: stop climbing, not abort, while the offset exceeds what the height allows.
      const double cone = std::min(cfg_.abort_lateral,
                                   cfg_.cone_base + cfg_.cone_slope * std::max(0.0, out.gap - gap_cmd_));
      if (phase_ == Phase::ascend && (std::abs(out.lateral) > cone || blocked_))
        target.z() = std::min(target.z(), sp_.p.z());
    }
    if (fence.dot(target - cfg_.fence_point) < 0) {
      retreat(Reason::fence, now);
      target = hold_;
      yaw_target = sp_.yaw;
      climb = cfg_.max_climb;
      travel = cfg_.max_near;
    }
  }
  if (target.z() < sp_.p.z()) climb = cfg_.max_climb;
  target.z() = std::min(target.z(), ceiling);

  V2 p = sp_.p.head<2>(), v = sp_.v.head<2>(), a = V2::Zero();
  glide<V2>(p, v, a, target.head<2>(), travel, cfg_.max_accel_xy, dt);
  sp_.p.head<2>() = p; sp_.v.head<2>() = v; sp_.a.head<2>() = a;
  glide(sp_.p.z(), sp_.v.z(), sp_.a.z(), target.z(), climb, cfg_.max_accel_z, dt);
  double yaw_rate = sp_.yaw_rate, yaw_accel = 0, yaw = 0;
  glide(yaw, yaw_rate, yaw_accel, wrap(yaw_target - sp_.yaw), cfg_.max_yaw_rate,
        cfg_.max_yaw_accel, dt);
  sp_.yaw = wrap(sp_.yaw + yaw);
  sp_.yaw_rate = yaw_rate;

  // Last gate before publishing. It overrides smoothness and does not depend on tuning.
  if (sp_.p.z() > ceiling) {
    sp_.p.z() = ceiling;
    sp_.v.z() = std::min(sp_.v.z(), 0.0);
    sp_.a.z() = std::min(sp_.a.z(), 0.0);
    out.limited = true;
  }
  const double outside = fence.dot(sp_.p - cfg_.fence_point);
  if (outside < 0) {
    sp_.p -= outside * fence;
    sp_.v -= std::min(0.0, fence.dot(sp_.v)) * fence;
    sp_.a -= std::min(0.0, fence.dot(sp_.a)) * fence;
    out.limited = true;
  }
  return report();
}

Handover::Handover(const Setpoint& from, const Setpoint& to) {
  offset_.p = from.p - to.p;
  offset_.v = from.v - to.v;
  offset_.yaw = wrap(from.yaw - to.yaw);
  offset_.yaw_rate = from.yaw_rate - to.yaw_rate;
}

Setpoint Handover::step(const Setpoint& to, double dt) {
  glide<V3>(offset_.p, offset_.v, offset_.a, V3::Zero(), 0.3, 0.3, dt);
  double yaw_accel = 0;
  glide(offset_.yaw, offset_.yaw_rate, yaw_accel, 0.0, 0.3, 0.5, dt);
  Setpoint out = to;
  out.p += offset_.p;
  out.v += offset_.v;
  out.a += offset_.a;
  out.yaw = wrap(to.yaw + offset_.yaw);
  out.yaw_rate += offset_.yaw_rate;
  return out;
}

bool Handover::settled() const {
  return offset_.p.norm() < 1e-3 && offset_.v.norm() < 2e-3 && std::abs(offset_.yaw) < 2e-3 &&
         std::abs(offset_.yaw_rate) < 2e-3;
}

}  // namespace line_approach
