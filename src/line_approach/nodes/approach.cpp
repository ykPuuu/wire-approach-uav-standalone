// Runs the approach controller at 100 Hz. Publishes setpoints only while it is active.
#include "pilot.hpp"
#include "setpoint_msg.hpp"
#include "line_approach/ros_convert.hpp"
#include <line_approach/ApproachStatus.h>
#include <line_approach/LineCandidates.h>
#include <line_approach/LineSighting.h>
#include <line_approach/LineTarget.h>
#include <line_approach/SelectLine.h>
#include <line_approach/SetTargetGap.h>
#include <std_msgs/Empty.h>
#include <std_srvs/Trigger.h>
#include <cmath>
#include <map>

using namespace line_approach;
using namespace line_approach::timing;
using quadrotor_msgs::PositionCommand;

namespace {
ApproachConfig load(ros::NodeHandle& nh) {
  ApproachConfig c;
  std::string path;
  if (!nh.getParam("config", path)) throw std::invalid_argument("~config is required");
  const Config det = load_config(path);
  bool imu_is_body = false, odom_is_imu = false;
  nh.param("imu_is_body", imu_is_body, false);
  nh.param("odom_is_imu", odom_is_imu, false);
  if (imu_is_body && det.has_body_from_imu && !det.body_from_imu.isApprox(Pose::Identity(), 1e-6))
    throw std::invalid_argument("imu_is_body:=true conflicts with non-identity imu_*_body in config");
  if (odom_is_imu && !(imu_is_body || det.has_body_from_imu))
    throw std::invalid_argument("odom_is_imu:=true requires imu_is_body:=true or imu_*_body in config");
  // px4ctrl, traj_server and command_mux all control the ~odom frame directly.
  // When ~odom is the IMU frame, attitude must already be body-aligned (via PX4 SENS_BOARD_ROT),
  // and robot_top_body is shifted by the IMU-to-body translation into the controlled odom frame.
  if (odom_is_imu) {
    if (!det.body_from_imu.linear().isApprox(Eigen::Matrix3d::Identity(), 1e-6))
      throw std::invalid_argument("odom_is_imu:=true with rotated imu_rotation_body is incompatible with px4ctrl; align PX4 SENS_BOARD_ROT");
    c.robot_top_body = det.body_from_imu.inverse() * det.robot_top_body;
  } else {
    c.robot_top_body = det.robot_top_body;  // one source for both nodes
  }
  const std::map<std::string, double*> scalars{
      {"target_gap", &c.target_gap}, {"min_gap", &c.min_gap}, {"gap_margin", &c.gap_margin},
      {"max_climb", &c.max_climb}, {"final_climb", &c.final_climb}, {"final_zone", &c.final_zone},
      {"max_far", &c.max_far}, {"max_near", &c.max_near}, {"max_accel_xy", &c.max_accel_xy},
      {"max_accel_z", &c.max_accel_z}, {"max_yaw_rate", &c.max_yaw_rate},
      {"max_yaw_accel", &c.max_yaw_accel}, {"align_lateral", &c.align_lateral},
      {"align_yaw", &c.align_yaw}, {"align_hold", &c.align_hold},
      {"abort_lateral", &c.abort_lateral}, {"lost_near", &c.lost_near}, {"lost_far", &c.lost_far},
      {"max_age", &c.max_age}, {"search_timeout", &c.search_timeout},
      {"align_timeout", &c.align_timeout}, {"trim_rate", &c.trim_rate},
      {"max_trim_xy", &c.max_trim_xy}, {"max_trim_z", &c.max_trim_z},
      {"jump_lateral", &c.jump_lateral}, {"jump_z", &c.jump_z}, {"jump_yaw", &c.jump_yaw},
      {"cone_base", &c.cone_base}, {"cone_slope", &c.cone_slope},
      {"hover_gap_tol", &c.hover_gap_tol}, {"hover_speed_tol", &c.hover_speed_tol},
      {"start_margin", &c.start_margin}, {"final_slack", &c.final_slack},
      {"hover_trim_boost", &c.hover_trim_boost},
      {"fence_retreat_margin", &c.fence_retreat_margin},
      {"max_target_gap", &c.max_target_gap}, {"gap_rate", &c.gap_rate},
      {"kf_meas_pos", &c.kf_meas_pos}, {"kf_proc_pos", &c.kf_proc_pos},
      {"kf_meas_yaw", &c.kf_meas_yaw}, {"kf_proc_yaw", &c.kf_proc_yaw}};
  // A misspelt safety limit must not fall back to its default unnoticed.
  XmlRpc::XmlRpcValue all;
  if (!nh.getParam("approach", all) || all.getType() != XmlRpc::XmlRpcValue::TypeStruct)
    throw std::invalid_argument("~approach parameters are required, including the fence");
  for (auto& entry : all) {
    const std::string key = "approach/" + entry.first;
    const auto scalar = scalars.find(entry.first);
    std::vector<double> v;
    if (scalar != scalars.end()) {
      if (!nh.getParam(key, *scalar->second)) throw std::invalid_argument(key + " must be a number");
    } else if (entry.first == "fence_point" || entry.first == "fence_normal") {
      if (!nh.getParam(key, v) || v.size() != 3) throw std::invalid_argument(key + " needs three numbers");
      (entry.first == "fence_point" ? c.fence_point : c.fence_normal) = Eigen::Vector3d(v[0], v[1], v[2]);
    } else {
      throw std::invalid_argument("unknown parameter " + key);
    }
  }
  if (!nh.hasParam("approach/fence_point") || !nh.hasParam("approach/fence_normal"))
    throw std::invalid_argument("fence_point and fence_normal must be surveyed on site");
  return c;
}

class Node {
 public:
  explicit Node(ros::NodeHandle nh)
      : nh_(nh), cfg_(load(nh)), control_(cfg_), pilot_(nh_) {
    bool imu_is_body = false;
    nh_.param("imu_is_body", imu_is_body, false);
    nh_.param("odom_is_imu", odom_is_imu_, false);
    allow_odom_imu_ = imu_is_body || odom_is_imu_;
    double lead_s = 0.015;
    nh_.param("max_clock_lead", lead_s, 0.015);
    if (!std::isfinite(lead_s) || lead_s < 0.0 || lead_s > 0.2)
      throw std::invalid_argument("max_clock_lead must be in [0, 0.2] s");
    const Ns lead = std::llround(lead_s * 1e9);
    odom_time_.set_lead(lead);
    sighting_time_.set_lead(lead);
    sent_time_.set_lead(lead);
    cmd_pub_ = nh_.advertise<PositionCommand>("cmd", 1);
    status_pub_ = nh_.advertise<ApproachStatus>("status", 10);
    reset_pub_ = nh_.advertise<std_msgs::Empty>("reset_detector", 1);
    // Latched, so a restarted detector learns the current choice.
    target_pub_ = nh_.advertise<LineTarget>("target", 1, true);
    candidates_sub_ = nh_.subscribe("candidates", 1, &Node::candidates, this);
    const Config det = load_config(nh_.param<std::string>("config", ""));
    default_target_.foot.x = det.prior_world.x();
    default_target_.foot.y = det.prior_world.y();
    default_target_.foot.z = det.prior_world.z();
    default_target_.yaw = det.prior_yaw;
    const auto hints = ros::TransportHints().tcpNoDelay();
    odom_sub_ = nh_.subscribe("odom", 2, &Node::odom, this, hints);
    sighting_sub_ = nh_.subscribe("sighting", 5, &Node::sighting, this, hints);
    sent_sub_ = nh_.subscribe("sent", 1, &Node::sent, this, hints);
    start_ = nh_.advertiseService("start", &Node::on_start, this);
    finish_ = nh_.advertiseService("finish", &Node::on_finish, this);
    abort_ = nh_.advertiseService("abort", &Node::on_abort, this);
    gap_srv_ = nh_.advertiseService("set_target_gap", &Node::on_gap, this);
    select_srv_ = nh_.advertiseService("select_line", &Node::on_select, this);
    timer_ = control_time::every_tick(nh_, [this](const control_time::Event& event) { tick(event); });
    ROS_INFO("[approach] ready");
  }

 private:
  using Request = std_srvs::Trigger::Request;
  using Response = std_srvs::Trigger::Response;
  Now clock() {
    const auto now = control_time::now();
    if (epoch_.changed(now)) {
      if (phase_ != Phase::idle || start_request_) clock_aborted_ = true;
      control_ = Approach(cfg_);
      pending_.reset();
      odom_time_.reset();
      sighting_time_.reset();
      sent_time_.reset();
      candidates_.candidates.clear();
      candidates_time_ = 0;
      start_request_ = finish_request_ = abort_request_ = false;
      start_stamp_ = last_tick_ = 0;
      ROS_WARN("[approach] clock moved backwards, explicit start required");
    }
    return now;
  }
  static bool reply(Response& res, bool ok, const char* text) {
    res.success = ok;
    res.message = text;
    if (!ok) ROS_WARN("[approach] request refused: %s", text);
    return true;
  }

  void odom(const nav_msgs::Odometry& m) {
    try {
      // Keep vehicle_ in the raw ~odom frame tracked by px4ctrl, traj_server and command_mux.
      // Passing odom_is_imu_ also rejects conflicting body/base_link child_frame_id when true.
      const Pose pose = body_pose(m, allow_odom_imu_, Pose::Identity(), odom_is_imu_);
      const auto& v = m.twist.twist.linear;
      const Eigen::Vector3d velocity(v.x, v.y, v.z);
      if (!velocity.allFinite() || !odom_time_.accept(m.header.stamp.toNSec(), clock(), 200 * ms)) return;
      vehicle_.p = pose.translation();
      vehicle_.R = pose.linear();
      vehicle_.v = velocity;
    } catch (const std::exception& e) {
      ROS_ERROR_THROTTLE(1.0, "[approach] %s", e.what());
    }
  }
  void sighting(const LineSighting& m) {
    const auto now = clock();
    const Ns stamp = m.header.stamp.toNSec();
    // Preserve true end-to-end sensor/processing lag so Approach::observe() enforces cfg_.max_age.
    if (stamp <= start_stamp_ || !sighting_time_.accept(stamp, now, 1000 * ms)) return;
    Sighting s;
    s.stamp = sighting_time_.sample() * 1e-9;
    s.confirmed = m.confirmed;
    s.inconsistent = m.inconsistent;
    s.corridor_clear = m.corridor_clear;
    s.foot << m.foot.x, m.foot.y, m.foot.z;
    s.yaw = m.yaw;
    pending_ = s;
  }
  void sent(const PositionCommand& m) {
    if (sent_time_.accept(m.header.stamp.toNSec(), clock(), 100 * ms)) sent_ = from_msg(m);
  }

  bool on_start(Request&, Response& res) {
    const auto now = clock();
    if (start_request_ || phase_ != Phase::idle) return reply(res, false, "already running");
    if (!odom_time_.fresh(now, 200 * ms)) return reply(res, false, "no odometry");
    if (!pilot_.rc_ok(now)) return reply(res, false, "no RC link");
    if (pilot_.takeover(now)) return reply(res, false, "vehicle is not under automatic control");
    if (!sighting_time_.fresh(now, 1000 * ms)) return reply(res, false, "line detector is silent");
    if (!cmd_pub_.getNumSubscribers()) return reply(res, false, "command switch is not connected");
    start_request_ = true;
    return reply(res, true, "searching");
  }
  bool on_finish(Request&, Response& res) {
    if (phase_ != Phase::hover) return reply(res, false, "not hovering at the wire");
    finish_request_ = true;
    return reply(res, true, "retreating");
  }
  bool on_abort(Request&, Response& res) {
    if (start_request_) {
      start_request_ = false;
      return reply(res, true, "start cancelled");
    }
    if (phase_ == Phase::idle) return reply(res, false, "not running");
    abort_request_ = true;
    return reply(res, true, "retreating");
  }

  void candidates(const LineCandidates& m) {
    const auto now = clock();
    candidates_ = m;
    candidates_time_ = now.control;
  }

  // Choose the target wire among the detector candidates. Only while nothing is running. The
  // detector then uses it as the surveyed prior, so ambiguity and confirmation checks still apply.
  bool on_select(SelectLine::Request& req, SelectLine::Response& res) {
    const auto now = clock();
    const auto refuse = [&](const char* text) {
      res.success = false;
      res.message = text;
      ROS_WARN("[approach] line selection refused: %s", text);
      return true;
    };
    if (start_request_ || phase_ != Phase::idle) return refuse("the approach has started");
    if (req.clear) {
      target_pub_.publish(default_target_);
      res.success = true;
      res.message = "back to the surveyed prior";
      res.foot = default_target_.foot;
      res.yaw = default_target_.yaw;
      return true;
    }
    if (!std::isfinite(req.foot.x + req.foot.y + req.foot.z + req.yaw))
      return refuse("target is not finite");
    if (candidates_time_ == 0 || now.control < candidates_time_ ||
        now.control - candidates_time_ > 1000 * ms)
      return refuse("no fresh candidate list from the detector");
    // The request must repeat a published candidate. Two candidates this close are ambiguous.
    const LineCandidate* match = nullptr;
    int matches = 0;
    const double sy = std::sin(req.yaw), cy = std::cos(req.yaw);
    for (const auto& c : candidates_.candidates) {
      if (!std::isfinite(c.foot.x + c.foot.y + c.foot.z + c.yaw)) continue;
      const double dx = c.foot.x - req.foot.x, dy = c.foot.y - req.foot.y;
      const double across = -sy * dx + cy * dy;
      if (std::abs(across) <= 0.15 && std::abs(c.foot.z - req.foot.z) <= 0.15 &&
          std::abs(std::remainder(c.yaw - req.yaw, M_PI)) <= 0.1) {
        match = &c;
        ++matches;
      }
    }
    if (matches == 0) return refuse("not one of the current candidates");
    if (matches > 1) return refuse("more than one candidate matches");
    LineTarget t;
    t.foot = match->foot;
    t.yaw = match->yaw;
    target_pub_.publish(t);
    res.success = true;
    res.message = "target line selected";
    res.foot = t.foot;
    res.yaw = t.yaw;
    return true;
  }

  bool on_gap(SetTargetGap::Request& req, SetTargetGap::Response& res) {
    const char* why = nullptr;
    if (valid_target_gap(cfg_, req.gap, &why)) {
      target_gap_ = req.gap;
      res.success = true;
      res.message = "hover gap accepted";
    } else {
      res.success = false;
      res.message = why;
      ROS_WARN("[approach] hover gap %.3f refused: %s", req.gap, why);
    }
    res.target_gap = target_gap_;
    return true;
  }

  void tick(const control_time::Event&) {
    const auto now = clock();
    ApproachInput in;
    in.stamp = now.control * 1e-9;
    const bool stalled = phase_ != Phase::idle && now.control - last_tick_ >= 100 * ms;
    last_tick_ = now.control;
    in.odometry_ok = odom_time_.fresh(now, 200 * ms);
    in.vehicle = vehicle_;
    in.start = start_request_;
    in.finish = finish_request_;
    in.target_gap = target_gap_;
    // Without an RC link the pilot cannot intervene, so leave the wire.
    in.abort = abort_request_ || !pilot_.rc_ok(now);
    // px4ctrl needs a moment to accept the first setpoints. After that it must follow them.
    const bool settled = phase_ != Phase::idle && in.stamp - started_ > 1.0;
    in.takeover = pilot_.takeover(now) || stalled || (settled && !pilot_.following_commands());
    if (start_request_) {
      clock_aborted_ = false;
      if (sent_time_.fresh(now, 100 * ms)) {
        in.reference = sent_;
      } else {
        in.reference.p = vehicle_.p;  // px4ctrl is holding position by itself
        in.reference.yaw = std::atan2(vehicle_.R(1, 0), vehicle_.R(0, 0));
      }
      // traj_server stores a heading in yaw_dot. The command switch blends the heading instead.
      in.reference.yaw_rate = 0;
      in.reference.a.setZero();
      pending_.reset();
      start_stamp_ = now.ros;
      started_ = in.stamp;
      reset_pub_.publish(std_msgs::Empty());
    }
    in.sighting = pending_;
    pending_.reset();
    const auto out = control_.update(in);
    if (start_request_ && !out.active) ROS_WARN("[approach] start refused by the controller");
    if (start_request_ && out.active) {
      ++session_;
      if (!session_) ++session_;
    }
    start_request_ = false;
    if (out.active && !stalled) {
      auto cmd = to_msg(out.setpoint, session_);
      cmd.header.stamp.fromNSec(now.ros);
      cmd_pub_.publish(cmd);
    }
    const char* reason = (clock_aborted_ && out.phase == Phase::idle && out.reason == Reason::none)
                             ? "clock"
                             : name(out.reason);
    const bool changed = out.phase != phase_;
    if (changed) {
      ROS_INFO("[approach] %s -> %s (%s)", name(phase_), name(out.phase), reason);
      phase_ = out.phase;
      entered_ = in.stamp;
      finish_request_ = abort_request_ = false;
    }
    if (changed || ++ticks_ % 5 == 0) {
      ApproachStatus s;
      s.header.stamp = ros::Time::now();
      s.header.frame_id = "world";
      s.phase = name(out.phase);
      s.reason = reason;
      s.active = out.active;
      s.limited = out.limited;
      s.gap = out.gap;
      s.lateral = out.lateral;
      s.yaw_error = out.yaw_error;
      s.target_gap = out.target_gap;
      status_pub_.publish(s);
    }
    // Hold briefly at the retreat point, then fall silent: planner or px4ctrl hover takes over.
    if (phase_ == Phase::done && in.stamp - entered_ > 0.5) control_.release();
  }

  ros::NodeHandle nh_;
  const ApproachConfig cfg_;
  double target_gap_ = cfg_.target_gap;  // requested hover gap, set by set_target_gap
  bool allow_odom_imu_ = false, odom_is_imu_ = false;
  Approach control_;
  Pilot pilot_;
  Vehicle vehicle_;
  Setpoint sent_;
  std::optional<Sighting> pending_;
  Epoch epoch_;
  Stream odom_time_, sighting_time_, sent_time_;
  Ns start_stamp_ = 0, last_tick_ = 0;
  // Private approach-to-mux session, not the downstream planner trajectory ID.
  std::uint32_t session_ = static_cast<std::uint32_t>(ros::WallTime::now().toNSec() / ms);
  Phase phase_ = Phase::idle;
  double started_ = 0, entered_ = 0;
  bool start_request_ = false, finish_request_ = false, abort_request_ = false, clock_aborted_ = false;
  unsigned ticks_ = 0;
  LineCandidates candidates_;
  Ns candidates_time_ = 0;
  LineTarget default_target_;
  ros::Publisher cmd_pub_, status_pub_, reset_pub_, target_pub_;
  ros::Subscriber odom_sub_, sighting_sub_, sent_sub_, candidates_sub_;
  ros::ServiceServer start_, finish_, abort_, gap_srv_, select_srv_;
  control_time::Timer timer_;
};
}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "approach");
  try {
    Node node{ros::NodeHandle("~")};
    ros::spin();
  } catch (const std::exception& e) {
    ROS_FATAL("[approach] %s", e.what());
    return 1;
  }
}
