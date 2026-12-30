// The only source of px4ctrl commands: planner setpoints pass through, an approach replaces them.
#include "pilot.hpp"
#include "setpoint_msg.hpp"
#include "line_approach/command_switch.hpp"
#include <nav_msgs/Odometry.h>
#include <std_msgs/String.h>
#include <Eigen/Geometry>
#include <cmath>

using namespace line_approach;
using namespace line_approach::timing;
using quadrotor_msgs::PositionCommand;

namespace {
class Mux {
 public:
  explicit Mux(ros::NodeHandle nh) : nh_(nh), pilot_(nh_) {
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
    router_.set_lead(lead);
    pub_ = nh_.advertise<PositionCommand>("cmd", 1);
    source_pub_ = nh_.advertise<std_msgs::String>("source", 5, true);
    const auto hints = ros::TransportHints().tcpNoDelay();
    odom_sub_ = nh_.subscribe("odom", 2, &Mux::odom, this, hints);
    planner_sub_ = nh_.subscribe("planner", 1, &Mux::planner, this, hints);
    approach_sub_ = nh_.subscribe("approach", 1, &Mux::approach, this, hints);
    timer_ = control_time::every_tick(nh_, [this](const control_time::Event&) { step(Source::none); });
    announce();
  }

 private:
  Now clock() {
    const auto now = control_time::now();
    if (epoch_.changed(now)) {
      const bool was_active = router_.source() != Source::none;
      const bool px4_recent = has_last_sent_ && now.control >= last_sent_control_ &&
                              now.control - last_sent_control_ < 600 * ms;
      router_.reset_clock();
      odom_time_.reset();
      announce();
      // Stock px4ctrl checks (now - rcv_stamp) < 0.5 s without guarding negative dt.
      // If we go silent immediately on a backward clock step, px4ctrl stays stuck in CMD_CTRL
      // with the last velocity feedforward for the entire jump duration. Schedule one
      // zero-velocity hold once px4ctrl is in the new epoch so it exits cleanly to AUTO_HOVER.
      if ((was_active || px4_recent || flush_pending_) && has_last_sent_) {
        flush_pending_ = true;
        flush_due_ = now.control + 30 * ms;
        flush_deadline_ = now.control + 160 * ms;
      } else {
        flush_pending_ = false;
      }
    }
    return now;
  }
  void odom(const nav_msgs::Odometry& m) {
    const auto now = clock();
    const auto& child = m.child_frame_id;
    const bool child_ok = !(odom_is_imu_ && (child == "body" || child == "base_link")) &&
                          (child.empty() || child == "body" || child == "base_link" ||
                           (allow_odom_imu_ && child == "imu"));
    const auto& p = m.pose.pose.position;
    const auto& q = m.pose.pose.orientation;
    const Eigen::Vector3d position(p.x, p.y, p.z);
    const Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    if (m.header.frame_id != "world" || !child_ok || !position.allFinite() ||
        !(std::abs(rotation.norm() - 1.0) <= 0.01) ||
        !odom_time_.accept(m.header.stamp.toNSec(), now, 200 * ms)) return;
    vehicle_.p = position;
    const auto R = rotation.normalized().toRotationMatrix();
    vehicle_.yaw = std::atan2(R(1, 0), R(0, 0));
  }
  void planner(const PositionCommand& m) { step(Source::planner, &m); }
  void approach(const PositionCommand& m) { step(Source::approach, &m); }

  void step(Source event, const PositionCommand* msg = nullptr) {
    const auto now = clock();
    std::optional<Setpoint> pose;
    if (odom_time_.fresh(now, 200 * ms)) pose = vehicle_;
    const Setpoint target = msg ? from_msg(*msg) : Setpoint{};
    const auto out = router_.handle(now, pilot_.takeover(now), pose, event,
        msg ? msg->header.stamp.toNSec() : 0, target,
        msg ? msg->trajectory_id : 0);
    if (out && msg) {
      last_sent_ = *out;
      last_sent_control_ = now.control;
      has_last_sent_ = true;
      flush_pending_ = false;
      if (event == Source::planner && !router_.blending()) {
        pub_.publish(*msg);
      } else {
        auto message = to_msg(*out, ++id_);
        message.header.stamp = msg->header.stamp;
        pub_.publish(message);
      }
    } else if (flush_pending_ && router_.source() == Source::none) {
      if (now.control > flush_deadline_) {
        flush_pending_ = false;
      } else if (now.control >= flush_due_ && pilot_.cmd_ctrl_active(now)) {
        flush_pending_ = false;
        Setpoint hold = last_sent_;
        hold.v.setZero();
        hold.a.setZero();
        hold.yaw_rate = 0;
        auto message = to_msg(hold, ++id_);
        message.header.stamp.fromNSec(now.ros);
        pub_.publish(message);
        ROS_WARN("[command_mux] clock moved backwards, sent zero-velocity hold to release px4ctrl");
      }
    } else if (msg && event == Source::planner && router_.planner_gated() &&
               router_.source() != Source::approach) {
      if (!pose) {
        ROS_WARN_THROTTLE(1.0, "[command_mux] planner gated: waiting for fresh odometry");
      } else {
        const double dist = (target.p - pose->p).norm();
        if (dist > CommandSwitch::max_offset)
          ROS_WARN_THROTTLE(1.0, "[command_mux] planner gated: target %.2f m from vehicle (> %.2f m)",
                            dist, CommandSwitch::max_offset);
      }
    }
    announce();
  }
  void announce() {
    if (announced_ && *announced_ == router_.source()) return;
    announced_ = router_.source();
    std_msgs::String s;
    s.data = name(*announced_);
    source_pub_.publish(s);
    ROS_INFO("[command_mux] source: %s", s.data.c_str());
  }

  ros::NodeHandle nh_;
  Pilot pilot_;
  bool allow_odom_imu_ = false, odom_is_imu_ = false;
  CommandRouter router_;
  Setpoint vehicle_, last_sent_;
  bool has_last_sent_ = false, flush_pending_ = false;
  Ns last_sent_control_ = 0, flush_due_ = 0, flush_deadline_ = 0;
  Epoch epoch_;
  Stream odom_time_;
  std::optional<Source> announced_;
  uint32_t id_ = 0;
  ros::Publisher pub_, source_pub_;
  ros::Subscriber odom_sub_, planner_sub_, approach_sub_;
  control_time::Timer timer_;
};
}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "command_mux");
  try {
    Mux mux{ros::NodeHandle("~")};
    ros::spin();
  } catch (const std::exception& e) {
    ROS_FATAL("[command_mux] %s", e.what());
    return 1;
  }
}
