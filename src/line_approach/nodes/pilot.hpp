#pragma once

#include "control_time.hpp"
#include <mavros_msgs/RCIn.h>
#include <mavros_msgs/State.h>
#include <quadrotor_msgs/Px4ctrlState.h>
#include <ros/ros.h>
#include <cmath>
#include <stdexcept>

// Who has the vehicle, using the same switches and thresholds as px4ctrl.
// Ages use the steady clock: a system clock step must neither hide nor fake a timeout.
class Pilot {
 public:
  explicit Pilot(ros::NodeHandle& nh) {
    nh.param("rc_mode_channel", mode_ch_, 4);
    nh.param("rc_cmd_channel", cmd_ch_, 5);
    nh.param("rc_threshold", threshold_, 1750);
    nh.param("rc_invert_mode", invert_mode_, false);
    nh.param("rc_invert_cmd", invert_cmd_, false);
    if (mode_ch_ < 0 || mode_ch_ >= 18 || cmd_ch_ < 0 || cmd_ch_ >= 18 ||
        threshold_ < 1000 || threshold_ > 2000)
      throw std::invalid_argument("invalid RC switch channel or threshold");
    double lead_s = 0.015;
    nh.param("max_clock_lead", lead_s, 0.015);
    if (!std::isfinite(lead_s) || lead_s < 0.0 || lead_s > 0.2)
      throw std::invalid_argument("max_clock_lead must be in [0, 0.2] s");
    const Ns lead = std::llround(lead_s * 1e9);
    rc_time_.set_lead(lead);
    fcu_time_.set_lead(lead);
    ctrl_time_.set_lead(lead);
    const auto hints = ros::TransportHints().tcpNoDelay();
    rc_sub_ = nh.subscribe("/mavros/rc/in", 10, &Pilot::rc, this, hints);
    fcu_sub_ = nh.subscribe("/mavros/state", 10, &Pilot::fcu, this, hints);
    ctrl_sub_ = nh.subscribe("/px4ctrl/state", 10, &Pilot::ctrl, this, hints);
  }

  using Now = line_approach::timing::Now;
  using Ns = line_approach::timing::Ns;
  static constexpr Ns timeout = 500 * line_approach::timing::ms;
  static constexpr Ns fcu_timeout = 5 * timeout;
  bool rc_ok(Now now) const { return rc_time_.fresh(now, timeout); }

  // Preserve even a brief manual switch between two control ticks.
  bool takeover(Now now) {
    check_epoch(now);
    const bool moved = moved_;
    moved_ = false;
    return moved || rc_override_ || !offboard_ ||
           !fcu_time_.fresh(now, fcu_timeout) || !ctrl_time_.fresh(now, timeout) || !automatic();
  }
  bool following_commands() const { return ctrl_ == quadrotor_msgs::Px4ctrlState::CMD_CTRL; }
  // Fresh confirmation in the current epoch that px4ctrl is still in CMD_CTRL with no manual override.
  bool cmd_ctrl_active(Now now) {
    check_epoch(now);
    return ctrl_time_.fresh(now, timeout) && following_commands() && !rc_override_ && !fcu_override_;
  }

 private:
  void check_epoch(Now now) {
    if (!epoch_.changed(now)) return;
    rc_time_.reset();
    ctrl_time_.reset();
    fcu_time_.reset();
    switches_ = offboard_ = false;
    moved_ = true;
  }
  bool automatic() const {
    return following_commands() || ctrl_ == quadrotor_msgs::Px4ctrlState::AUTO_HOVER;
  }
  bool switch_high(int value, bool invert) const {
    // Reject MAVLink failsafe/unmapped values (0, 65535) so lost RC never fails open.
    if (value < 800 || value > 2200) return false;
    return invert ? (value < 3000 - threshold_) : (value > threshold_);
  }
  void rc(const mavros_msgs::RCIn& m) {
    const auto now = control_time::now();
    check_epoch(now);
    const std::size_t need = static_cast<std::size_t>(std::max(mode_ch_, cmd_ch_) + 1);
    if (m.channels.size() < need) return;
    const bool enabled = switch_high(m.channels[mode_ch_], invert_mode_) &&
                         switch_high(m.channels[cmd_ch_], invert_cmd_);
    // Even a second switch sample in one clock tick may take control away.
    moved_ |= !enabled;
    if (rc_time_.accept(m.header.stamp.toNSec(), now, timeout) || !enabled) {
      switches_ = enabled;
      rc_override_ = !enabled;
    }
  }
  void fcu(const mavros_msgs::State& m) {
    const auto now = control_time::now();
    check_epoch(now);
    const bool enabled = m.connected && m.mode == "OFFBOARD";
    moved_ |= !enabled;
    if (fcu_time_.accept(m.header.stamp.toNSec(), now, fcu_timeout) || !enabled) {
      offboard_ = enabled;
      fcu_override_ = !enabled;
    }
  }
  void ctrl(const quadrotor_msgs::Px4ctrlState& m) {
    const auto now = control_time::now();
    check_epoch(now);
    const bool enabled = m.state == quadrotor_msgs::Px4ctrlState::CMD_CTRL ||
                         m.state == quadrotor_msgs::Px4ctrlState::AUTO_HOVER;
    if (!ctrl_time_.accept(m.header.stamp.toNSec(), now, timeout) && enabled) return;
    ctrl_ = m.state;
    moved_ |= !automatic();
  }

  ros::Subscriber rc_sub_, fcu_sub_, ctrl_sub_;
  line_approach::timing::Epoch epoch_;
  line_approach::timing::Stream rc_time_, ctrl_time_, fcu_time_;
  int mode_ch_ = 4, cmd_ch_ = 5, threshold_ = 1750;
  bool invert_mode_ = false, invert_cmd_ = false;
  bool moved_ = false, switches_ = false, offboard_ = false;
  bool rc_override_ = false, fcu_override_ = false;
  int ctrl_ = 0;
};
