// Registered cloud + odometry (+ rectified colour image) -> LineSighting.
#include "control_time.hpp"
#include "line_approach/perception.hpp"
#include "line_approach/ros_convert.hpp"
#include <line_approach/LineCandidates.h>
#include <line_approach/LineSighting.h>
#include <line_approach/LineTarget.h>
#include <ros/ros.h>
#include <std_msgs/Empty.h>
#include <cmath>

using namespace line_approach;

namespace {
using namespace timing;
class Detector {
 public:
  explicit Detector(ros::NodeHandle nh) : nh_(nh), cfg_(config(nh)), perception_(cfg_) {
    nh_.param("imu_is_body", imu_is_body_, false);
    nh_.param("odom_is_imu", odom_is_imu_, false);
    if (imu_is_body_ && cfg_.has_body_from_imu && !cfg_.body_from_imu.isApprox(Pose::Identity(), 1e-6))
      throw std::invalid_argument("imu_is_body:=true conflicts with non-identity imu_*_body in config");
    allow_cloud_imu_ = imu_is_body_ || cfg_.has_body_from_imu;
    allow_odom_imu_ = imu_is_body_ || odom_is_imu_;
    if (odom_is_imu_ && !allow_cloud_imu_)
      throw std::invalid_argument("odom_is_imu:=true requires imu_is_body:=true or imu_*_body in config");
    double lead_s = 0.015;
    nh_.param("max_clock_lead", lead_s, 0.015);
    if (!std::isfinite(lead_s) || lead_s < 0.0 || lead_s > 0.2)
      throw std::invalid_argument("max_clock_lead must be in [0, 0.2] s");
    lead_ = std::llround(lead_s * 1e9);
    pub_ = nh_.advertise<LineSighting>("sighting", 5);
    candidates_pub_ = nh_.advertise<LineCandidates>("candidates", 2);
    target_sub_ = nh_.subscribe("target", 1, &Detector::target, this);
    const auto hints = ros::TransportHints().tcpNoDelay();
    odom_sub_ = nh_.subscribe<nav_msgs::Odometry>("odom", 400,
        [this](const nav_msgs::OdometryConstPtr& m) { odom(m); }, {}, hints);
    if (cfg_.enable_vision)
      image_sub_ = nh_.subscribe<sensor_msgs::Image>("image", 3,
          [this](const sensor_msgs::ImageConstPtr& m) { image(m); }, {}, hints);
    reset_sub_ = nh_.subscribe<std_msgs::Empty>("reset", 1,
        [this](const std_msgs::EmptyConstPtr&) { reset(); });
    cloud_sub_ = nh_.subscribe("cloud", 3, &Detector::cloud, this, hints);
    timer_ = control_time::every_tick(nh_, [this](const control_time::Event&) { process(); });
  }

 private:
  static Config config(ros::NodeHandle& nh) {
    std::string path;
    if (!nh.getParam("config", path)) throw std::invalid_argument("~config is required");
    Config c = load_config(path);
    nh.param("enable_vision", c.enable_vision, c.enable_vision);
    return c;
  }

  // The approach node only sends this while it is idle. A change drops any confirmation.
  void target(const LineTargetConstPtr& m) {
    if (!perception_.set_target(Vec(m->foot.x, m->foot.y, m->foot.z), m->yaw)) {
      ROS_ERROR("[line_detector] ignoring a non-finite target");
      return;
    }
    last_gap_ = nan_value;
    last_gap_time_ = 0;
    ROS_INFO("[line_detector] target wire set to (%.2f, %.2f, %.2f) yaw %.3f",
             m->foot.x, m->foot.y, m->foot.z, m->yaw);
  }

  void reset() {
    perception_.reset();
    pending_ = {};
    odom_.clear();
    images_.clear();
    last_gap_ = nan_value;
    last_gap_time_ = 0;
  }
  Now clock() {
    const auto now = control_time::now();
    if (epoch_.changed(now)) reset();
    return now;
  }
  void odom(const nav_msgs::OdometryConstPtr& m) {
    const auto now = clock();
    const Ns stamp = m->header.stamp.toNSec();
    if (stamp <= now.ros + max_age_) odom_.add(stamp, m);
    if (pending_.front()) process();
  }
  void image(const sensor_msgs::ImageConstPtr& m) {
    const auto now = clock();
    const Ns stamp = m->header.stamp.toNSec();
    if (stamp <= now.ros + max_age_ && m->data.size() <= max_payload) {
      images_.add(stamp, m);
      images_.limit_bytes(2 * max_payload, [](const auto& im) { return im->data.size(); });
    }
    if (pending_.front()) process();
  }
  void cloud(const sensor_msgs::PointCloud2ConstPtr& m) {
    const auto now = clock();
    const Ns t = m->header.stamp.toNSec();
    if (m->data.size() <= max_payload && t <= now.ros + max_age_ && now.ros - t < max_age_)
      pending_.push(t, now.control, m);
    process();
  }

  // Each cloud has a fixed deadline. Pass the chosen samples directly to detect().
  void process() {
    const auto now = clock();
    while (const auto* item = pending_.front()) {
      const Ns t = item->stamp;
      const Ns waited = now.control - item->arrival;
      const bool expired = waited >= decltype(pending_)::wait;
      const bool ahead = t > now.ros + lead_;
      if (now.ros - t >= max_age_ || waited >= max_age_ || (expired && ahead)) {
        pending_.pop();
        continue;
      }
      // Only stall up to 60 ms for a bracketing colour frame when close enough for vision
      // (or when gap is unknown/stale), avoiding unnecessary latency at 3-5 m range and
      // preventing livelock if the vehicle enters vision_range while unconfirmed.
      const bool gap_fresh = std::isfinite(last_gap_) && now.control >= last_gap_time_ &&
                             now.control - last_gap_time_ <= max_age_;
      const bool wait_image = cfg_.enable_vision &&
          (!gap_fresh || last_gap_ < cfg_.vision_range + 0.35);
      // If the last sample precedes the cloud, a closer one may still arrive.
      if (!expired && (ahead || !odom_.reached(t) || (wait_image && !images_.reached(t)))) return;
      const auto odom = odom_.nearest(t, skew_);
      const auto image = cfg_.enable_vision ? images_.nearest(t, skew_) : sensor_msgs::ImageConstPtr{};
      if ((!odom || (wait_image && !image)) && !expired) return;
      const auto cloud = item->value;
      pending_.pop();
      detect(cloud, odom, image, now.control);
      return;  // give other subscribers a turn between expensive detections
    }
  }

  void detect(const sensor_msgs::PointCloud2ConstPtr& m, const nav_msgs::OdometryConstPtr& odom,
              const sensor_msgs::ImageConstPtr& image, Ns control_now) {
    const auto start = ros::SteadyTime::now();
    LineSighting out;
    out.header.stamp = m->header.stamp;
    out.header.frame_id = "world";
    out.status = "no_odometry";
    out.corridor_clear = false;
    LineCandidates candidates;
    candidates.header = out.header;
    Frame frame;
    frame.points_world.swap(points_);
    try {
      if (odom) {
        frame.stamp = m->header.stamp.toSec();
        frame.world_from_body = body_pose(*odom, allow_odom_imu_, cfg_.body_from_imu, odom_is_imu_);
        unpack_cloud(*m, frame, allow_cloud_imu_, cfg_.body_from_imu);
        if (image) {
          frame.bgr = read_bgr_view(*image, cfg_.camera);  // image lives through update()
          frame.image_stamp = image->header.stamp.toSec();
        }
        const auto r = perception_.update(frame);
        const Vec top = frame.world_from_body * cfg_.robot_top_body;
        for (const auto& w : perception_.candidates()) {
          LineCandidate c;
          c.foot.x = w.foot_world.x(); c.foot.y = w.foot_world.y(); c.foot.z = w.foot_world.z();
          c.yaw = w.yaw;
          c.gap = w.foot_world.z() - top.z();
          c.lateral = (w.foot_world - top).dot(Vec(-std::sin(w.yaw), std::cos(w.yaw), 0));
          c.inliers = w.inliers;
          candidates.candidates.push_back(c);
        }
        out.status = name(r.status);
        out.confirmed = r.status == Status::confirmed;
        out.inconsistent = r.status == Status::inconsistent;
        if (r.status == Status::vision_missing) {
          last_gap_ = nan_value;
          last_gap_time_ = 0;
        }
        if (out.confirmed) {
          const auto& R = frame.world_from_body.linear();
          out.corridor_clear = r.corridor_clear;
          out.foot.x = r.foot_world.x(); out.foot.y = r.foot_world.y(); out.foot.z = r.foot_world.z();
          out.yaw = std::remainder(r.yaw_error + std::atan2(R(1, 0), R(0, 0)), 2 * pi);
          out.gap = r.gap;
          out.lateral = r.lateral;
          last_gap_ = r.gap;
          last_gap_time_ = control_now;
        }
      }
    } catch (const std::exception& e) {
      out.status = "bad_input";
      out.confirmed = false;
      ROS_ERROR_THROTTLE(1.0, "[line_detector] %s", e.what());
    }
    frame.points_world.swap(points_);
    out.core_ms = (ros::SteadyTime::now() - start).toSec() * 1000;
    pub_.publish(out);
    candidates_pub_.publish(candidates);
  }

  ros::NodeHandle nh_;
  Config cfg_;
  Perception perception_;
  Cloud points_;
  bool imu_is_body_ = false, odom_is_imu_ = false, allow_cloud_imu_ = false, allow_odom_imu_ = false;
  double last_gap_ = nan_value;
  Ns last_gap_time_ = 0;
  static constexpr std::size_t max_payload = 64u * 1024 * 1024;  // same bound as bag input
  const Ns skew_ = std::llround(cfg_.max_skew * 1e9), max_age_ = std::llround(cfg_.max_age * 1e9);
  Ns lead_ = Stream::lead;
  Epoch epoch_;
  History<nav_msgs::OdometryConstPtr> odom_{1000 * ms, 400};
  History<sensor_msgs::ImageConstPtr> images_{500 * ms, 20};
  Pending<sensor_msgs::PointCloud2ConstPtr> pending_;
  control_time::Timer timer_;
  ros::Publisher pub_, candidates_pub_;
  ros::Subscriber odom_sub_, image_sub_, reset_sub_, cloud_sub_, target_sub_;
};
}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "line_detector");
  try {
    Detector node{ros::NodeHandle("~")};
    ros::spin();
  } catch (const std::exception& e) {
    ROS_FATAL("[line_detector] %s", e.what());
    return 1;
  }
}
