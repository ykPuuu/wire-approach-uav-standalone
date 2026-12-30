#pragma once

#include "line_approach/types.hpp"

#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>

// Validated message conversion shared by the bag reader and the online nodes.
// Every function throws std::runtime_error on malformed or unexpected input.
namespace line_approach {
Pose body_pose(const nav_msgs::Odometry& odom, bool imu_is_body,
               const Pose& body_from_imu = Pose::Identity(), bool empty_child_is_imu = false);
// Uses frame.world_from_body * body_from_imu for clouds in the IMU frame.
void unpack_cloud(const sensor_msgs::PointCloud2& cloud, Frame& frame, bool imu_is_body,
                  const Pose& body_from_imu = Pose::Identity());
// Borrowed for bgr8. The source must outlive the view and the caller must not write to it.
cv::Mat read_bgr_view(const sensor_msgs::Image& image, const Camera& camera);
cv::Mat read_bgr_view(const sensor_msgs::Image&&, const Camera&) = delete;
// Owning copy for offline consumers.
cv::Mat bgr_image(const sensor_msgs::Image& image, const Camera& camera);
Config load_config(const std::string& path);
}  // namespace line_approach
