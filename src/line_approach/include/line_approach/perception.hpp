#pragma once
#include "line_approach/types.hpp"
#include <deque>
#include <functional>

namespace line_approach {

enum class Status { invalid, no_target, ambiguous, tracking, vision_missing,
                    inconsistent, confirmed };
const char* name(Status status);

struct Result {
  Status status = Status::invalid;
  std::size_t candidates = 0;
  int hits = 0;  // consecutive observations of this candidate, not proof of identity
  Vision vision;
  double lidar_ms = nan_value, vision_ms = nan_value;
  // Only populated for confirmed observations. Never a flight command.
  Vec foot_world = Vec::Constant(nan_value);
  double lateral = nan_value, gap = nan_value, yaw_error = nan_value;
  bool corridor_clear = false;  // no other supported wire within corridor_radius
  int inliers = 0;
  double rms = nan_value;
};

class Perception {
 public:
  using ImageDetector = std::function<Vision(const Frame&, const Wire&, const Config&)>;
  explicit Perception(Config config, ImageDetector image_detector = detect_image);
  Result update(const Frame& frame);
  void reset();
  // Every supported wire found in the ROI of the last update(), before the prior picks one.
  const std::vector<Wire>& candidates() const { return wires_; }
  // Choose another target wire: a point on it and its direction. Resets confirmation. The
  // ambiguity and confirmation checks stay in force. False (nothing changed) if not finite.
  bool set_target(const Vec& prior_world, double prior_yaw);

 private:
  struct Scan { double stamp; Cloud points; };
  Cloud merged_;
  static constexpr std::size_t max_scans = 512, max_history_points = 1000000;
  static constexpr std::size_t max_window_roi_points = 18000;
  std::size_t history_points_ = 0;
  bool accumulate(const Frame& frame, const Vec& top);
  bool still_visible(const Wire& wire) const;

  std::vector<Wire> wires_;  // candidates of the last update()
  std::deque<Scan> scans_;  // registered returns near the vehicle, oldest first
  double window_ = 0;       // seconds of scans_ in use, at most Config::window_s
  double active_from_ = -1; // earliest scan stamp included in merged_
  Config cfg_;
  ImageDetector image_detector_;
  double last_stamp_ = -1;
  int hits_ = 0;
  double resume_until_ = -1;  // a confirmed wire refound before this keeps its confirmation
  bool anchored_ = false;
  Wire anchor_{};
  Wire track_{};
  bool have_image_track_ = false;
  Vec image_point_ = Vec::Zero();
  double image_yaw_ = 0;
};

}  // namespace line_approach
