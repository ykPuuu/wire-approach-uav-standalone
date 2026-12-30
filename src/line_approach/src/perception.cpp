#include "line_approach/perception.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <utility>

namespace line_approach {
namespace {
Vec left(double yaw) { return Vec(-std::sin(yaw), std::cos(yaw), 0); }
double axis_delta(double a, double b) { return std::remainder(a - b, pi); }

bool rigid(const Pose& pose) {
  return pose.matrix().allFinite() && pose.linear().isUnitary(1e-6) &&
         std::abs(pose.linear().determinant() - 1) < 1e-6 &&
         pose.matrix().row(3).isApprox(Eigen::RowVector4d(0, 0, 0, 1));
}
}  // namespace

const char* name(Status s) {
  switch (s) {
    case Status::invalid: return "invalid";
    case Status::no_target: return "no_target";
    case Status::ambiguous: return "ambiguous";
    case Status::tracking: return "tracking";
    case Status::vision_missing: return "vision_missing";
    case Status::inconsistent: return "inconsistent";
    case Status::confirmed: return "confirmed";
  }
  return "invalid";
}

Perception::Perception(Config c, ImageDetector image_detector)
    : cfg_(std::move(c)), image_detector_(std::move(image_detector)) {
  if (cfg_.enable_vision && !image_detector_)
    throw std::invalid_argument("missing image detector");
  const auto& k = cfg_.camera;
  for (double x : {cfg_.roi_along, cfg_.roi_cross, cfg_.roi_above,
                   cfg_.inlier_m, cfg_.min_span, cfg_.max_skew, cfg_.max_age,
                   cfg_.vision_range, cfg_.vision_lateral_gate, cfg_.vision_yaw_gate,
                   cfg_.prior_lateral_gate, cfg_.prior_height_gate, cfg_.prior_yaw_gate,
                   cfg_.track_lateral_gate, cfg_.track_yaw_gate,
                   cfg_.ambiguity_margin, cfg_.corridor_radius, k.fx, k.fy}) {
    if (!std::isfinite(x) || x <= 0) throw std::invalid_argument("invalid scale or threshold");
  }
  for (double d : k.distortion)
    if (!std::isfinite(d)) throw std::invalid_argument("invalid camera distortion");
  if (!(cfg_.window_s >= 0 && cfg_.window_s <= 10) || cfg_.window_inliers < cfg_.min_inliers ||
      !(cfg_.min_side_fraction >= 0 && cfg_.min_side_fraction <= 0.5))
    throw std::invalid_argument("invalid accumulation window or side fraction");
  if (!cfg_.prior_world.allFinite() || !std::isfinite(cfg_.prior_yaw) ||
      !cfg_.robot_top_body.allFinite() || !rigid(k.body_from_camera) ||
      !rigid(cfg_.body_from_imu) ||
      k.width < 64 || k.height < 64 || k.width > 4096 || k.height > 4096 ||
      !(k.cx >= 0 && k.cx < k.width && k.cy >= 0 && k.cy < k.height) ||
      cfg_.min_inliers < 6 || cfg_.confirm_frames < 1 ||
      cfg_.max_skew > cfg_.max_age || cfg_.prior_yaw_gate >= pi / 2 ||
      cfg_.track_yaw_gate >= pi / 2 ||
      cfg_.vision_yaw_gate >= pi / 2 || cfg_.min_span > 2 * cfg_.roi_along)
    throw std::invalid_argument("invalid perception geometry or timing");
}

void Perception::reset() {
  last_stamp_ = -1;
  hits_ = 0;
  resume_until_ = -1;
  anchored_ = false;
  have_image_track_ = false;
  scans_.clear();
  history_points_ = 0;
  active_from_ = -1;
}

bool Perception::set_target(const Vec& prior_world, double prior_yaw) {
  if (!prior_world.allFinite() || !std::isfinite(prior_yaw)) return false;
  cfg_.prior_world = prior_world;
  cfg_.prior_yaw = prior_yaw;
  reset();
  wires_.clear();
  return true;
}

bool Perception::accumulate(const Frame& f, const Vec& top) {
  Scan scan{f.stamp, {}};
  while (!scans_.empty() && scans_.front().stamp < f.stamp - cfg_.window_s) {
    history_points_ -= scans_.front().points.size();
    if (scans_.front().points.capacity() <= 65536)
      scan.points.swap(scans_.front().points);
    scans_.pop_front();
  }
  scan.points.clear();
  if (scans_.size() >= max_scans) return false;
  const double reach = std::hypot(cfg_.roi_along, cfg_.roi_cross) + 1;
  for (const auto& p : f.points_world) {
    const Vec d = p - top;
    if (d.allFinite() && std::abs(d.z()) < cfg_.roi_above + 1 && d.head<2>().norm() < reach) {
      if (history_points_ + scan.points.size() >= max_history_points) return false;
      scan.points.push_back(p);
    }
  }
  if (scan.points.capacity() > std::max<std::size_t>(256, 2 * scan.points.size()))
    Cloud(scan.points).swap(scan.points);
  history_points_ += scan.points.size();
  scans_.push_back(std::move(scan));

  // Walk newest-to-oldest within window_ and stop adding older whole scans before
  // accumulated ROI points hit extract_wires()'s 20,000-point overload cap.
  // The newest scan is always included whole so a single overloaded scan still rejects.
  const Vec along(std::cos(cfg_.prior_yaw), std::sin(cfg_.prior_yaw), 0);
  const Vec cross_dir(-along.y(), along.x(), 0);
  const auto count_roi = [&](const Cloud& pts) {
    std::size_t n = 0;
    for (const auto& p : pts) {
      const Vec d = p - top;
      if (d.z() > 0 && d.z() <= cfg_.roi_above &&
          std::abs(along.dot(d)) <= cfg_.roi_along &&
          std::abs(cross_dir.dot(d)) <= cfg_.roi_cross)
        ++n;
    }
    return n;
  };
  std::size_t first = scans_.size() - 1;
  std::size_t roi_total = count_roi(scans_[first].points);
  std::size_t size = scans_[first].points.size();
  while (first > 0 && scans_[first - 1].stamp >= f.stamp - window_) {
    const std::size_t next_roi = count_roi(scans_[first - 1].points);
    if (roi_total + next_roi > max_window_roi_points) break;
    --first;
    roi_total += next_roi;
    size += scans_[first].points.size();
  }
  active_from_ = scans_[first].stamp;
  merged_.clear();
  if (size > merged_.capacity()) merged_.reserve(size + size / 4);
  for (std::size_t i = first; i < scans_.size(); ++i)
    merged_.insert(merged_.end(), scans_[i].points.begin(), scans_[i].points.end());
  return true;
}

// A window keeps fitting a wire that has already vanished. Compare the returns in
// every trailing group of scans with the window average and report a loss once such
// a shortfall is implausible for a Poisson count (Chernoff bound below 1e-4, evaluated
// as a logarithm so dense windows cannot underflow). Sparse returns take longer to judge.
bool Perception::still_visible(const Wire& w) const {
  // A single scan cannot provide evidence of a disappearing wire. Avoid the
  // allocation and full scan walk in this common cold-start case.
  if (scans_.size() < 2) return true;
  const Vec axis(std::cos(w.yaw), std::sin(w.yaw), 0), side = left(w.yaw);
  std::vector<int> counts;
  std::vector<int> cell_counts;
  counts.reserve(scans_.size());
  cell_counts.reserve(scans_.size());
  int total = 0;
  const double cutoff = active_from_ >= 0 ? active_from_ : scans_.back().stamp - window_;
  const double cell_width = 2.5 * cfg_.inlier_m;
  for (const auto& scan : scans_) {
    if (scan.stamp < cutoff) continue;
    int n = 0;
    int distinct_cells = 0;
    std::array<uint8_t, 256> seen_cell{};
    for (const auto& p : scan.points) {
      const Vec d = p - w.foot_world;
      const double cross = side.dot(d);
      if (std::abs(cross) > cfg_.inlier_m) continue;
      const double s = axis.dot(d);
      if (std::hypot(cross, d.z() - s * (w.slope + w.sag * s)) > cfg_.inlier_m) continue;
      ++n;
      const int idx = std::clamp(static_cast<int>(std::floor(s / cell_width)) + 128, 0, 255);
      if (!seen_cell[idx]) {
        seen_cell[idx] = 1;
        ++distinct_cells;
      }
    }
    counts.push_back(n);
    cell_counts.push_back(distinct_cells);
    total += n;
  }
  int recent = 0;
  int recent_cells = 0;
  for (std::size_t k = 1; k <= counts.size(); ++k) {
    recent += counts[counts.size() - k];
    recent_cells += cell_counts[cell_counts.size() - k];
    // At least 3 distinct longitudinal wire cells per trailing scan prove the wire span
    // is still physically seen (while localized single-abscissa clutter cannot bypass drop).
    if (recent_cells >= 3.0 * k) continue;
    const double expected = double(total) * k / counts.size();
    if (recent >= expected) continue;
    const double evidence =
        expected - recent + (recent ? recent * std::log(recent / expected) : 0.0);
    if (evidence > std::log(1e4)) return false;
  }
  return true;
}

Result Perception::update(const Frame& f) {
  Result out;
  wires_.clear();
  const auto reject = [&](Status status) {
    out.status = status;
    hits_ = 0;
    resume_until_ = -1;
    have_image_track_ = false;
    window_ = cfg_.window_s;
    return out;
  };
  if (!std::isfinite(f.stamp) || f.stamp < 0 || f.stamp <= last_stamp_)
    return reject(Status::invalid);
  if (f.stamp - last_stamp_ > cfg_.max_age) {
    hits_ = 0;
    have_image_track_ = false;
    scans_.clear();
    history_points_ = 0;
    active_from_ = -1;
  }
  last_stamp_ = f.stamp;
  if (!rigid(f.world_from_body) || f.world_from_body.linear().col(0).head<2>().norm() < 1e-4)
    return reject(Status::invalid);

  const Vec top = f.world_from_body * cfg_.robot_top_body;
  using Clock = std::chrono::steady_clock;
  const auto start_lidar = Clock::now();
  const bool window = cfg_.window_s > 0;
  if (hits_ == 0) window_ = cfg_.window_s;
  if (window && !accumulate(f, top)) {
    // Never fit a truncated window, which might conceal another wire.
    scans_.clear();
    history_points_ = 0;
    active_from_ = -1;
    return reject(Status::invalid);
  }
  const auto wires = window
      ? extract_wires(merged_, top, cfg_,
                      hits_ > 0 ? &track_ : anchored_ ? &anchor_ : nullptr)
      : extract_wires(f.points_world, top, cfg_);
  out.lidar_ms = std::chrono::duration<double, std::milli>(Clock::now() - start_lidar).count();
  out.candidates = wires.size();
  wires_ = wires;

  // The prior is a coarse surveyed point in this local span, not a class label.
  // Never promote another line merely because it is closer to the aircraft.
  const Wire* best = nullptr;
  double score = std::numeric_limits<double>::infinity(), runner = score;
  for (const auto& w : wires) {
    const Vec d = w.foot_world - cfg_.prior_world;
    const double cross = std::abs(left(w.yaw).dot(d)) / cfg_.prior_lateral_gate;
    const double z = std::abs(d.z()) / cfg_.prior_height_gate;
    const double angle = std::abs(axis_delta(w.yaw, cfg_.prior_yaw)) / cfg_.prior_yaw_gate;
    if (!(cross <= 1 && z <= 1 && angle <= 1 && w.foot_world.z() > top.z())) continue;
    const double cost = std::hypot(cross, z) + 0.5 * angle;
    if (cost < score) {
      runner = score;
      score = cost;
      best = &w;
    } else {
      runner = std::min(runner, cost);
    }
  }
  // A failed fit or a shortfall of returns gives no pose for this frame, but one such frame is not
  // evidence of a loss: the shortfall test alone misfires in about 2 % of missions. If the same wire
  // passes again within max_age it resumes. For a wire that is gone the shortfall only grows.
  // A rival wire or an image conflict still requires full confirmation.
  const auto miss = [&] {
    const double resume = hits_ >= cfg_.confirm_frames ? f.stamp + cfg_.max_age : resume_until_;
    reject(Status::no_target);
    resume_until_ = resume;
    return out;
  };
  if (!best) return miss();
  if (runner - score <= cfg_.ambiguity_margin) return reject(Status::ambiguous);

  const Wire& w = *best;
  if (window && !still_visible(w)) return miss();
  if (window)
    window_ = std::clamp((window_ + 0.1) * cfg_.window_inliers / w.inliers,
                         std::min(0.5, cfg_.window_s), cfg_.window_s);
  const auto same_span = [&](const Wire& ref) {
    const Vec d = w.foot_world - ref.foot_world;
    return std::abs(left(ref.yaw).dot(d)) <= cfg_.track_lateral_gate &&
           std::abs(d.z()) <= cfg_.prior_height_gate * 0.5 &&
           std::abs(axis_delta(w.yaw, ref.yaw)) <= cfg_.track_yaw_gate;
  };
  // Report local geometric support separately from the surveyed identity.
  // Repeated observations of a different wire cannot replace a confirmed anchor.
  if (hits_ > 0 && !same_span(track_)) {
    hits_ = 0;
    have_image_track_ = false;
  }
  const bool was_confirmed = hits_ >= cfg_.confirm_frames;
  const double prev_resume = resume_until_;
  if (hits_ == 0 && anchored_ && f.stamp <= resume_until_ && same_span(track_))
    hits_ = cfg_.confirm_frames;
  resume_until_ = -1;
  track_ = w;
  if (hits_ < cfg_.confirm_frames) ++hits_;
  out.hits = hits_;
  if (anchored_ && !same_span(anchor_)) {
    have_image_track_ = false;
    out.status = Status::ambiguous;
    return out;
  }

  const double gap = w.foot_world.z() - top.z();
  double yaw = w.yaw;
  double lateral = left(yaw).dot(w.foot_world - top);
  // A single or brief dropped/glared image frame refuses to output a pose (no automatic
  // downgrade to lidar-only), but preserves quick-resume across max_age and keeps the radar window.
  const auto vision_miss = [&] {
    const double resume = was_confirmed ? f.stamp + cfg_.max_age : prev_resume;
    const double prev_window = window_;
    reject(Status::vision_missing);
    resume_until_ = resume;
    window_ = prev_window;
    return out;
  };
  if (cfg_.enable_vision && gap < cfg_.vision_range) {
    if (f.bgr.empty() || f.bgr.type() != CV_8UC3 || f.bgr.cols != cfg_.camera.width ||
        f.bgr.rows != cfg_.camera.height || !std::isfinite(f.image_stamp) || f.image_stamp < 0 ||
        std::abs(f.image_stamp - f.stamp) > cfg_.max_skew)
      return vision_miss();
    const auto start_image = Clock::now();
    out.vision = image_detector_(f, w, cfg_);
    out.vision_ms = std::chrono::duration<double, std::milli>(Clock::now() - start_image).count();
    const auto& v = out.vision;
    if (!v.found || !std::isfinite(v.yaw) || !std::isfinite(v.lateral))
      return vision_miss();
    if (std::abs(v.lateral - lateral) > cfg_.vision_lateral_gate ||
        std::abs(axis_delta(v.yaw, yaw)) > cfg_.vision_yaw_gate)
      return reject(Status::inconsistent);

    // Reproject the last visual line at the moving top before temporal filtering.
    double iy = v.yaw, il = v.lateral;
    if (have_image_track_) {
      const double prev = left(image_yaw_).dot(image_point_ - top);
      if (std::abs(prev - il) > cfg_.vision_lateral_gate ||
          std::abs(axis_delta(image_yaw_, iy)) > cfg_.vision_yaw_gate)
        return reject(Status::inconsistent);
      iy += 0.25 * axis_delta(image_yaw_, iy);
      il += 0.25 * (prev - il);
    }
    image_yaw_ = iy;
    image_point_ = top + il * left(iy);
    have_image_track_ = true;
    yaw += 0.5 * axis_delta(iy, yaw);
    lateral += 0.5 * (il - lateral);
  } else {
    have_image_track_ = false;
  }

  if (hits_ < cfg_.confirm_frames) {
    out.status = Status::tracking;
    return out;
  }
  const Vec forward = f.world_from_body.linear().col(0);
  if (!anchored_) {
    anchor_ = w;
    anchored_ = true;
  } else {
    // Gently refine anchor on unambiguous confirmed frames so slow wire sway or LIO drift
    // does not trigger permanent ambiguous lockouts, while abrupt jumps to rivals still fail.
    constexpr double kAnchorAlpha = 0.05;
    anchor_.foot_world += kAnchorAlpha * (w.foot_world - anchor_.foot_world);
    anchor_.yaw = std::remainder(anchor_.yaw + kAnchorAlpha * axis_delta(w.yaw, anchor_.yaw), 2 * pi);
    anchor_.sag += kAnchorAlpha * (w.sag - anchor_.sag);
    anchor_.slope += kAnchorAlpha * (w.slope - anchor_.slope);
  }
  out.status = Status::confirmed;
  out.foot_world = top + lateral * left(yaw) + gap * Vec::UnitZ();
  out.lateral = lateral;
  out.gap = gap;
  out.yaw_error = axis_delta(yaw, std::atan2(forward.y(), forward.x()));
  // Only wires below or near the target wire height can intrude into the ascent corridor.
  out.corridor_clear = std::none_of(wires.begin(), wires.end(), [&](const Wire& other) {
    return &other != &w &&
           other.foot_world.z() <= w.foot_world.z() + 0.30 &&
           std::abs(left(w.yaw).dot(other.foot_world - w.foot_world)) < cfg_.corridor_radius;
  });
  out.inliers = w.inliers;
  out.rms = w.rms;
  return out;
}
}  // namespace line_approach
