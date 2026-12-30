#include "line_approach/perception.hpp"
#include "scene.hpp"
#include <opencv2/imgproc.hpp>
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace line_approach;

namespace {
int cases = 0;
void check(bool pass, const char* what) {
  if (!pass) throw std::runtime_error(what);
  std::cout << "PASS " << ++cases << "  " << what << '\n';
}
void line(Frame& f, double y, double z, bool one_side = false) {
  for (int i = -110; i <= 110; ++i) {
    const double x = i * 0.05;
    if (std::abs(x) < 1.6 || (one_side && x < 0)) continue;
    f.points_world.emplace_back(x, y, z + 0.004 * x * x);
  }
}
Frame sample(double y = 0.15) {
  Frame f;
  f.world_from_body.translation() = Vec(0, 0, 2.2);
  line(f, y, 4);
  f.bgr = cv::Mat(480, 640, CV_8UC3, cv::Scalar(230, 211, 166));
  int u = cvRound(319.5 + 450 * y / 1.8);
  cv::line(f.bgr, {u,0}, {u,479}, cv::Scalar(41,45,47), 4);
  return f;
}

void run() {
  Config c;
  Perception p(c);
  auto f = sample();
  auto next = [&]() {
    f.stamp += .1;
    f.image_stamp = f.stamp + .01;
    return p.update(f);
  };
  check(next().status == Status::tracking && next().status == Status::tracking,
        "two acquisition frames do not expose pose");
  auto r = next();
  check(r.status == Status::confirmed && std::abs(r.gap - 1.5) < 0.001 &&
        std::abs(r.lateral - .15) < .003 && std::abs(r.yaw_error) < .001 &&
        (r.foot_world - Vec(0,.15,4)).norm() < .003 && r.vision.support > 0,
        "ENU, robot-top gap, positive left sign, independent image support");
  check(p.update(f).status == Status::invalid && next().hits == 1,
        "duplicate timestamp invalidates the track");
  next(); next();
  f.stamp += .31;
  check(next().hits == 1, "long dropout requires re-acquisition");
  next(); next();
  {
    const Cloud seen = f.points_world;
    const auto miss = [&](int frames) {
      f.points_world.clear();
      bool silent = true;
      for (int i = 0; i < frames; ++i) silent &= next().status == Status::no_target;
      f.points_world = seen;
      return silent;
    };
    check(miss(1) && next().status == Status::confirmed, "one failed fit keeps the confirmation");
    check(miss(5) && next().hits == 1, "repeated failed fits need full confirmation");
    next(); next();
    miss(1);
    f.points_world.clear();
    line(f, 0.40, 4);
    check(next().status != Status::confirmed, "a shifted wire cannot inherit the confirmation");
    p.reset();
    f = sample();
    next(); next(); next();
  }
  f.bgr = sample(.37).bgr;
  check(next().status == Status::inconsistent, "22 cm systematic camera offset");
  f.bgr = cv::Scalar(220,220,220);
  check(next().status == Status::vision_missing, "blank sky never confirms near target");
  f.bgr = sample().bgr;
  f.stamp += .1;
  f.image_stamp = f.stamp - .08;
  check(p.update(f).status == Status::vision_missing, "stale image");
  f.bgr.release();
  check(next().status == Status::vision_missing, "no automatic downgrade");
  c.enable_vision = false;
  p = Perception(c);
  next(); next();
  check(next().status == Status::confirmed, "explicit radar-only mode");
  f.points_world.clear();
  line(f, -1.2, 3.2);
  r = next();
  check(r.status == Status::no_target && std::isnan(r.gap) && !r.foot_world.allFinite(),
        "target missing, other wire remains, no stale pose");
  f = sample(.21);
  p.reset();
  line(f, -.21, 4);
  check(next().status == Status::ambiguous, "equally plausible wires rejected");
  f = sample(-.19);
  p.reset();
  line(f, -.19, 3.1);
  next(); next();
  r = next();
  check(r.status == Status::confirmed && r.candidates >= 2 &&
        std::abs(r.gap - 1.5) < .001 && std::abs(r.lateral + .19) < .001,
        "vertically stacked wires, negative lateral, no nearest-wire shortcut");
  f.points_world.clear();
  line(f, .2, 4, true);
  check(next().status == Status::no_target, "no extrapolation from one side");
  f.points_world.assign(20001, Vec(0,0,4));
  check(next().status == Status::no_target, "ROI overload rejects the entire frame");
  f.points_world.assign(30000, Vec(25,0,4));
  f.points_world.emplace_back(nan_value,0,3);
  line(f, .1, 4);
  check(next().hits == 1, "ROI clipping precedes fitting; NaN discarded");
  f.world_from_body.linear()(0,0) = -1;
  check(next().status == Status::invalid, "reject reflected pose");
  c.camera.body_from_camera.linear()(1,0) = -1;
  bool failed = false;
  try { Perception bad(c); } catch (const std::invalid_argument&) { failed = true; }
  check(failed, "reject mirrored camera extrinsics");
  c = Config();
  c.enable_vision = false;
  c.prior_yaw = pi;
  p = Perception(c);
  f = sample(.15);
  f.world_from_body.linear() = Eigen::AngleAxisd(-pi + .04, Vec::UnitZ()).toRotationMatrix();
  next(); next();
  r = next();
  check(r.status == Status::confirmed && std::abs(r.yaw_error + .04) < 1e-4 &&
        std::abs(r.lateral + .15) < .001, "line orientation across +/- pi");
  const auto ex = make_scene(7, 10, 1.5, true);
  p = Perception(survey(7, true));
  f = ex.frame;
  next(); next();
  r = next();
  check(r.status == Status::confirmed && r.vision.found &&
        (r.foot_world - ex.foot).norm() < .05, "disturbed tilted pose with nonzero offsets");
  c = Config();
  c.enable_vision = false;
  c.prior_world.y() = .27;
  p = Perception(c);
  f = sample(.32);
  line(f, 0, 3.65);
  next(); next();
  r = next();
  check(r.status == Status::confirmed && r.candidates == 2 &&
        std::abs(r.lateral - .32) < .001,
        "two in-gate lines, select surveyed wire over closer parallel wire");
  f.points_world.clear();
  line(f, 0, 3.65);
  check(next().status == Status::ambiguous, "reject abrupt switch to an in-gate competitor");
  f.stamp += 1;
  check(next().status == Status::ambiguous && next().status == Status::ambiguous &&
        next().status == Status::ambiguous, "no reassignment after a long dropout");
  f = sample();
  p = Perception(Config());
  f.bgr = cv::Scalar(225, 211, 190);
  cv::line(f.bgr, {309,0}, {410,479}, cv::Scalar(38,40,41), 4);
  check(next().status == Status::inconsistent, "camera heading conflict");
  f.points_world.clear();
  check(next().status == Status::no_target, "image alone cannot supply range");
  int calls = 0;
  p = Perception(Config(), [&](const Frame&, const Wire&, const Config&) -> Vision {
    ++calls;
    return {true, .15, 0, 32};
  });
  f = sample();
  next(); next();
  check(next().status == Status::confirmed && calls == 3, "replaceable vision frontend");
  c = Config();
  c.enable_vision = false;
  c.window_s = 5;
  p = Perception(c);
  f = sample();
  bool steady = true;
  for (int i = 0; i < 40; ++i) steady &= next().status == Status::confirmed || i < 2;
  check(steady, "dense accumulated returns stay confirmed");
  f.points_world.clear();
  check(next().status == Status::no_target, "accumulated history cannot hide a vanished wire");
  bool gone = true;
  for (int i = 0; i < 60; ++i) gone &= next().status != Status::confirmed;
  check(gone, "a vanished wire never resumes from its history");
  p = Perception(c);
  f = sample();
  Cloud wire;  // sparse, as from one Mid-360 scan. Losing a dense scan would be real evidence.
  for (std::size_t i = 0; i < 12; ++i) wire.push_back(f.points_world[i * f.points_world.size() / 12]);
  f.points_world = wire;
  for (int i = 0; i < 40; ++i) next();
  f.points_world.clear();
  const bool withheld = next().status == Status::no_target;
  f.points_world = wire;
  check(withheld && next().status == Status::confirmed, "one frame short of returns keeps the confirmation");
  f.stamp += .1;
  f.image_stamp = f.stamp;
  f.world_from_body.translation().z() = nan_value;
  r = p.update(f);
  check(r.status == Status::invalid && std::isnan(r.lateral), "invalid odometry hides estimate");

  // Regression A: single-frame vision dropout recovers without a 3-frame confirmation blackout,
  // while never downgrading to lidar-only or letting prolonged dropouts / conflicts skip re-acquire.
  {
    Config vc;
    Perception vp(vc);
    auto vf = sample();
    auto vnext = [&]() {
      vf.stamp += .1;
      vf.image_stamp = vf.stamp + .01;
      return vp.update(vf);
    };
    vnext(); vnext();
    check(vnext().status == Status::confirmed, "vision track confirmed before single-frame miss");
    const cv::Mat good_bgr = vf.bgr.clone();
    vf.bgr = cv::Mat(480, 640, CV_8UC3, cv::Scalar(220, 220, 220));
    const auto miss_r = vnext();
    check(miss_r.status == Status::vision_missing && std::isnan(miss_r.gap),
          "single blank frame refuses pose");
    vf.bgr = good_bgr.clone();
    check(vnext().status == Status::confirmed, "single-frame vision miss resumes immediately");
    // Two consecutive vision misses (0.2 s <= max_age 0.3 s) must also keep resume_until_ intact.
    vf.bgr = cv::Mat(480, 640, CV_8UC3, cv::Scalar(220, 220, 220));
    check(vnext().status == Status::vision_missing && vnext().status == Status::vision_missing,
          "two consecutive blank frames refuse pose");
    vf.bgr = good_bgr.clone();
    check(vnext().status == Status::confirmed, "two-frame vision miss within max_age resumes immediately");
    // Prolonged vision outage (> max_age) must still require full re-acquisition.
    vf.bgr.release();
    for (int i = 0; i < 4; ++i) check(vnext().status == Status::vision_missing, "outage stays unconfirmed");
    vf.bgr = good_bgr.clone();
    check(vnext().status == Status::tracking, "prolonged vision outage requires full re-acquisition");
    vnext();
    check(vnext().status == Status::confirmed, "re-acquired after prolonged vision outage");
    // Conflict (inconsistent) must never get quick resume.
    vf.bgr = sample(.37).bgr;
    check(vnext().status == Status::inconsistent, "conflict rejected");
    vf.bgr = good_bgr.clone();
    check(vnext().status == Status::tracking, "conflict requires full re-acquisition");
  }

  // Regression B: 5 s multi-scan accumulation near dense mast clutter must not deadlock at 20,000 ROI pts.
  {
    Config mc;
    mc.enable_vision = false;
    mc.window_s = 5.0;
    mc.roi_along = 12.0;
    Perception mp(mc);
    Frame mf;
    mf.world_from_body.translation() = Vec(0, 0, 2.2);
    line(mf, 0.15, 4.0);
    // Add 600 dense mast points per scan at x = 8 m (well inside roi_along=12 m):
    // 45 scans * ~750 pts/scan = ~33,750 pts > 20,000 single-fit cap.
    for (int i = 0; i < 600; ++i)
      mf.points_world.emplace_back(8.0 + 0.01 * (i % 10), 1.8 + 0.01 * ((i / 10) % 10),
                                   2.8 + 0.05 * (i / 100));
    int confirmed = 0;
    for (int k = 0; k < 45; ++k) {
      mf.stamp = 1.0 + 0.1 * k;
      const auto mr = mp.update(mf);
      if (k >= 2 && mr.status == Status::confirmed && std::abs(mr.lateral - 0.15) < 0.02)
        ++confirmed;
    }
    check(confirmed == 43, "multi-scan clutter accumulation never deadlocks past 20000 ROI points");
  }

  // Regression C: a wire well ABOVE the target wire must not block the ascent corridor,
  // while a wire below/at target level within corridor_radius still blocks it.
  {
    Config cc;
    cc.enable_vision = false;
    Perception cp(cc);
    Frame cf;
    cf.world_from_body.translation() = Vec(0, 0, 2.2);
    line(cf, 0.15, 4.0);   // target wire
    line(cf, 0.25, 5.5);   // upper shield wire 1.5 m above target
    for (int k = 0; k < 3; ++k) { cf.stamp = 1.0 + 0.1 * k; r = cp.update(cf); }
    check(r.status == Status::confirmed && r.corridor_clear,
          "wire well above target does not falsely block ascent corridor");
    line(cf, 0.40, 3.2);   // lower obstacle wire between robot top and target
    cf.stamp += 0.1;
    r = cp.update(cf);
    check(r.status == Status::confirmed && !r.corridor_clear,
          "wire below target within corridor_radius still blocks climb");
  }

  // Regression D: still_visible tolerates density drop on pitch/attitude change (e.g. 40 -> 8 pts/scan)
  // while still dropping quickly when the wire truly vanishes (0 pts/scan).
  {
    Config dc;
    dc.enable_vision = false;
    dc.window_s = 5.0;
    Perception dp(dc);
    Frame dense = sample();
    Cloud full_pts = dense.points_world;
    Cloud sparse_pts;
    for (std::size_t i = 0; i < 8; ++i)
      sparse_pts.push_back(full_pts[i * full_pts.size() / 8]);
    for (int k = 0; k < 25; ++k) {
      dense.stamp = 1.0 + 0.1 * k;
      dp.update(dense);
    }
    bool stayed = true;
    dense.points_world = sparse_pts;
    for (int k = 25; k < 35; ++k) {
      dense.stamp = 1.0 + 0.1 * k;
      stayed &= dp.update(dense).status == Status::confirmed;
    }
    check(stayed, "still_visible does not false-drop when wire density drops from 40+ to 8 pts/scan");
    // Localized single-abscissa dropper/mast clutter (6 pts at one x) must NOT keep a vanished wire alive.
    dense.points_world.clear();
    for (int j = 0; j < 6; ++j)
      dense.points_world.emplace_back(2.0 + 0.005 * j, 0.15, 4.0 + 0.004 * 4.0);
    bool dropped_clutter = false;
    for (int k = 0; k < 4; ++k) {
      dense.stamp += 0.1;
      if (dp.update(dense).status == Status::no_target) dropped_clutter = true;
    }
    check(dropped_clutter, "still_visible drops vanished wire despite localized single-cell clutter");
    dense.points_world.clear();
    dense.stamp += 0.1;
    check(dp.update(dense).status == Status::no_target, "still_visible still drops immediately at 0 pts");
  }

  // Regression E: gradual wire sway / LIO drift (12 cm over 20 frames) stays confirmed instead of
  // locking into permanent ambiguous at 10 cm, while abrupt jump to a rival still rejects.
  {
    Config sc;
    sc.enable_vision = false;
    Perception sp(sc);
    Frame sf;
    sf.world_from_body.translation() = Vec(0, 0, 2.2);
    for (int k = 0; k < 3; ++k) {
      sf.points_world.clear();
      line(sf, 0.15, 4.0);
      sf.stamp = 1.0 + 0.1 * k;
      r = sp.update(sf);
    }
    check(r.status == Status::confirmed, "confirmed before slow sway");
    bool tracked = true;
    for (int k = 1; k <= 20; ++k) {
      sf.points_world.clear();
      line(sf, 0.15 + 0.006 * k, 4.0);  // drifts 12 cm total to y = 0.27
      sf.stamp += 0.1;
      tracked &= sp.update(sf).status == Status::confirmed;
    }
    check(tracked, "gradual 12 cm wire sway/LIO drift remains confirmed");
  }

  // Regression F: camera Brown-Conrady distortion is undistorted in detect_image.
  {
    Config dc;
    dc.camera.distortion = {-0.25, 0.08, 0.002, -0.002, 0.0};
    Frame df;
    df.world_from_body.translation() = Vec(0, 0, 2.2);
    df.bgr = cv::Mat(480, 640, CV_8UC3, cv::Scalar(230, 211, 166));
    const Pose cam_w = df.world_from_body * dc.camera.body_from_camera;
    const auto& k = dc.camera;
    const double y_true = 0.28, z_wire = 4.0;
    std::vector<cv::Point> curve;
    for (int i = -150; i <= 150; ++i) {
      const Vec pw(i * 0.015, y_true, z_wire);
      const Vec pc = cam_w.inverse() * pw;
      if (pc.z() <= 0.1) continue;
      const double x = pc.x() / pc.z(), y = pc.y() / pc.z();
      const double r2 = x * x + y * y;
      const double rad = 1.0 + r2 * (k.distortion[0] + r2 * (k.distortion[1] + r2 * k.distortion[4]));
      const double xd = x * rad + 2 * k.distortion[2] * x * y + k.distortion[3] * (r2 + 2 * x * x);
      const double yd = y * rad + k.distortion[2] * (r2 + 2 * y * y) + 2 * k.distortion[3] * x * y;
      const int u = cvRound(k.fx * xd + k.cx), v = cvRound(k.fy * yd + k.cy);
      if (u >= 0 && u < k.width && v >= 0 && v < k.height) curve.emplace_back(u, v);
    }
    for (std::size_t i = 1; i < curve.size(); ++i)
      cv::line(df.bgr, curve[i - 1], curve[i], cv::Scalar(40, 44, 46), 4);
    Wire w{};
    w.foot_world = Vec(0, y_true, z_wire);
    w.yaw = 0;
    Config no_dist = dc;
    no_dist.camera.distortion = {0, 0, 0, 0, 0};
    const auto raw_v = detect_image(df, w, no_dist);
    const auto corr_v = detect_image(df, w, dc);
    check(corr_v.found && std::abs(corr_v.lateral - y_true) < 0.01 && std::abs(corr_v.yaw) < 0.02 &&
          (!raw_v.found || std::abs(raw_v.lateral - y_true) > std::abs(corr_v.lateral - y_true)),
          "camera distortion coefficients undistort wire observations");
  }

  // Target selection: candidates are listed, and a chosen wire becomes the prior.
  {
    c = Config();
    c.enable_vision = false;
    p = Perception(c);
    f = sample();
    f.points_world.clear();
    f.stamp = 0;
    line(f, -1.2, 4);
    line(f, 1.2, 4);
    next(); next();
    check(next().status == Status::no_target && p.candidates().size() == 2,
          "two wires outside the prior gate are listed as candidates");
    const Wire chosen = p.candidates()[0].foot_world.y() > 0 ? p.candidates()[0] : p.candidates()[1];
    check(p.set_target(chosen.foot_world, chosen.yaw) && !p.set_target(Vec(nan_value, 0, 4), 0),
          "set_target accepts a finite wire and refuses NaN");
    next(); next();
    const auto sel = next();
    check(sel.status == Status::confirmed && std::abs(sel.lateral - 1.2) < 0.01,
          "the selected wire is confirmed after the usual frames");
  }

  // A bright line on a dark background is found only when vision_bright_lines is set.
  {
    Config bc;
    Frame bf = sample();
    bf.bgr = cv::Mat(480, 640, CV_8UC3, cv::Scalar(60, 60, 60));
    const int u = cvRound(319.5 + 450 * 0.15 / 1.8);
    cv::line(bf.bgr, {u, 0}, {u, 479}, cv::Scalar(235, 235, 235), 4);
    Wire w{};
    w.foot_world = Vec(0, 0.15, 4);
    w.yaw = 0;
    const auto off = detect_image(bf, w, bc);
    bc.vision_bright_lines = true;
    const auto on = detect_image(bf, w, bc);
    check(!off.found && on.found && std::abs(on.lateral - 0.15) < 0.01,
          "bright wire is detected only when vision_bright_lines is on");
    check(detect_image(sample(), w, bc).found, "dark wire is still detected with bright lines enabled");

    // Dark wire immediately next to a wider bright glare strip must not merge runs or shift center.
    Frame glare = sample();
    glare.bgr = cv::Mat(480, 640, CV_8UC3, cv::Scalar(150, 150, 150));
    cv::line(glare.bgr, {u, 0}, {u, 479}, cv::Scalar(40, 40, 40), 4);
    cv::line(glare.bgr, {u + 6, 0}, {u + 6, 479}, cv::Scalar(245, 245, 245), 8);
    const auto gv = detect_image(glare, w, bc);
    check(gv.found && std::abs(gv.lateral - 0.15) < 0.005,
          "adjacent bright glare does not merge with or shift dark wire");
  }
}
}  // namespace

int main() {
  try { run(); }
  catch (const std::exception& e) {
    std::cerr << "FAIL " << e.what() << '\n';
    return 1;
  }
  return 0;
}
