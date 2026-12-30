#include "line_approach/approach.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>

using namespace line_approach;
using V3 = Eigen::Vector3d;

namespace {
int failures = 0;
void check(bool ok, const char* what) {
  if (!ok) { ++failures; std::cerr << "FAIL " << what << '\n'; }
}
ApproachConfig config() {
  ApproachConfig c;
  c.fence_point = V3(0, -1.5, 0);
  c.fence_normal = V3(0, 1, 0);
  return c;
}
template <class F> bool throws(F f) {
  try { f(); } catch (const std::invalid_argument&) { return true; }
  return false;
}
// Wire along +X (east), so the field side is +Y (north) and up is +Z: the ENU convention.
struct Bench {
  Approach control{config()};
  ApproachInput in;
  ApproachOutput out;
  V3 wire{0, 0.3, 5};
  Bench() {
    in.odometry_ok = true;
    in.vehicle.p = in.reference.p = V3(0, 0, 1.7);
  }
  void step(bool see = true) {
    in.stamp += 0.01;
    in.start = true;
    in.sighting.reset();
    if (see) {
      Sighting s;
      s.stamp = in.stamp;
      s.confirmed = true;
      s.foot = wire;
      s.foot.x() = in.vehicle.p.x();
      in.sighting = s;
    }
    out = control.update(in);
    if (out.active) in.vehicle.p = out.setpoint.p, in.vehicle.v = out.setpoint.v;
  }
  void until(Phase phase) { for (int i = 0; i < 20000 && out.phase != phase; ++i) step(); }
};
}  // namespace

int main() {
  check(throws([] { Approach a{ApproachConfig()}; }), "a fence is mandatory");
  check(throws([] { auto c = config(); c.target_gap = 0.65; Approach a(c); }), "target too close to minimum");
  check(throws([] { auto c = config(); c.target_gap = 0.90; Approach a(c); }), "target inside hover_gap_tol margin");
  check(throws([] { auto c = config(); c.target_gap = c.max_target_gap + 0.1; Approach a(c); }), "target above max_target_gap");
  check(throws([] { auto c = config(); c.max_climb = std::nan(""); Approach a(c); }), "NaN limit");

  {
    Bench b;
    b.until(Phase::align);
    check(b.out.lateral > 0.25, "a wire to the north is a positive lateral offset");
    b.until(Phase::hover);
    check((b.out.setpoint.p - V3(0, 0.3, 3.7)).norm() < 0.05, "ENU hover point below the wire");
    // A wire that sinks slowly onto the vehicle must never see a command inside min_gap.
    bool safe = true, retreated = false;
    for (int i = 0; i < 6000; ++i) {
      if (b.out.phase == Phase::hover) b.wire.z() -= 0.004;
      b.in.vehicle.p = V3(0, 0.3, 3.7);  // vehicle does not follow
      b.step();
      if (b.out.phase == Phase::hover) safe &= b.wire.z() - b.out.setpoint.p.z() - 0.3 >= 0.6;
      retreated |= b.out.phase == Phase::retreat;
    }
    check(safe && retreated, "sinking wire");
  }
  {
    // Kalman wire estimate: at 10 Hz the gain is about the old 0.3; faster sightings weigh less each.
    double slow = 0, fast = 0;
    for (double dt : {0.1, 0.01}) {
      Approach ctrl(config());
      ApproachInput in;
      in.odometry_ok = true;
      in.start = true;
      in.vehicle.p = in.reference.p = V3(0, 0, 1.7);
      ApproachOutput out;
      for (int i = 0; i < 2; ++i) {
        in.stamp = 0.1 + i * dt;
        Sighting s;
        s.stamp = in.stamp;
        s.confirmed = true;
        s.foot = V3(0, 0.3, 5.0 + 0.1 * i);
        in.sighting = s;
        out = ctrl.update(in);
      }
      const double step = out.gap - 3.0;  // gap = wire height - robot top height
      (dt > 0.05 ? slow : fast) = step;
    }
    check(slow > 0.02 && slow < 0.04 && fast > 0 && fast < slow, "Kalman gain follows the sighting interval");
  }
  {
    // Hover height changes at run time: limits, slew rate, no retreat while hovering.
    const auto c = config();
    const char* why = nullptr;
    check(!valid_target_gap(c, std::nan(""), &why) && why, "NaN hover gap refused");
    check(!valid_target_gap(c, 0.9) && !valid_target_gap(c, c.max_target_gap + 0.1) &&
          !valid_target_gap(c, -1.0), "hover gap outside the limits refused");
    check(valid_target_gap(c, 1.3) && valid_target_gap(c, c.max_target_gap), "valid hover gap accepted");
    Bench b;
    b.until(Phase::hover);
    b.in.target_gap = 0.5;  // too close: ignored
    for (int i = 0; i < 100; ++i) b.step();
    check(std::abs(b.out.target_gap - c.target_gap) < 1e-9, "invalid hover gap request ignored");
    for (double goal : {1.3, 0.97}) {
      b.in.target_gap = goal;
      bool stayed = true, slow = true;
      double previous = b.out.target_gap, min_gap = 1e9;
      for (int i = 0; i < 4000; ++i) {
        b.step();
        stayed &= b.out.phase == Phase::hover;
        slow &= std::abs(b.out.target_gap - previous) <= c.gap_rate * 0.01 + 1e-9;
        previous = b.out.target_gap;
        min_gap = std::min(min_gap, b.wire.z() - b.out.setpoint.p.z() - c.robot_top_body.z());
      }
      check(stayed, "changing the hover height does not retreat");
      check(slow, "commanded hover gap moves no faster than gap_rate");
      check(min_gap >= c.min_gap + c.gap_margin, "hover height change keeps the minimum gap");
      check(std::abs(b.wire.z() - b.out.setpoint.p.z() - c.robot_top_body.z() - goal) < 0.05,
            "hover settles at the requested gap");
    }
  }
  {
    // Sustained tilt: trim_ brings the true world top point to target_gap with zero steady-state
    // error, while the hard ceiling never relaxes above the level ceiling when tilted and still
    // tightens if an off-center robot top tilts higher than level.
    Bench b;
    const auto c = config();
    b.in.vehicle.R = Eigen::AngleAxisd(0.3, V3::UnitY()).toRotationMatrix();
    b.until(Phase::hover);
    for (int i = 0; i < 600; ++i) b.step();  // allow trim_ to settle under constant tilt
    const double top_z = (b.in.vehicle.R * c.robot_top_body).z();
    const double actual_gap = b.wire.z() - (b.out.setpoint.p.z() + top_z);
    check(std::abs(actual_gap - c.target_gap) < 0.03 && std::abs(b.out.lateral) < 0.03,
          "sustained tilt settles at requested wire-to-top gap and zero lateral error");

    // Ceiling must not relax when centered top tilts down (cos(0.3) < 1).
    const double level_ceiling = b.wire.z() - c.min_gap - c.gap_margin - c.robot_top_body.z();
    const double target_low_z = b.out.setpoint.p.z() + c.min_gap + c.gap_margin + c.robot_top_body.z() - 0.005;
    b.wire.z() = 0.5 * (b.wire.z() + target_low_z);  // two steps stay within jump_z (0.25 m)
    b.step();
    b.wire.z() = target_low_z;
    b.step();
    const double expected_level_ceil = b.wire.z() - c.min_gap - c.gap_margin - c.robot_top_body.z();
    check(b.out.setpoint.p.z() <= expected_level_ceil + 1e-6 && expected_level_ceil < level_ceiling,
          "tilted ceiling never relaxes above the level ceiling");

    // Off-center forward top pitched nose-up (negative pitch around Y lifts +X) tightens ceiling.
    auto oc = config();
    oc.robot_top_body = V3(0.20, 0.0, 0.30);
    Approach octrl(oc);
    ApproachInput oin;
    oin.odometry_ok = true;
    oin.vehicle.p = oin.reference.p = V3(0, 0, 1.7);
    oin.vehicle.R = Eigen::AngleAxisd(-0.3, V3::UnitY()).toRotationMatrix();  // nose up lifts +X
    const double raised_top_z = (oin.vehicle.R * oc.robot_top_body).z();
    ApproachOutput oout;
    for (int i = 0; i < 20000 && oout.phase != Phase::hover; ++i) {
      oin.stamp += 0.01;
      oin.start = true;
      Sighting s{oin.stamp, true, false, true, V3(oin.vehicle.p.x(), 0.3, 5.0), 0.0};
      oin.sighting = s;
      oout = octrl.update(oin);
      if (oout.active) oin.vehicle.p = oout.setpoint.p, oin.vehicle.v = oout.setpoint.v;
    }
    check(oout.phase == Phase::hover, "off-center tilted vehicle reaches hover");
    for (int i = 0; i < 600; ++i) {
      oin.stamp += 0.01;
      oin.sighting = Sighting{oin.stamp, true, false, true, V3(oin.vehicle.p.x(), 0.3, 5.0), 0.0};
      oout = octrl.update(oin);
      if (oout.active) oin.vehicle.p = oout.setpoint.p, oin.vehicle.v = oout.setpoint.v;
    }
    // Step the wire down once at 10 Hz so the Kalman filter tracks it, then drop into the raised
    // off-center top margin (within jump_z) while the level-only ceiling still sits above cur_z.
    oin.stamp += 0.1;
    oin.sighting = Sighting{oin.stamp, true, false, true, V3(oin.vehicle.p.x(), 0.3, 4.78), 0.0};
    oout = octrl.update(oin);
    const double cur_z = oout.setpoint.p.z();
    const double wz2 = cur_z + raised_top_z + oc.min_gap + oc.gap_margin - 0.02;
    oin.stamp += 0.01;
    oin.sighting = Sighting{oin.stamp, true, false, true, V3(oin.vehicle.p.x(), 0.3, wz2), 0.0};
    oout = octrl.update(oin);
    const double strict_ceil = wz2 - oc.min_gap - oc.gap_margin - raised_top_z;
    const double level_ceil = wz2 - oc.min_gap - oc.gap_margin - oc.robot_top_body.z();
    check(raised_top_z > oc.robot_top_body.z() + 0.03 && level_ceil > cur_z &&
          oout.setpoint.p.z() <= strict_ceil + 1e-6 && oout.limited,
          "off-center top tilted upward tightens hard ceiling");
  }
  {
    Bench b;
    b.until(Phase::ascend);
    b.in.takeover = true;
    b.step();
    check(!b.out.active && b.out.phase == Phase::idle && b.out.reason == Reason::takeover, "takeover stops at once");
    b.in.takeover = false;
    for (int i = 0; i < 100; ++i) b.step();
    check(!b.out.active, "start held high does not restart after a takeover");
  }
  {
    Bench b;
    b.until(Phase::ascend);
    b.in.takeover = true;
    b.in.stamp -= 25;  // the clock was set back
    check(!b.control.update(b.in).active, "takeover works while the clock stands still");
  }
  {
    Bench b;
    b.in.takeover = true;
    b.step();
    check(!b.out.active, "no start while the pilot has the vehicle");
  }
  {
    Bench b;
    b.in.reference.p.x() += 0.8;
    b.step();
    check(!b.out.active && b.out.reason == Reason::refused, "reference far from the vehicle");
  }
  {
    Bench b;
    b.in.reference.p.y() = b.in.vehicle.p.y() = -2;
    b.step();
    check(!b.out.active && b.out.reason == Reason::refused, "start outside the fence");
  }
  {
    // Regression I: when wind pushes the vehicle across the fence near the boundary,
    // retreat must actively pull the setpoint back into the safe field side, not sit at the fence edge.
    auto fc = config();
    fc.fence_point = V3(0, -0.05, 0);  // fence just 5 cm to the track (-Y) side of the wire
    Approach ctrl(fc);
    ApproachInput in;
    in.odometry_ok = true;
    in.vehicle.p = in.reference.p = V3(0, 0.0, 1.7);
    ApproachOutput out;
    auto step = [&] {
      in.stamp += 0.01;
      in.start = true;
      Sighting s;
      s.stamp = in.stamp;
      s.confirmed = true;
      s.foot = V3(in.vehicle.p.x(), 0.0, 5.0);
      in.sighting = s;
      out = ctrl.update(in);
      if (out.active) in.vehicle.p = out.setpoint.p, in.vehicle.v = out.setpoint.v;
    };
    for (int i = 0; i < 5000 && out.phase != Phase::ascend; ++i) step();
    in.vehicle.p.y() = -0.15;  // blown 10 cm across the fence toward the track
    step();
    check(out.phase == Phase::retreat && out.reason == Reason::fence, "fence violation triggers retreat");
    for (int i = 0; i < 5000 && out.phase != Phase::done; ++i) step();
    check(out.setpoint.p.y() - fc.fence_point.y() >= 0.45,
          "fence retreat pulls setpoint at least 0.45 m inside the safe field side");
  }
  {
    Bench b;
    b.until(Phase::hover);
    b.in.vehicle.p.x() = std::nan("");
    b.step();
    check(!b.out.active && b.out.reason == Reason::odometry, "NaN odometry");
  }
  {
    // Random sightings, including garbage, must never break the command limits.
    std::mt19937 rng(5);
    std::uniform_real_distribution<double> u(-1, 1);
    bool finite = true, smooth = true;
    for (int run = 0; run < 200; ++run) {
      Bench b;
      Setpoint prev = b.in.reference;
      for (int i = 0; i < 3000; ++i) {
        b.wire = V3(0, 0.3 + 0.2 * u(rng), 5 + 0.2 * u(rng));
        if (u(rng) > 0.9) b.wire.z() = std::nan("");
        b.step(u(rng) > -0.8);
        if (!b.out.active) break;
        const auto& s = b.out.setpoint;
        finite &= s.p.allFinite() && s.v.allFinite() && std::isfinite(s.yaw);
        if (!b.out.limited)
          smooth &= (s.v - prev.v).norm() <= 0.3 * 0.01 + 1e-9 && (s.p - prev.p - s.v * 0.01).norm() < 1e-9;
        prev = s;
      }
    }
    check(finite, "finite commands");
    check(smooth, "bounded acceleration under random sightings");
  }
  {
    Setpoint from, to;
    from.p = V3(1, 2, 3); from.v = V3(0.1, 0, -0.1); from.yaw = 3.1;
    to.p = V3(1.2, 1.9, 3.1); to.yaw = -3.1;
    Handover h(from, to);
    Setpoint prev = from;
    bool smooth = true;
    int n = 0;
    for (; n < 3000 && !h.settled(); ++n) {
      const auto s = h.step(to, 0.01);
      smooth &= (s.p - prev.p).norm() < 0.0035 && (s.v - prev.v).norm() < 0.0031 &&
                std::abs(std::remainder(s.yaw - prev.yaw, 2 * M_PI)) < 0.0035;
      prev = s;
    }
    check(smooth && h.settled() && (prev.p - to.p).norm() < 2e-3, "handover is continuous and settles");
  }
  std::cout << (failures ? "FAILED" : "approach checks passed") << '\n';
  return failures != 0;
}
