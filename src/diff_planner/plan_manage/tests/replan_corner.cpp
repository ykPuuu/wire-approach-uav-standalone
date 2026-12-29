#include <plan_manage/planner_manager.h>
#include <sensor_msgs/point_cloud2_iterator.h>

using Eigen::Vector3d;

int main(int argc, char **argv)
{
  ros::init(argc, argv, "drone_0_diff_planner_node");
  ros::NodeHandle nh("~");
  nh.setParam("grid_map/virtual_ceil", 5.20006);
  nh.setParam("optimization/obstacle_clearance", 0.3);
  diff_planner::DiffPlannerManager manager;
  manager.initPlanModules(nh, std::make_shared<diff_planner::PlanningVisualization>(nh));
  auto odom = nh.advertise<nav_msgs::Odometry>("grid_map/odom", 1);
  auto cloud = nh.advertise<sensor_msgs::PointCloud2>("grid_map/cloud", 1);

  // Approximate the post seen on the outbound leg. The original trace contains
  // commands, not a snapshot of the occupancy buffer.
  const Vector3d center(-1.915243, -4.069885, 4.7);
  const Vector3d goal(-0.205066, -2.49874, 4.70006);
  nav_msgs::Odometry pose;
  pose.pose.pose.position.x = -2.75315;
  pose.pose.pose.position.y = -3.56902;
  pose.pose.pose.position.z = 4.79633;
  pose.pose.pose.orientation.w = 1.0;
  const std::string mode = argc > 1 ? argv[1] : "dense";
  const auto observe = [&](bool sparse) {
    sensor_msgs::PointCloud2 post;
    sensor_msgs::PointCloud2Modifier mod(post);
    mod.setPointCloud2FieldsByString(1, "xyz");
    const int rays = sparse ? 1 : 32;
    mod.resize(rays * 21);
    sensor_msgs::PointCloud2Iterator<float> x(post, "x"), y(post, "y"), z(post, "z");
    for (int i = 0; i < rays; ++i)
      for (int k = -10; k <= 10; ++k, ++x, ++y, ++z)
      {
        *x = sparse ? -1.99 : center.x() + 0.15 * std::cos(i * M_PI / 16);
        *y = sparse ? -3.98 : center.y() + 0.15 * std::sin(i * M_PI / 16);
        *z = center.z() + 0.15 * k;
      }
    const Vector3d edge(-2.59, -3.49, 4.7);
    for (int i = 0; i < 50; ++i)
    {
      odom.publish(pose);
      ros::spinOnce();
      cloud.publish(post);
      ros::WallDuration(0.02).sleep();
      ros::spinOnce();
      if (manager.grid_map_->getInflateOccupancy(center) &&
          (manager.grid_map_->getInflateOccupancy(edge) != 0) == !sparse)
        return true;
    }
    return false;
  };
  if (!observe(mode != "dense") || manager.grid_map_->getInflateOccupancy(goal))
    return 2;

  struct State { Vector3d p, v, a; };
  const State states[] = {
      {{-2.75315, -3.56902, 4.79633}, {0.49277, 0.21891, -0.01876}, {0.027, -0.084, 0.002}},
      {{-2.59909, -3.49446, 4.76621}, {0.05551, 0.21237, -0.02068}, {0.028, 0.3575, -0.007}},
      {{-3.29074, -3.89716, 4.84412}, {0.30843, 0.39944, -0.03027}, {0.26, -0.21, 0.007}}};

  int failures = 0;
  for (int index = 0; index < 3; ++index)
  {
    if ((mode == "late") != (index == 2))
      continue;
    State s = states[index];
    auto &result = manager.traj_.local_traj;
    const bool blocked = mode == "dense" && index == 1;
    bool ok = false;
    int hits = 0, replans = 0;
    // Replan at the original cadence until the goal is within reach.
    for (; replans < 16; ++replans)
    {
      const int old_id = result.traj_id;
      if ((manager.grid_map_->getInflateOccupancy(s.p) != 0) != blocked)
        break;
      const bool planned = manager.reboundReplan(s.p, s.v, s.a, goal, Vector3d::Zero(), true, false, true) ||
                           manager.reboundReplan(s.p, s.v, s.a, goal, Vector3d::Zero(), true, true, true);
      if (blocked)
      {
        ok = !planned && result.traj_id == old_id;
        break;
      }
      if (!planned || result.traj_id <= old_id || !(result.duration > 0 && result.duration < 60))
        break;
      const auto &path = result.traj;
      for (double t = 0; t < result.duration; t += 0.005)
        hits += manager.grid_map_->getInflateOccupancy(path.getPos(t)) != 0;
      if (hits || (path.getPos(0) - s.p).norm() > 1e-5 ||
          (path.getVel(0) - s.v).norm() > 1e-5 || (path.getAcc(0) - s.a).norm() > 1e-5 ||
          (path.getPos(result.duration) - goal).norm() > 1e-5 || path.getVel(result.duration).norm() > 1e-5)
        break;
      const double dt = mode == "late" && replans == 1 ? 0.4 : 1.015;
      if (result.duration <= dt || (path.getPos(dt) - goal).norm() < 0.1)
      {
        ok = true;
        break;
      }
      s = {path.getPos(dt), path.getVel(dt), path.getAcc(dt)};
      // Fill in the near corner 1.415 s after the initial sparse scan.
      if (mode == "late" && replans == 1 && !observe(false))
        return 3;
    }
    std::cout << "CORNER " << mode << " start=" << states[index].p.transpose()
              << " expected=" << (blocked ? "reject" : "detour")
              << " replans=" << replans << " hits=" << hits << " pass=" << ok << std::endl;
    failures += !ok;
  }
  return failures != 0;
}
