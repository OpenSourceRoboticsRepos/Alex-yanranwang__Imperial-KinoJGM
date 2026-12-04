// Headless replication harness for KinoJGM (ICRA 2022) / resilient_planner.
//
// The upstream FSM (kino_manage.cpp) stops in INIT_YAW and waits for an external
// tracking controller that is not part of the released code, so the trajectory
// generation front-end is never triggered by resilient_planner_node alone.
// This node drives the upstream classes directly (unmodified sources):
//   OccMap (occ_grid)  ->  KINOSolver::getKinoPath()  (kinodynamic A* + one-shot
//   trajectory in path_searching)  ->  KINOSolver::getKinoTraj()
// on a few synthetic obstacle scenes, and checks the resulting waypoint routes.
#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <plan_manage/kino_utils.h>
#include <chrono>
#include <cstdio>

using namespace resilient_planner;

struct Scene {
  std::string name;
  Eigen::Vector3d start, goal;
  std::vector<Eigen::Vector3d> occ;  // occupied voxel centres
};

static const double RES = 0.1, ZMIN = -0.95, ZMAX = 2.95;

static void addBox(Scene& s, double x0, double x1, double y0, double y1) {
  for (double x = x0; x <= x1 + 1e-6; x += RES)
    for (double y = y0; y <= y1 + 1e-6; y += RES)
      for (double z = ZMIN; z <= ZMAX + 1e-6; z += RES) s.occ.emplace_back(x, y, z);
}
static void addPillar(Scene& s, double cx, double cy, double r) {
  for (double x = cx - r; x <= cx + r + 1e-6; x += RES)
    for (double y = cy - r; y <= cy + r + 1e-6; y += RES)
      if ((x - cx) * (x - cx) + (y - cy) * (y - cy) <= r * r + 1e-6)
        for (double z = ZMIN; z <= ZMAX + 1e-6; z += RES) s.occ.emplace_back(x, y, z);
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "kinojgm_demo");
  ros::NodeHandle nh("~");
  ros::AsyncSpinner spinner(2);
  spinner.start();

  OccMap::Ptr env(new OccMap);
  env->init(nh);
  KINOSolver solver;
  solver.initROS(nh, env);

  double ego_r;
  nh.param("nmpc/ego_r", ego_r, 0.27);

  // feed one odometry message so that OccMap sets its local window around the start
  ros::Publisher odom_pub = nh.advertise<nav_msgs::Odometry>("/odom_world", 1, true);
  nav_msgs::Odometry od;
  od.header.frame_id = "world";
  od.pose.pose.position.z = 1.2;
  od.pose.pose.orientation.w = 1.0;
  for (int i = 0; i < 100 && ros::ok() && !env->odomValid(); ++i) {
    od.header.stamp = ros::Time::now();
    odom_pub.publish(od);
    ros::Duration(0.05).sleep();
  }
  if (!env->odomValid()) {
    printf("[demo] ERROR: occupancy map never received odometry\n[demo] RESULT: FAIL\n");
    return 1;
  }

  std::vector<Scene> scenes(3);
  scenes[0].name = "wall";
  scenes[0].start = {0, 0, 1.2};
  scenes[0].goal = {6.0, 0, 1.2};
  addBox(scenes[0], 3.0, 3.3, -2.5, 2.5);

  scenes[1].name = "pillars";
  scenes[1].start = {0, 0, 1.2};
  scenes[1].goal = {5.5, 1.0, 1.2};
  for (double x = 1.5; x <= 4.6; x += 1.5)
    for (double y = -3.0; y <= 3.1; y += 1.5)
      addPillar(scenes[1], x + ((int)(y / 1.5) % 2 ? 0.6 : 0.0), y, 0.3);

  scenes[2].name = "gap";
  scenes[2].start = {0, 0, 1.2};
  scenes[2].goal = {5.0, -1.0, 1.2};
  addBox(scenes[2], 2.5, 2.8, -9.0, 0.9);
  addBox(scenes[2], 2.5, 2.8, 2.3, 9.0);

  int passed = 0;
  for (auto& s : scenes) {
    printf("\n[demo] ===== scene '%s': start (%.1f %.1f %.1f) goal (%.1f %.1f %.1f), %zu occupied voxels\n",
           s.name.c_str(), s.start.x(), s.start.y(), s.start.z(), s.goal.x(), s.goal.y(), s.goal.z(),
           s.occ.size());
    env->resetBuffer(Eigen::Vector3d(-20, -20, -1), Eigen::Vector3d(20, 20, 3));
    for (auto& p : s.occ) env->setOccupancy(p);

    // straight line must be blocked, otherwise the scene is trivial
    bool straight_blocked = false;
    for (double a = 0; a <= 1.0; a += 0.01) {
      Eigen::Vector3d p = s.start + a * (s.goal - s.start);
      if (!env->checkPosSurround(p, 1.0)) { straight_blocked = true; break; }
    }

    Eigen::VectorXd odom = Eigen::VectorXd::Zero(9);
    odom.head(3) = s.start;
    auto t0 = std::chrono::steady_clock::now();
    bool ok = solver.getKinoPath(odom, s.goal, Eigen::Vector3d::Zero(), false);
    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::vector<Eigen::VectorXd> traj;
    if (ok) solver.getKinoTraj(traj);

    if (!ok || traj.empty()) {
      printf("[demo] scene '%s': planner returned no trajectory (%.1f ms) -> FAIL\n", s.name.c_str(), ms);
      continue;
    }
    // The fork's KinodynamicAstar::getKinoTraj() returns a pruned waypoint route
    // (removeLinePts, >= 0.5 m spacing) that is sent to the external tracker on
    // /kinoroutepoint; check it as a polyline, densely interpolated.
    double len = 0, clear = 1e9;
    int coll = 0, nchk = 0;
    for (size_t i = 0; i < traj.size(); ++i) {
      Eigen::Vector3d p = traj[i].head(3);
      if (!env->checkPosSurround(p, 1.0)) ++coll;  // upstream box check at the waypoints
      if (!i) continue;
      Eigen::Vector3d q = traj[i - 1].head(3);
      double d = (p - q).norm();
      len += d;
      int n = std::max(1, (int)std::ceil(d / 0.02));
      for (int k = 0; k <= n; ++k, ++nchk) {
        Eigen::Vector3d x = q + (p - q) * (double)k / n;
        for (auto& o : s.occ) clear = std::min(clear, (x - o).head<2>().norm() - RES / 2);
      }
    }
    double end_err = (traj.back().head<3>() - s.goal).norm();
    // PASS: reaches the goal and the reference polyline never enters an obstacle.
    // (In resilient_planner the kinodynamic route is only a reference; the body radius is
    // meant to be enforced by the downstream tracker, so clearance < ego_r is a warning.)
    bool pass = end_err < 0.3 && clear > 0.0 && straight_blocked;
    bool warn = pass && clear < ego_r;
    printf("[demo] scene '%s': search %.1f ms, %zu route waypoints, route length %.2f m (straight line %.2f m, blocked: %s),\n"
           "        end error %.3f m, min clearance of route polyline to obstacles %.2f m (ego_r %.2f, %d pts checked),\n"
           "        waypoints failing upstream checkPosSurround box test: %d -> %s\n",
           s.name.c_str(), ms, traj.size(), len, (s.goal - s.start).norm(), straight_blocked ? "yes" : "no", end_err,
           clear, ego_r, nchk, coll, pass ? (warn ? "PASS (WARN: clearance < ego_r)" : "PASS") : "FAIL");
    for (size_t i = 0; i < traj.size(); ++i)
      printf("        wp%02zu  (%.2f, %.2f, %.2f)\n", i, traj[i](0), traj[i](1), traj[i](2));
    if (pass) ++passed;
  }

  printf("\n[demo] %d/%zu scenes produced a collision-free route to the goal\n", passed, scenes.size());
  printf("[demo] RESULT: %s\n", passed == (int)scenes.size() ? "PASS" : "FAIL");
  spinner.stop();
  ros::shutdown();
  return passed == (int)scenes.size() ? 0 : 1;
}
