#include <Eigen/Eigen>
#include <algorithm>
#include <iostream>
#include <nav_msgs/Path.h>
#include <sensor_msgs/Imu.h>
#include <ros/ros.h>
#include <std_msgs/Empty.h>
#include <vector>
#include <visualization_msgs/Marker.h>
#include <boost/thread/mutex.hpp>
#include <bspline_opt/bspline_optimizer.h>
#include <plan_env/grid_map.h>
#include <traj_utils/Bspline.h>
#include <traj_utils/GetCurrentTrajectory.h>
#include <plan_manage/bridge_snapshot.h>
#include <traj_utils/MultiBsplines.h>
#include <geometry_msgs/PoseStamped.h>
#include <traj_utils/DataDisp.h>
#include <plan_manage/planner_manager.h>
#include <traj_utils/planning_visualization.h>
// Load dependencies before exposing private FSM callbacks to this in-process test.
#define private public
#include <plan_manage/ego_replan_fsm.h>
#undef private
#include <stdexcept>

void require(bool ok, const char *why) { if (!ok) throw std::runtime_error(why); }

void testStrictWaypointArrivalDuringReplan()
{
  using FSM = ego_planner::EGOReplanFSM;
  FSM fsm;
  fsm.target_type_ = FSM::PRESET_TARGET;
  fsm.strict_waypoint_tracking_ = true;
  fsm.have_odom_ = fsm.have_target_ = fsm.have_trigger_ = true;
  fsm.exec_state_ = FSM::REPLAN_TRAJ;
  fsm.wp_id_ = 0;
  fsm.waypoint_num_ = 1;
  fsm.wps_ = {Eigen::Vector3d(16.0, 0.0, 2.0)};
  fsm.end_pt_ = Eigen::Vector3d(16.4, 0.0, 2.0);
  ros::Time::setNow(ros::Time(100.0));
  fsm.odom_stamp_ = ros::Time(99.0);
  fsm.odom_pos_ = fsm.end_pt_;
  require(!fsm.advanceMissionWaypoint(), "strict replan accepted stale odometry");
  fsm.odom_stamp_ = ros::Time::now();
  fsm.odom_pos_.x() = 16.55;
  require(!fsm.advanceMissionWaypoint(), "adjusted point completion skipped the original waypoint radius");
  fsm.odom_pos_ = fsm.wps_[0];
  require(!fsm.advanceMissionWaypoint(), "strict final point was marked complete before reaching its hover position");
  fsm.scan_segment_tracking_ = true;
  fsm.scan_entry_ = Eigen::Vector3d(8, 0, 2);
  require(fsm.scanSectionReached({16.1, 1.4, 2}), "lateral detour failed the leg crossing");
  require(!fsm.scanSectionReached({15.38, 0, 2}), "stalled leg was counted");
  require(!fsm.scanSectionReached({16, 8, 2}), "adjacent row counted");
  require(!fsm.scanSectionReached({16, 0, 3}), "elevated end counted as settled");
  require(!fsm.scanSectionReached({15.87, 1.76, 2}, 0.15), "stopping at the leading edge left no tracking margin");
  require(fsm.scanSectionReached({16.12, 1.76, 2}, 0.15), "safe lateral stop was excluded");
  fsm.scan_segment_tracking_ = false;
  fsm.end_pt_.x() = 16.1;
  require(fsm.advanceMissionWaypoint(), "strict replan did not recognize measured arrival");
  require(fsm.exec_state_ == FSM::WAIT_TARGET && fsm.bridge_goal_completed_, "strict last point kept replanning");
}

traj_utils::Bspline spline(int id, ros::Time time) {
  traj_utils::Bspline m;
  m.drone_id=id; m.order=3; m.start_time=time; m.traj_id=id;
  m.knots={-3,-2,-1,0,1,2,3,4};
  for (int i=0;i<4;++i) { geometry_msgs::Point p; p.x=i; p.y=id; p.z=1; m.pos_pts.push_back(p); }
  return m;
}
void testLevelAvoidance() {
  ros::NodeHandle nh("~");
  nh.setParam("grid_map/resolution", 0.1);
  nh.setParam("grid_map/map_size_x", 12.0);
  nh.setParam("grid_map/map_size_y", 6.0);
  nh.setParam("grid_map/map_size_z", 4.0);
  nh.setParam("grid_map/ground_height", 0.0);
  nh.setParam("manager/max_vel", 0.6);
  nh.setParam("manager/max_acc", 0.5);
  nh.setParam("manager/control_points_distance", 0.4);
  nh.setParam("manager/planning_horizon", 3.5);
  nh.setParam("manager/use_distinctive_trajs", true);
  nh.setParam("optimization/max_vel", 0.6);
  nh.setParam("optimization/max_acc", 0.5);
  nh.setParam("optimization/lambda_smooth", 1.0);
  nh.setParam("optimization/lambda_collision", 0.5);
  nh.setParam("optimization/lambda_feasibility", 0.1);
  nh.setParam("optimization/lambda_fitness", 1.0);
  nh.setParam("optimization/dist0", 0.5);
  nh.setParam("optimization/swarm_clearance", 0.5);

  ego_planner::EGOReplanFSM fsm;
  fsm.visualization_.reset(new ego_planner::PlanningVisualization(nh));
  fsm.planner_manager_.reset(new ego_planner::EGOPlannerManager);
  auto &manager = *fsm.planner_manager_;
  manager.initPlanModules(nh, fsm.visualization_);
  manager.setDroneIdtoOpt();
  fsm.bspline_pub_ = nh.advertise<traj_utils::Bspline>("spline", 1);
  fsm.planning_horizen_ = 3.5;
  fsm.level_grid_approach_ = false;
  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
  const Eigen::Vector3d start(0, 0, 2.05), goal(3.8, 0, 2.05);
  fsm.start_pt_ = start;
  fsm.start_vel_ = fsm.start_acc_ = zero;
  fsm.end_pt_ = goal;
  const auto plan = [&] {
    require(manager.planGlobalTraj(start, zero, zero, fsm.end_pt_, zero, zero), "mission setup failed");
    fsm.have_new_target_ = true;
    return fsm.callReboundReplan(true, false);
  };
  const auto markObstacle = [&](int half_width) {
    for (int x = 13; x <= 18; ++x)
      for (int y = -half_width; y < half_width; ++y)
        for (int z = 19; z < 40; ++z)
          manager.grid_map_->setOccupied({0.1 * x + 0.05, 0.1 * y + 0.05, 0.1 * z + 0.05});
  };
  markObstacle(5);
  require(plan(), "same-height route failed despite an open side passage");
  auto &local = manager.local_data_;
  double max_lateral = 0.0;
  for (double t = 0; t <= local.duration_; t += 0.01) {
    const auto p = local.position_traj_.evaluateDeBoorT(t);
    require(std::abs(p.z() - goal.z()) < 1e-6, "avoidance left the mission altitude");
    require(manager.grid_map_->getInflateOccupancy(p) == 0, "lateral detour ran through inflated occupancy");
    max_lateral = std::max(max_lateral, std::abs(p.y()));
  }
  require(max_lateral > 0.5, "planner did not go around the side of the obstacle");

  markObstacle(30);
  const int last_id = local.traj_id_;
  require(!plan(), "blocked level route accepted a vertical escape");
  require(local.traj_id_ == last_id, "failed level replan replaced the active trajectory");

  manager.grid_map_->resetBuffer();
  fsm.end_pt_ = Eigen::Vector3d(2.0, 0, 1.1);
  require(plan(), "deliberate mission descent was rejected");
  require(local.position_traj_.evaluateDeBoorT(local.duration_).z() < 1.2,
          "deliberate mission descent was flattened");
  const Eigen::Vector3d level_end(2.5, 0, goal.z()), descent_end(3.5, 0, 1.1);
  fsm.end_pt_ = Eigen::Vector3d(5.0, 0, descent_end.z());
  require(manager.planGlobalTrajWaypoints(start, zero, zero, {level_end, descent_end, fsm.end_pt_},
                                         zero, zero), "mixed-height mission setup failed");
  require(fsm.getLocalTarget() && (fsm.local_target_pt_ - level_end).norm() < 1e-6 &&
          fsm.local_target_vel_.norm() < 1e-6, "level leg looked ahead into the descent");
  fsm.start_pt_ = level_end;
  require(!fsm.getLocalTarget() && (fsm.local_target_pt_ - descent_end).norm() < 1e-6,
          "mission descent did not start after the level leg");
  fsm.start_pt_ = descent_end;
  require(fsm.getLocalTarget() && std::abs(fsm.local_target_pt_.z() - descent_end.z()) < 1e-6,
          "second level leg did not inherit its own altitude");

  Eigen::Vector3d drifted_start = start;
  drifted_start.z() -= 0.03;
  fsm.start_pt_ = drifted_start;
  fsm.start_vel_.z() = 0.04;
  fsm.end_pt_ = goal;
  require(plan(), "could not restore the mission altitude after a small height error");
  require(std::abs(local.position_traj_.evaluateDeBoorT(0).z() - drifted_start.z()) < 1e-6 &&
          std::abs(local.velocity_traj_.evaluateDeBoorT(0).z() - fsm.start_vel_.z()) < 1e-6 &&
          std::abs(local.position_traj_.evaluateDeBoorT(local.duration_).z() - goal.z()) < 1e-6,
          "height correction broke continuity or changed the mission altitude");

  fsm.start_pt_ = start;
  fsm.start_vel_.setZero();
  require(plan(), "straight level route setup failed");
  markObstacle(30);
  double first_hit = 0.0;
  while (first_hit < local.duration_ &&
         manager.grid_map_->getInflateOccupancy(local.position_traj_.evaluateDeBoorT(first_hit)) == 0)
    first_hit += 0.01;
  require(first_hit < local.duration_ && first_hit > 0.6, "test wall did not intersect the flying route");
  const double stop_time = first_hit - 0.6;
  fsm.odom_pos_ = local.position_traj_.evaluateDeBoorT(stop_time);
  fsm.odom_vel_ = local.velocity_traj_.evaluateDeBoorT(stop_time);
  fsm.exec_state_ = ego_planner::EGOReplanFSM::EXEC_TRAJ;
  fsm.enable_fail_safe_ = true;
  fsm.emergency_time_ = 1.0;
  fsm.data_disp_pub_ = nh.advertise<traj_utils::DataDisp>("data_disp", 1);
  ros::Time::setNow(local.start_time_ + ros::Duration(stop_time));
  fsm.checkCollisionCallback(ros::TimerEvent());
  require(fsm.exec_state_ == ego_planner::EGOReplanFSM::EMERGENCY_STOP,
          "imminent collision on the level route did not enter emergency stop");
  fsm.execFSMCallback(ros::TimerEvent());
  require((local.position_traj_.evaluateDeBoorT(local.duration_) - fsm.odom_pos_).norm() < 1e-6 &&
          manager.grid_map_->getInflateOccupancy(fsm.odom_pos_) == 0,
          "emergency hold command was not kept at a point before the wall");
  fsm.scan_segment_tracking_ = true;
  fsm.target_type_ = ego_planner::EGOReplanFSM::GENERATE_TARGET;
  fsm.have_odom_ = true;
  fsm.odom_stamp_ = ros::Time::now();
  fsm.odom_vel_.setZero();
  fsm.checkCollisionCallback(ros::TimerEvent());
  fsm.execFSMCallback(ros::TimerEvent());
  require(fsm.exec_state_ == ego_planner::EGOReplanFSM::REPLAN_TRAJ && fsm.waypoint_replan_holding_,
          "stopped scan did not restart planning from measured state");
  manager.grid_map_->resetBuffer();
  fsm.start_pt_ = fsm.odom_pos_;
  require(plan() && !fsm.waypoint_replan_holding_,
          "planner stayed on the hold trajectory after a route reopened");
  ros::Time::setNow(ros::Time());
  std::cout << "Lateral detour, blocked route, mixed heights, altitude recovery and emergency hold passed"
            << std::endl;
}


void testHorizontalScanAvoidance()
{
  using FSM = ego_planner::EGOReplanFSM;
  ros::NodeHandle nh("~");
  nh.setParam("grid_map/resolution", 0.1);
  nh.setParam("grid_map/map_size_x", 12.0);
  nh.setParam("grid_map/map_size_y", 6.0);
  nh.setParam("grid_map/map_size_z", 5.0);
  nh.setParam("grid_map/ground_height", 0.0);
  nh.setParam("grid_map/local_update_range_x", 6.0);
  nh.setParam("grid_map/local_update_range_y", 3.0);
  nh.setParam("grid_map/local_update_range_z", 5.0);
  nh.setParam("grid_map/virtual_ceil_height", 4.5);
  nh.setParam("manager/max_vel", 0.6);
  nh.setParam("manager/max_acc", 0.5);
  nh.setParam("manager/control_points_distance", 0.4);
  nh.setParam("manager/planning_horizon", 3.5);
  nh.setParam("manager/use_distinctive_trajs", true);
  nh.setParam("optimization/max_vel", 0.6);
  nh.setParam("optimization/max_acc", 0.5);
  nh.setParam("optimization/lambda_smooth", 1.0);
  nh.setParam("optimization/lambda_collision", 0.5);
  nh.setParam("optimization/lambda_feasibility", 0.1);
  nh.setParam("optimization/lambda_fitness", 1.0);
  nh.setParam("optimization/dist0", 0.5);
  nh.setParam("optimization/swarm_clearance", 0.5);

  FSM fsm;
  fsm.visualization_.reset(new ego_planner::PlanningVisualization(nh));
  fsm.planner_manager_.reset(new ego_planner::EGOPlannerManager);
  auto &manager = *fsm.planner_manager_;
  manager.initPlanModules(nh, fsm.visualization_);
  manager.setDroneIdtoOpt();
  fsm.bspline_pub_ = nh.advertise<traj_utils::Bspline>("spline", 1);
  fsm.target_type_ = FSM::GENERATE_TARGET;
  fsm.strict_waypoint_tracking_ = false;
  fsm.scan_segment_tracking_ = true;
  fsm.max_avoidance_altitude_ = 4.0;
  fsm.have_odom_ = true;
  fsm.planning_horizen_ = 3.5;

  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
  auto &local = manager.local_data_;
  const auto plan = [&] {
    fsm.have_new_target_ = true;
    fsm.odom_stamp_ = ros::Time::now();
    return fsm.callReboundReplan(true, false);
  };

  // 1. Takeoff ascent with small negative vertical jitter must not be falsely rejected.
  const Eigen::Vector3d takeoff(0.05, 0.05, 1.2), mission_start(0.05, 0.05, 2.0);
  fsm.wps_ = {mission_start};
  fsm.waypoint_num_ = 1;
  fsm.wp_id_ = 0;
  fsm.scan_entry_ = takeoff;
  fsm.end_pt_ = mission_start;
  fsm.odom_pos_ = fsm.start_pt_ = takeoff;
  fsm.odom_vel_ = fsm.start_vel_ = Eigen::Vector3d(0.0, 0.0, -0.04);
  fsm.start_acc_ = zero;
  require(manager.planGlobalTraj(takeoff, fsm.start_vel_, zero, mission_start, zero, zero),
          "ascent reference setup failed");
  require(plan(), "valid ascent with small vertical jitter was rejected");
  for (double t = 0.0; t <= local.duration_; t += 0.01)
  {
    const double z = local.position_traj_.evaluateDeBoorT(t).z();
    require(z >= takeoff.z() - 0.05 && z <= fsm.max_avoidance_altitude_ + 1e-3,
            "ascent spline violated altitude bounds");
  }

  // 2. Ascent exceeding max_avoidance_altitude must still be rejected.
  const Eigen::Vector3d too_high(0.05, 0.05, 4.3);
  fsm.wps_ = {too_high};
  fsm.end_pt_ = too_high;
  fsm.odom_vel_ = fsm.start_vel_ = zero;
  require(manager.planGlobalTraj(takeoff, zero, zero, too_high, zero, zero),
          "high target reference setup failed");
  require(!plan(), "ascent above max_avoidance_altitude was accepted");

  // 3. Trunk covering both straight line and lookahead goal: horizontal scan detour must succeed at mission altitude.
  const Eigen::Vector3d start(0.05, 0.05, 2.05), goal(3.25, 0.05, 2.05);
  fsm.wps_ = {goal};
  fsm.waypoint_num_ = 1;
  fsm.wp_id_ = 0;
  fsm.scan_entry_ = start;
  fsm.end_pt_ = goal;
  fsm.odom_pos_ = fsm.start_pt_ = start;
  fsm.odom_vel_ = fsm.start_vel_ = fsm.start_acc_ = zero;
  require(manager.planGlobalTraj(start, zero, zero, goal, zero, zero), "level scan setup failed");
  // Place a wide trunk cluster blocking the straight corridor and the exact goal point.
  for (int x = 13; x <= 35; ++x)
    for (int y = -6; y <= 6; ++y)
      for (double z = 1.55; z < 2.65; z += 0.1)
        manager.grid_map_->setOccupied({0.1 * x + 0.05, 0.1 * y + 0.05, z});
  require(plan(), "horizontal scan failed despite open lateral tracks around blocked target");
  double max_lateral = 0.0;
  for (double t = 0.0; t <= local.duration_; t += 0.01)
  {
    const Eigen::Vector3d p = local.position_traj_.evaluateDeBoorT(t);
    require(std::abs(p.z() - start.z()) < 1e-5, "horizontal scan detour left the mission altitude");
    require(manager.grid_map_->getInflateOccupancy(p) == 0, "horizontal scan detour hit inflated occupancy");
    max_lateral = std::max(max_lateral, std::abs(p.y()));
  }
  require(max_lateral > 0.6, "horizontal scan did not detour laterally around the trunk");

  // 4. Low horizontal wall (open below and above within ceiling) must trigger bounded upward 3D detour
  //    and return smoothly to mission altitude without dipping below mission_z.
  manager.grid_map_->resetBuffer();
  fsm.end_pt_ = goal;
  fsm.odom_pos_ = fsm.start_pt_ = start;
  require(manager.planGlobalTraj(start, zero, zero, goal, zero, zero), "low wall setup failed");
  for (int x = 13; x <= 17; ++x)
    for (int y = -30; y < 30; ++y)
      for (double z = 1.65; z < 2.45; z += 0.1)
        manager.grid_map_->setOccupied({0.1 * x + 0.05, 0.1 * y + 0.05, z});
  require(plan() && !fsm.executing_horizontal_,
          "blocked horizontal route did not fall back to bounded upward 3D detour");
  double peak_z = start.z();
  for (double t = 0.0; t <= local.duration_; t += 0.01)
  {
    const Eigen::Vector3d p = local.position_traj_.evaluateDeBoorT(t);
    require(p.z() >= start.z() - 0.05 && p.z() <= fsm.max_avoidance_altitude_ + 1e-3,
            "bounded upward detour dipped below mission altitude or exceeded ceiling");
    require(manager.grid_map_->getInflateOccupancy(p) == 0, "bounded upward detour hit inflated occupancy");
    peak_z = std::max(peak_z, p.z());
  }
  require(peak_z > 2.45, "bounded upward detour did not climb over the low wall");
  const double end_z = local.position_traj_.evaluateDeBoorT(local.duration_).z();
  require(end_z < peak_z - 0.1 && end_z <= goal.z() + 0.5,
          "bounded upward detour did not descend toward mission altitude after clearing the wall");

  // 5. Elevated state past the obstacle must smoothly descend back to cruise within [cruise, max].
  manager.grid_map_->resetBuffer();
  const Eigen::Vector3d elevated_start(0.05, 0.05, 2.85);
  fsm.odom_pos_ = fsm.start_pt_ = elevated_start;
  fsm.end_pt_ = goal;
  require(manager.planGlobalTraj(start, zero, zero, goal, zero, zero), "elevated return setup failed");
  require(plan() && !fsm.executing_horizontal_, "elevated vehicle failed to plan smooth descent back to cruise");
  for (double t = 0.0; t <= local.duration_; t += 0.01)
  {
    const double z = local.position_traj_.evaluateDeBoorT(t).z();
    require(z >= goal.z() - 0.05 && z <= fsm.max_avoidance_altitude_ + 1e-3,
            "smooth return dipped below cruise altitude or exceeded ceiling");
  }
  require(std::abs(local.position_traj_.evaluateDeBoorT(local.duration_).z() - goal.z()) < 0.05,
          "smooth return did not reach mission altitude");

  // 6. Full-height wall exceeding max_avoidance_altitude (even with open space below) must be rejected.
  manager.grid_map_->resetBuffer();
  fsm.odom_pos_ = fsm.start_pt_ = start;
  fsm.end_pt_ = goal;
  require(manager.planGlobalTraj(start, zero, zero, goal, zero, zero), "tall wall setup failed");
  for (int x = 13; x <= 17; ++x)
    for (int y = -30; y < 30; ++y)
      for (double z = 1.65; z < 4.35; z += 0.1)
        manager.grid_map_->setOccupied({0.1 * x + 0.05, 0.1 * y + 0.05, z});
  require(!plan(), "wall taller than max_avoidance_altitude escaped downward or exceeded ceiling");

  // 7. Continuous Mode 2 (scan_segment_tracking_ = false): keeps non-zero velocity through
  //    intermediate waypoints while still preferring horizontal detour at mission altitude.
  manager.grid_map_->resetBuffer();
  fsm.scan_segment_tracking_ = false;
  fsm.strict_waypoint_tracking_ = false;
  fsm.level_grid_approach_ = false;
  const Eigen::Vector3d wp1(2.55, 0.05, 2.05), wp2(5.25, 0.05, 2.05);
  fsm.wps_ = {start, wp1, wp2};
  fsm.waypoint_num_ = 3;
  fsm.wp_id_ = 1;
  fsm.odom_pos_ = fsm.start_pt_ = start;
  fsm.odom_vel_ = fsm.start_vel_ = Eigen::Vector3d(0.4, 0.0, 0.0);
  fsm.start_acc_ = zero;
  fsm.end_pt_ = wp2;
  require(manager.planGlobalTrajWaypoints(start, fsm.start_vel_, zero, {wp1, wp2}, zero, zero, false),
          "continuous Mode 2 global trajectory setup failed");
  for (int x = 13; x <= 16; ++x)
    for (int y = -4; y <= 4; ++y)
      for (double z = 1.65; z < 2.65; z += 0.1)
        manager.grid_map_->setOccupied({0.1 * x + 0.05, 0.1 * y + 0.05, z});
  require(plan() && fsm.executing_horizontal_,
          "continuous Mode 2 failed horizontal detour");
  require(fsm.local_target_vel_.norm() > 0.1,
          "continuous Mode 2 stopped at intermediate lookahead instead of keeping cruise velocity");
  for (double t = 0.0; t <= local.duration_; t += 0.01)
  {
    const Eigen::Vector3d p = local.position_traj_.evaluateDeBoorT(t);
    require(std::abs(p.z() - start.z()) < 1e-5, "continuous Mode 2 left mission altitude");
    require(manager.grid_map_->getInflateOccupancy(p) == 0, "continuous Mode 2 hit inflated occupancy");
  }

  // 8. Wide detour beyond planning_horizen_ clamps getLocalTarget instead of jumping to end_pt_.
  manager.grid_map_->resetBuffer();
  fsm.start_pt_ = Eigen::Vector3d(0.05, 4.25, 2.05);
  require(fsm.getLocalTarget(), "wide detour lost horizontal run");
  require((fsm.local_target_pt_ - fsm.start_pt_).norm() <= fsm.planning_horizen_ + 0.5,
          "wide detour exceeded planning horizon");
  require((fsm.local_target_pt_ - fsm.end_pt_).norm() > 1.0,
          "wide detour jumped straight to the final waypoint");

  std::cout << "Horizontal-first, bounded upward 3D detour, smooth return, ceiling guard, Mode 2 and no-dip checks passed"
            << std::endl;
}

int main(int argc, char **argv) {
  ros::init(argc,argv,"bridge_chain_regression",ros::init_options::NoSigintHandler);
  ros::Time::init();
  try {
    if (argc > 1 && std::string(argv[1]) == "--horizontal-scan") {
      testHorizontalScanAvoidance();
      return 0;
    }
    if (argc > 1 && std::string(argv[1]) == "--strict-waypoint") {
      testStrictWaypointArrivalDuringReplan();
      std::cout << "Strict waypoint arrival during replan passed" << std::endl;
      return 0;
    }
    if (argc > 1 && std::string(argv[1]) == "--level-avoidance") {
      testLevelAvoidance();
      return 0;
    }
    ego_planner::EGOReplanFSM fsm;
    fsm.planner_manager_.reset(new ego_planner::EGOPlannerManager);
    fsm.planner_manager_->pp_.drone_id=2;
    fsm.planner_manager_->local_data_.start_time_=ros::Time(0);
    fsm.have_odom_=true; fsm.odom_pos_.setZero(); fsm.planning_horizen_=10;
    fsm.bridge_mode_=true;
    const auto now=ros::Time::now();
    auto snapshot=spline(1,now-ros::Duration(.8));
    require(ego_planner::usableBridgeSnapshot(snapshot,1,now,ros::Time(),.02),
            "executing snapshot older than UDP gate was rejected");
    require(!ego_planner::usableBridgeSnapshot(snapshot,1,now,snapshot.start_time,.02),
            "duplicate snapshot was accepted");
    require(!ego_planner::usableBridgeSnapshot(snapshot,1,now,snapshot.start_time+ros::Duration(.01),.02),
            "older snapshot could overwrite a newer one");
    require(!ego_planner::usableBridgeSnapshot(snapshot,1,now+ros::Duration(.2),ros::Time(),.02),
            "expired snapshot was accepted");
    require(!ego_planner::usableBridgeSnapshot(snapshot,2,now,ros::Time(),.02),
            "wrong peer identity was accepted");
    require(!ego_planner::usableBridgeSnapshot(snapshot,1,now,ros::Time(),.4),
            "untrusted clock bound was accepted");

    auto &local = fsm.planner_manager_->local_data_;
    Eigen::MatrixXd points(3,4);
    points << 0,1,2,3, 0,0,0,0, 1,1,1,1;
    local.position_traj_=ego_planner::UniformBspline(points,3,1.0);
    local.duration_=local.position_traj_.getTimeSum();
    local.start_time_=snapshot.start_time;
    local.traj_id_=42;
    fsm.exec_state_=ego_planner::EGOReplanFSM::EXEC_TRAJ;
    traj_utils::GetCurrentTrajectory query;
    require(fsm.getCurrentTrajectory(query.request,query.response) && query.response.valid,
            "local snapshot depended on a predecessor chain");
    require(query.response.trajectory.start_time==snapshot.start_time &&
            query.response.trajectory.traj_id==42 && query.response.trajectory.drone_id==2,
            "local snapshot changed source identity");
    fsm.exec_state_=ego_planner::EGOReplanFSM::EMERGENCY_STOP;
    require(fsm.getCurrentTrajectory(query.request,query.response) && !query.response.valid,
            "emergency stop exported a trajectory");
    fsm.exec_state_=ego_planner::EGOReplanFSM::EXEC_TRAJ;
    local.start_time_=now-ros::Duration(3.0);
    require(fsm.getCurrentTrajectory(query.request,query.response) && !query.response.valid,
            "expired local trajectory was exported");
    // A late follower needs a newly dated stationary prediction, not a replay
    // of the finished path. Exercise the same selector used by the UDP timer.
    fsm.exec_state_=ego_planner::EGOReplanFSM::WAIT_TARGET;
    fsm.bridge_goal_completed_=true;
    fsm.odom_pos_=fsm.end_pt_=Eigen::Vector3d(3,0,1);
    fsm.odom_vel_.setZero();
    fsm.odom_stamp_=ros::Time::now();
    traj_utils::Bspline hold;
    require(fsm.bridgeBroadcastTrajectory(hold), "settled predecessor did not offer a fresh stationary spline");
    require(hold.start_time==fsm.odom_stamp_ && hold.start_time>local.start_time_ &&
            hold.pos_pts.size()==4, "hold reused the finished path's timestamp");
    for (const auto &pt : hold.pos_pts)
      require(pt.x==3 && pt.y==0 && pt.z==1, "stationary prediction moved away from measured pose");
    require(fsm.getCurrentTrajectory(query.request,query.response) && !query.response.valid,
            "local executing-trajectory service returned a hold");
    fsm.odom_vel_.x()=.5;
    require(!fsm.bridgeBroadcastTrajectory(hold), "moving predecessor reported a hold");
    fsm.odom_vel_.setZero();
    fsm.odom_stamp_-=ros::Duration(2);
    require(!fsm.bridgeBroadcastTrajectory(hold), "stale odometry refreshed a hold");
    fsm.bridge_goal_completed_=false;

    local.start_time_=ros::Time();
    fsm.have_recv_pre_agent_=false;
    // Direct ROS keeps its original sequential startup path.
    fsm.bridge_mode_ = false;
    auto direct = boost::make_shared<traj_utils::MultiBsplines>();
    direct->drone_id_from = 1;
    direct->traj = {traj_utils::Bspline(), spline(1, now)};
    fsm.swarmTrajsCallback(direct);
    require(fsm.predecessorsReady(now), "direct ROS startup no longer accepts a predecessor chain");
    require(fsm.planner_manager_->swarm_trajs_buf_.size() == 2, "direct ROS did not replace its cache");
    require(fsm.planner_manager_->local_data_.start_time_.isZero(), "startup required a local trajectory");
    {
      ego_planner::EGOReplanFSM udp;
      udp.planner_manager_.reset(new ego_planner::EGOPlannerManager);
      udp.planner_manager_->pp_.drone_id = 3;
      udp.planner_manager_->local_data_.start_time_ = ros::Time();
      udp.have_odom_ = false;
      udp.bridge_mode_ = true;
      udp.exec_state_ = ego_planner::EGOReplanFSM::SEQUENTIAL_START;
      udp.have_recv_pre_agent_ = false;
      const auto stamp = ros::Time::now() - ros::Duration(.35);
      auto first = boost::make_shared<traj_utils::Bspline>(spline(1, stamp));
      auto second = boost::make_shared<traj_utils::Bspline>(spline(2, stamp));
      auto tcp = boost::make_shared<traj_utils::MultiBsplines>();
      tcp->drone_id_from = 2;
      tcp->traj = {traj_utils::Bspline(), *first, *second};
      udp.swarmTrajsCallback(tcp);
      require(!udp.predecessorsReady(ros::Time::now()), "TCP opened the UDP startup gate");
      const auto future = boost::make_shared<traj_utils::Bspline>(spline(1, ros::Time::now()+ros::Duration(.05)));
      udp.BroadcastBsplineCallback(future);
      require(udp.planner_manager_->swarm_trajs_buf_.size()>1 &&
              udp.planner_manager_->swarm_trajs_buf_[1].drone_id==1,
              "slight sender clock lead dropped the UDP packet");
      require(!udp.predecessorsReady(ros::Time::now()), "future timestamp opened startup");
      udp.planner_manager_->swarm_trajs_buf_.clear();
      auto too_early = boost::make_shared<traj_utils::Bspline>(spline(1, ros::Time::now()+ros::Duration(.4)));
      udp.BroadcastBsplineCallback(too_early);
      require(udp.planner_manager_->swarm_trajs_buf_.empty(), "excessive sender clock lead was accepted");
      auto almost_expired = boost::make_shared<traj_utils::Bspline>(spline(1, ros::Time::now()-ros::Duration(.95)));
      udp.BroadcastBsplineCallback(almost_expired);
      require(udp.planner_manager_->swarm_trajs_buf_.empty(), "clock budget was not reserved at expiry");
      udp.BroadcastBsplineCallback(first);
      require(!udp.predecessorsReady(ros::Time::now()), "incomplete UDP set opened startup");
      udp.BroadcastBsplineCallback(second);
      require(udp.predecessorsReady(ros::Time::now()), "complete executing UDP set did not open startup");
      auto older = boost::make_shared<traj_utils::Bspline>(spline(1, stamp - ros::Duration(.05)));
      udp.BroadcastBsplineCallback(older);
      require(udp.planner_manager_->swarm_trajs_buf_[1].start_time_ == stamp,
              "older UDP replaced the first predecessor");
      require(!udp.predecessorsReady(stamp + ros::Duration(1.01)), "UDP startup readiness stayed latched");
    }
    fsm.mission_gate_=true; fsm.mission_initialized_=true;
    fsm.mission_active_=true; fsm.have_trigger_=true; fsm.have_target_=true; fsm.have_new_target_=true;
    fsm.planner_manager_->local_data_.start_time_=now;
    auto stop_msg=boost::make_shared<std_msgs::Header>(); stop_msg->stamp=ros::Time::now();
    fsm.missionStopCallback(stop_msg);
    require(!fsm.mission_active_ && !fsm.have_target_ && !fsm.have_trigger_, "stop did not clear mission permission");
    require(fsm.planner_manager_->local_data_.start_time_.isZero(), "stop retained a replayable old local spline");
    fsm.target_type_=1; fsm.have_odom_=true; fsm.odom_stamp_=ros::Time::now();
    auto start_msg=boost::make_shared<geometry_msgs::PoseStamped>();
    start_msg->header.frame_id="world"; start_msg->header.stamp=stop_msg->stamp-ros::Duration(.01);
    fsm.missionStartCallback(start_msg);
    require(!fsm.mission_active_, "cancelled start event was replayed");
    start_msg->header.stamp=ros::Time::now();
    fsm.missionStartCallback(start_msg);
    require(fsm.mission_active_ && fsm.have_trigger_, "fresh mission start did not grant permission");
    auto delayed_stop=boost::make_shared<std_msgs::Header>(); delayed_stop->stamp=stop_msg->stamp;
    fsm.missionStopCallback(delayed_stop);
    require(fsm.mission_active_, "delayed previous stop cancelled the new mission");
    fsm.planner_manager_->pp_.max_vel_=.6; fsm.planner_manager_->pp_.max_acc_=1.;
    fsm.wps_={Eigen::Vector3d(0,0,2),Eigen::Vector3d(8,0,2),Eigen::Vector3d(16,0,2)};
    fsm.odom_pos_=Eigen::Vector3d(0,0,1.); fsm.start_pt_=fsm.odom_pos_;
    fsm.end_pt_=fsm.wps_.back(); fsm.planning_horizen_=3.5;
    fsm.target_type_=3; fsm.wp_id_=0; fsm.level_grid_approach_=true;
    require(fsm.planner_manager_->planGlobalTrajWaypoints(fsm.odom_pos_,Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),fsm.wps_,Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),true),"level grid setup failed");
    fsm.getLocalTarget();
    require((fsm.local_target_pt_-fsm.wps_.front()).norm()<1e-9,"local lookahead skipped the grid approach endpoint");
    require(fsm.local_target_vel_.norm()<1e-9,"grid approach endpoint did not request zero velocity");
    // Arrival must release the approach even if planning never entered EXEC_TRAJ.
    fsm.level_grid_approach_=true; fsm.exec_state_=ego_planner::EGOReplanFSM::GEN_NEW_TRAJ;
    fsm.odom_pos_=fsm.wps_.front(); fsm.odom_vel_.setZero();
    fsm.updateGridApproach();
    require(!fsm.level_grid_approach_ && fsm.wp_id_==1,"already-at-first-point approach did not release");
    fsm.start_pt_=fsm.odom_pos_;
    require(fsm.getLocalTarget() && (fsm.local_target_pt_-fsm.wps_.front()).norm()>1.,
            "normal level cruise lookahead was not restored");
    fsm.level_grid_approach_=true; fsm.exec_state_=ego_planner::EGOReplanFSM::REPLAN_TRAJ;
    fsm.odom_pos_=fsm.wps_.front()+Eigen::Vector3d(.3,0,0); fsm.odom_vel_.setZero();
    fsm.updateGridApproach(); require(fsm.level_grid_approach_,"reference arrival was mistaken for physical arrival");
    fsm.odom_pos_=fsm.wps_.front(); fsm.updateGridApproach();
    require(!fsm.level_grid_approach_ && fsm.exec_state_==ego_planner::EGOReplanFSM::GEN_NEW_TRAJ,"delayed physical arrival was stuck in replanning");
    fsm.level_grid_approach_=true; fsm.exec_state_=ego_planner::EGOReplanFSM::EMERGENCY_STOP;
    fsm.updateGridApproach();
    require(fsm.level_grid_approach_ && fsm.exec_state_==ego_planner::EGOReplanFSM::EMERGENCY_STOP,"grid arrival overrode emergency stop");
    // Flight 20261106-170749: the only local spline ended at z=1.620986,
    // outside the 0.2 m arrival gate for (0,0,2). Exercise the real FSM
    // decision with a controlled clock, including a translated follower.
    for (int id : {1, 2}) {
      const Eigen::Vector3d offset = id == 1 ? Eigen::Vector3d::Zero().eval() : Eigen::Vector3d(10,5,3);
      fsm.planner_manager_->pp_.drone_id=id;
      fsm.wps_={offset+Eigen::Vector3d(0,0,2),offset+Eigen::Vector3d(5,0,2)};
      fsm.replan_thresh_=1.; fsm.have_odom_=true;
      auto reset_approach = [&](double time) {
        ros::Time::setNow(ros::Time(time));
        fsm.odom_stamp_=ros::Time::now();
        fsm.level_grid_approach_=true; fsm.wp_id_=0;
        fsm.exec_state_=ego_planner::EGOReplanFSM::EXEC_TRAJ;
        fsm.odom_pos_=offset+Eigen::Vector3d(0,0,1.620986);
        fsm.odom_vel_.setZero();
        fsm.planner_manager_->local_data_.start_time_=ros::Time(100.);
        fsm.planner_manager_->local_data_.duration_=1.15;
      };
      reset_approach(100.8); fsm.updateGridApproach();
      require(fsm.exec_state_==ego_planner::EGOReplanFSM::EXEC_TRAJ,"unfinished grid approach was interrupted");
      reset_approach(101.7); fsm.updateGridApproach();
      require(fsm.exec_state_==ego_planner::EGOReplanFSM::EXEC_TRAJ,"grid approach did not allow settling time");
      reset_approach(102.3); fsm.updateGridApproach();
      require(fsm.exec_state_==ego_planner::EGOReplanFSM::GEN_NEW_TRAJ,"expired spline stranded UAV at 1.62 m instead of retrying from odometry");
      require(fsm.level_grid_approach_ && fsm.wp_id_==0,"retry skipped the first grid waypoint");
      fsm.start_pt_=fsm.odom_pos_; fsm.getLocalTarget();
      require((fsm.local_target_pt_-fsm.wps_.front()).norm()<1e-9 && fsm.local_target_vel_.norm()<1e-9,"retry changed its stopped first-waypoint target");
      // A successful retry gets its own execution/settling interval.
      fsm.exec_state_=ego_planner::EGOReplanFSM::EXEC_TRAJ;
      fsm.planner_manager_->local_data_.start_time_=ros::Time::now();
      fsm.updateGridApproach();
      require(fsm.exec_state_==ego_planner::EGOReplanFSM::EXEC_TRAJ,"retry immediately restarted a fresh trajectory");
      // Flight 20261106-171143 at bag t=48.899: measured arrival must
      // release cruise immediately, even before the spline expires.
      reset_approach(100.8);
      fsm.odom_pos_=offset+Eigen::Vector3d(-.0101,.0304,1.9935);
      fsm.odom_vel_=Eigen::Vector3d(-.0494,.0314,.165);
      fsm.updateGridApproach();
      require(!fsm.level_grid_approach_ && fsm.wp_id_==1 && fsm.exec_state_==ego_planner::EGOReplanFSM::GEN_NEW_TRAJ,"normal second-flight arrival did not release cruise");
      reset_approach(102.3); fsm.odom_pos_=fsm.wps_.front(); fsm.odom_vel_=Eigen::Vector3d(0,0,.3);
      fsm.updateGridApproach();
      require(fsm.level_grid_approach_ && fsm.exec_state_==ego_planner::EGOReplanFSM::EXEC_TRAJ,"fast passage was mistaken for settled arrival");
      fsm.odom_vel_.setZero(); fsm.updateGridApproach();
      require(!fsm.level_grid_approach_,"settled arrival remained stuck");
      reset_approach(102.3); fsm.odom_stamp_=ros::Time(101.);
      fsm.updateGridApproach();
      require(fsm.exec_state_==ego_planner::EGOReplanFSM::EXEC_TRAJ,"retry used stale odometry");
      reset_approach(102.3); fsm.odom_stamp_=ros::Time(103.);
      fsm.updateGridApproach();
      require(fsm.exec_state_==ego_planner::EGOReplanFSM::EXEC_TRAJ,"retry used future odometry");
      reset_approach(102.3); fsm.level_grid_approach_=false;
      fsm.updateGridApproach();
      require(fsm.exec_state_==ego_planner::EGOReplanFSM::EXEC_TRAJ,"normal cruise acquired grid-approach retry behavior");
      for (auto state : {ego_planner::EGOReplanFSM::INIT, ego_planner::EGOReplanFSM::WAIT_TARGET,
                         ego_planner::EGOReplanFSM::SEQUENTIAL_START, ego_planner::EGOReplanFSM::EMERGENCY_STOP}) {
        reset_approach(102.3); fsm.exec_state_=state;
        fsm.updateGridApproach();
        require(fsm.exec_state_==state && fsm.level_grid_approach_,"approach retry bypassed a startup, stop or emergency gate");
      }
    }
    std::cout << "UDP startup, direct ROS, mission reset and grid approach regressions passed" << std::endl;
  } catch (const std::exception &e) { std::cerr << e.what() << std::endl; return 1; }
  return 0;
}
