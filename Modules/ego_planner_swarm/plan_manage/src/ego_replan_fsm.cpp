
#include <plan_manage/ego_replan_fsm.h>
#include <plan_manage/bridge_snapshot.h>
#include <std_msgs/Int32MultiArray.h>
#include <limits>
#include <stdexcept>

namespace ego_planner
{
  namespace
  {
    constexpr double kStrictWaypointMaxShift = 0.4;
    constexpr double kStrictWaypointArrivalRadius = 0.5;
    constexpr int kWaypointReplanFailuresBeforeRestart = 3;
  }

  void EGOReplanFSM::init(ros::NodeHandle &nh)
  {
    current_wp_ = 0;
    exec_state_ = FSM_EXEC_STATE::INIT;
    have_target_ = false;
    have_odom_ = false;
    have_recv_pre_agent_ = false;

    // 目标点类型：1，手动设定目标点；2，预设目标点；3，生成目标点
    nh.param("fsm/flight_type", target_type_, -1);
    nh.param("fsm/odom_twist_in_body", odom_twist_in_body_, false);
    // 重规划时间间隔
    nh.param("fsm/thresh_replan_time", replan_thresh_, -1.0);
    // 与目标距离小于该参数时，停止规划
    nh.param("fsm/thresh_no_replan_meter", no_replan_thresh_, -1.0);
    // 规划范围
    nh.param("fsm/planning_horizon", planning_horizen_, -1.0);
    // 紧急停止时间
    nh.param("fsm/emergency_time", emergency_time_, 1.0);
    // 仿真与实际标志位，实际中需要等待一个起始话题
    nh.param("fsm/realworld_experiment", flag_realworld_experiment_, false);
    // 未知
    nh.param("fsm/fail_safe", enable_fail_safe_, true);
    nh.param("fsm/use_bridge", bridge_mode_, false);
    nh.param("fsm/bridge_clock_bound", bridge_clock_bound_, 0.1);
    if (bridge_mode_ && (!std::isfinite(bridge_clock_bound_) || bridge_clock_bound_ < 0.0 ||
                         bridge_clock_bound_ > 0.25))
      throw std::invalid_argument("fsm/bridge_clock_bound must be between 0 and 0.25 seconds");
    nh.param("fsm/mission_gate", mission_gate_, false);
    if (mission_gate_) flag_realworld_experiment_ = true;
    // 真实实验中需要等待"/traj_start_trigger"话题
    have_trigger_ = !flag_realworld_experiment_;
    // 读取waypoint
    nh.param("fsm/waypoint_num", waypoint_num_, -1);

    nh.param("fsm/step_X", stepX_, -1.0);
    nh.param("fsm/step_Y", stepY_, -1.0);
    nh.param("fsm/step_Z", stepZ_, -1.0);
    nh.param("fsm/coordinate_X", coordinate_X_, -1.0);
    nh.param("fsm/coordinate_Y", coordinate_Y_, -1.0);
    nh.param("fsm/radius_R", radius_R_, -1.0);
    nh.param("fsm/numSpiralSegments", numSpiralSegments_, 4);
    nh.param("fsm/waypointDistriFlag", waypointDistriFlag_, 1);
    nh.param("fsm/grid_direction", grid_direction_, 0);
    nh.param("fsm/strict_waypoint_tracking", strict_waypoint_tracking_, false);
    nh.param("fsm/scan_segment_tracking", scan_segment_tracking_, false);
    nh.param("fsm/max_avoidance_altitude", max_avoidance_altitude_, 4.0);
    if (usesWaypointAltitudePolicy() && (!std::isfinite(max_avoidance_altitude_) || max_avoidance_altitude_ <= 0.0))
      throw std::invalid_argument("fsm/max_avoidance_altitude must be a positive height in the planning frame");
    nh.param("fsm/minZ_rotate", minZ_rotate_, -1.0);
    nh.param("fsm/maxZ_rotate", maxZ_rotate_, -1.0);
    nh.param("fsm/stepZ_rotate", stepZ_rotate_, -1.0);
    nh.param("grid_map/box_min_x", box_min_x, -1.0);
    nh.param("grid_map/box_min_y", box_min_y, -1.0);
    nh.param("grid_map/box_min_z", box_min_z, -1.0);
    nh.param("grid_map/box_max_x", box_max_x, -1.0);
    nh.param("grid_map/box_max_y", box_max_y, -1.0);
    nh.param("grid_map/box_max_z", box_max_z, -1.0);

    /* initialize main modules */
    // 显示类
    visualization_.reset(new PlanningVisualization(nh));
    // 规划器类
    planner_manager_.reset(new EGOPlannerManager);
    planner_manager_->initPlanModules(nh, visualization_);
    planner_manager_->deliverTrajToOptimizer(); // store trajectories
    planner_manager_->setDroneIdtoOpt();

    /* callback */
    // 规划状态机定时器
    exec_timer_ = nh.createTimer(ros::Duration(0.01), &EGOReplanFSM::execFSMCallback, this);
    // 安全检查定时器
    safety_timer_ = nh.createTimer(ros::Duration(0.05), &EGOReplanFSM::checkCollisionCallback, this);
    // 订阅里程计
    odom_sub_ = nh.subscribe("odom_world", 1, &EGOReplanFSM::odometryCallback, this);

    // 订阅其他无人机位置
    // ~/swarm_trajs是发送给相邻的无人机，~/broadcast_bspline_from_planner是发送给所有无人机
    // ego默认从0开始，我们默认从1开始，因此这里>2
    if (planner_manager_->pp_.drone_id >= 2)
    {
      string sub_topic_name = string("/uav") + std::to_string(planner_manager_->pp_.drone_id - 1) + string("/planning/swarm_trajs");
      swarm_trajs_sub_ = nh.subscribe(sub_topic_name.c_str(), 10, &EGOReplanFSM::swarmTrajsCallback, this, ros::TransportHints().tcpNoDelay());
    }
    string pub_topic_name = string("/uav") + std::to_string(planner_manager_->pp_.drone_id) + string("/planning/swarm_trajs");
    swarm_trajs_pub_ = nh.advertise<traj_utils::MultiBsplines>(pub_topic_name.c_str(), 10);

    broadcast_bspline_pub_ = nh.advertise<traj_utils::Bspline>("planning/broadcast_bspline_from_planner", 10);
    broadcast_bspline_sub_ = nh.subscribe("planning/broadcast_bspline_to_planner", 100, &EGOReplanFSM::BroadcastBsplineCallback, this, ros::TransportHints().tcpNoDelay());

    if (bridge_mode_)
    {
      bridge_request_sub_ = nh.subscribe("planning/bridge_request_current", 1,
          &EGOReplanFSM::bridgeRequestCallback, this);
      current_trajectory_service_ = nh.advertiseService("planning/get_current_trajectory",
          &EGOReplanFSM::getCurrentTrajectory, this);
      bridge_trajectory_timer_ = nh.createTimer(ros::Duration(0.5),
          &EGOReplanFSM::bridgeTrajectoryTick, this);
      const auto prefix = "/uav" + std::to_string(planner_manager_->pp_.drone_id) + "/planning/";
      neighbor_trajectory_pub_ = nh.advertise<std_msgs::Int32MultiArray>(prefix + "usable_neighbor_trajectories", 1);
      neighbor_trajectory_timer_ = nh.createWallTimer(ros::WallDuration(0.2),
          &EGOReplanFSM::publishNeighborTrajectories, this);
    }

    if (mission_gate_)
    {
      const std::string prefix = "/uav" + std::to_string(planner_manager_->pp_.drone_id) + "/planning/";
      mission_start_sub_ = nh.subscribe(prefix + "mission_start", 1, &EGOReplanFSM::missionStartCallback, this);
      mission_stop_sub_ = nh.subscribe(prefix + "mission_stop", 1, &EGOReplanFSM::missionStopCallback, this);
      mission_ready_pub_ = nh.advertise<std_msgs::Bool>(prefix + "mission_ready", 1, true);
      std_msgs::Bool ready; ready.data = false; mission_ready_pub_.publish(ready);
    }
    bspline_pub_ = nh.advertise<traj_utils::Bspline>("planning/bspline", 10);
    data_disp_pub_ = nh.advertise<traj_utils::DataDisp>("planning/data_display", 100);

    if (target_type_ == TARGET_TYPE::MANUAL_TARGET)
    {
      string waypoint_topic_name = string("/uav") + std::to_string(planner_manager_->pp_.drone_id) + string("/prometheus/ego/goal");
      waypoint_sub_ = nh.subscribe(waypoint_topic_name.c_str(), 1, &EGOReplanFSM::waypointCallback, this);
    }
    else if (target_type_ == TARGET_TYPE::PRESET_TARGET || target_type_ == TARGET_TYPE::GENERATE_TARGET)
    {
      if (!mission_gate_) trigger_sub_ = nh.subscribe("/traj_start_trigger", 1, &EGOReplanFSM::triggerCallback, this);
      ROS_INFO("Wait for 1 second.");
      ros::Duration(1.0).sleep();
      ros::spinOnce();

      if (target_type_ == TARGET_TYPE::PRESET_TARGET)
      {
        for (int i = 0; i < waypoint_num_; i++)
        {
          nh.param("fsm/waypoint" + to_string(i) + "_x", waypoints_[i][0], -1.0);
          nh.param("fsm/waypoint" + to_string(i) + "_y", waypoints_[i][1], -1.0);
          nh.param("fsm/waypoint" + to_string(i) + "_z", waypoints_[i][2], -1.0);
        }
      }
      else // GENERATE_TARGET
      {
        generateWps();
        ROS_INFO("Generate waypoint_num_ = %d", waypoint_num_);
      }

      if (waypoint_num_ <= 0)
      {
        ROS_ERROR("Wrong waypoint_num_ = %d", waypoint_num_);
        waypoint_num_ = 1;
      }

      wps_.resize(waypoint_num_);
      for (int i = 0; i < waypoint_num_; i++)
      {
        wps_[i](0) = waypoints_[i][0];
        wps_[i](1) = waypoints_[i][1];
        wps_[i](2) = waypoints_[i][2];

        cout << "Get waypoints: [" << wps_[i](0) << ", "<< wps_[i](1) << ", "<< wps_[i](2) << "] "<< endl;
      }

      for (size_t i = 0; i < (size_t)waypoint_num_; i++)
      {
        // 发布目标点用于显示 "/uav_x_ego_planner_node/goal_point" - [目标点,颜色,大小,id]
        visualization_->displayGoalPoint(wps_[i], Eigen::Vector4d(1.0, 0, 0, 1), 0.2, i);
        ros::Duration(0.001).sleep();
      }

      ROS_WARN("Waiting for trigger from [n3ctrl] from RC");

      if (!mission_gate_)
      {
        while (ros::ok() && (!have_odom_ || !have_trigger_))
        {
          ros::spinOnce();
          ros::Duration(0.001).sleep();
        }
        readGivenWps();
      }
    }
    else 
    {
      cout << "Wrong target_type_ value! target_type_=" << target_type_ << endl;
    }
    mission_initialized_ = true;
    if (mission_gate_) { std_msgs::Bool ready; ready.data = true; mission_ready_pub_.publish(ready); }
  }

  Eigen::Vector4d EGOReplanFSM::getColorByDroneId()
  {
    int id = planner_manager_->pp_.drone_id;
    // random color for drones global path
    return Eigen::Vector4d(
      0.3 + 0.7 * ((id * 0.37) - (int)(id * 0.37)),
      0.3 + 0.7 * ((id * 0.73) - (int)(id * 0.73)),
      0.3 + 0.7 * ((id * 0.51) - (int)(id * 0.51)),
      1.0);
  }

  void EGOReplanFSM::generateWps()
  {
    if (waypointDistriFlag_ == 0)
    {
      waypoint_num_ = generateGridWaypoints(box_min_x, box_max_x, box_min_y, box_max_y,
                      box_min_z, box_max_z, stepX_, stepY_, stepZ_);
    }
    else if (waypointDistriFlag_ == 1)
    {
      waypoint_num_ = generateSinWaypoints(box_min_x, box_max_x, box_min_y, box_max_y, 
                      box_min_z, box_max_z, stepXY_);
    }
    else if (waypointDistriFlag_ == 2)
    {
      waypoint_num_ =  generateSpiralWaypoints(coordinate_X_, coordinate_Y_, radius_R_, 
                      numSpiralSegments_, minZ_rotate_, maxZ_rotate_, stepZ_rotate_);
    } else {
      cout << "Wrong waypointDistriFlag_ value! waypointDistriFlag_=" << waypointDistriFlag_ << endl;
    }
    sleep(10);
  }

  int EGOReplanFSM::generateGridWaypoints(double minX, double maxX, double minY, double maxY,
    double minZ, double maxZ, double stepX, double stepY, double stepZ)
  {
    int idx = 0;
    double eps = 1e-4;

    if (grid_direction_ == 0)
    {
      // Y轴推进 + X轴折返
      for (double z = minZ; z <= maxZ + eps; z += (maxZ > minZ ? 2 * stepZ : 1e6))
      {
        for (double y = minY; y <= maxY + eps; y += (maxY > minY ? 2 * stepY : 1e6))
        {
          for (double x = minX; x <= maxX + eps; x += (maxX > minX ? stepX : 1e6))
          {
            waypoints_[idx][0] = x;
            waypoints_[idx][1] = y;
            waypoints_[idx][2] = z;
            idx++;
            if (maxX <= minX + eps) break;
          }

          if (maxY > minY + eps)
          {
            double next_y = y + stepY;
            if (next_y <= maxY + eps)
            {
              for (double x = maxX; x >= minX - eps; x -= (maxX > minX ? stepX : 1e6))
              {
                waypoints_[idx][0] = x;
                waypoints_[idx][1] = next_y;
                waypoints_[idx][2] = z;
                idx++;
                if (maxX <= minX + eps) break;
              }
            }
          }
          if (maxY <= minY + eps) break;
        }

        if (maxZ <= minZ + eps) break;

        z += stepZ;
        if (z > maxZ + eps) break;

        for (double y = maxY; y >= minY - eps; y -= (maxY > minY ? 2 * stepY : 1e6))
        {
          for (double x = minX; x <= maxX + eps; x += (maxX > minX ? stepX : 1e6))
          {
            waypoints_[idx][0] = x;
            waypoints_[idx][1] = y;
            waypoints_[idx][2] = z;
            idx++;
            if (maxX <= minX + eps) break;
          }

          if (maxY > minY + eps)
          {
            double next_y = y - stepY;
            if (next_y >= minY - eps)
            {
              for (double x = maxX; x >= minX - eps; x -= (maxX > minX ? stepX : 1e6))
              {
                waypoints_[idx][0] = x;
                waypoints_[idx][1] = next_y;
                waypoints_[idx][2] = z;
                idx++;
                if (maxX <= minX + eps) break;
              }
            }
          }
          if (maxY <= minY + eps) break;
        }
        z -= stepZ;
      }
    }
    else
    {
      // X轴推进 + Y轴折返
      for (double z = minZ; z <= maxZ + eps; z += (maxZ > minZ ? 2 * stepZ : 1e6))
      {
        for (double x = minX; x <= maxX + eps; x += (maxX > minX ? 2 * stepX : 1e6))
        {
          for (double y = minY; y <= maxY + eps; y += (maxY > minY ? stepY : 1e6))
          {
            waypoints_[idx][0] = x;
            waypoints_[idx][1] = y;
            waypoints_[idx][2] = z;
            idx++;
            if (maxY <= minY + eps) break;
          }

          if (maxX > minX + eps)
          {
            double next_x = x + stepX;
            if (next_x <= maxX + eps)
            {
              for (double y = maxY; y >= minY - eps; y -= (maxY > minY ? stepY : 1e6))
              {
                waypoints_[idx][0] = next_x;
                waypoints_[idx][1] = y;
                waypoints_[idx][2] = z;
                idx++;
                if (maxY <= minY + eps) break;
              }
            }
          }
          if (maxX <= minX + eps) break;
        }

        if (maxZ <= minZ + eps) break;

        z += stepZ;
        if (z > maxZ + eps) break;

        for (double x = maxX; x >= minX - eps; x -= (maxX > minX ? 2 * stepX : 1e6))
        {
          for (double y = minY; y <= maxY + eps; y += (maxY > minY ? stepY : 1e6))
          {
            waypoints_[idx][0] = x;
            waypoints_[idx][1] = y;
            waypoints_[idx][2] = z;
            idx++;
            if (maxY <= minY + eps) break;
          }

          if (maxX > minX + eps)
          {
            double next_x = x - stepX;
            if (next_x >= minX - eps)
            {
              for (double y = maxY; y >= minY - eps; y -= (maxY > minY ? stepY : 1e6))
              {
                waypoints_[idx][0] = next_x;
                waypoints_[idx][1] = y;
                waypoints_[idx][2] = z;
                idx++;
                if (maxY <= minY + eps) break;
              }
            }
          }
          if (maxX <= minX + eps) break;
        }
        z -= stepZ;
      }
    }
    return idx;
  }
  
  int EGOReplanFSM::generateSinWaypoints(double minX, double maxX, double minY, double maxY, 
    double minZ, double maxZ, double stepXY)
  {
    int idx = 0;
    bool isTop = false;
    double z = minZ;
    
    for (double y = minY; y < maxY; y += 2 * stepXY)
    {
      for (double x = minX + stepXY/2; x < maxX; x += stepXY)
      {
        z = isTop ? minZ : maxZ;
        isTop = !isTop;
        
        waypoints_[idx][0] = x;
        waypoints_[idx][1] = y;
        waypoints_[idx][2] = z;
        idx++;
      }
      
      for (double x = maxX - stepXY/2; x > minX; x -= stepXY)
      {
        z = isTop ? maxZ : minZ;
        isTop = !isTop;
        
        waypoints_[idx][0] = x;
        waypoints_[idx][1] = y + stepXY;
        waypoints_[idx][2] = z;
        idx++;
      }
    }
    return idx;
  }

  int EGOReplanFSM::generateSpiralWaypoints(
    double X, double Y, double R, int numSpiralSegments, double minZ, double maxZ, double stepZ)
  {
    // 1. 生成 2D 圆周点
    std::vector<Eigen::Vector2d> circle_points;
    double deltaAngle = 2 * M_PI / numSpiralSegments;
    for (int i = 0; i < numSpiralSegments; i++)
    {
        circle_points.emplace_back(X + R * cos(deltaAngle * i), Y + R * sin(deltaAngle * i));
    }

    // 2. 生成 3D 螺旋 (Z轴上升)
    int wp_cnt = 0;
    int circle_idx = 0;
    
    // 预估需要的空间并 resize (假设 waypoints_ 是 vector<Eigen::Vector3d> 类型)
    // 如果 waypoints_ 是定长数组，忽略 resize，但要在下方加越界判断
    int estimated_steps = (maxZ - minZ) / stepZ + 1;
    // if (wps_.size() < estimated_steps) wps_.resize(estimated_steps); 

    for (double z = minZ; z < maxZ; z += stepZ)
    {
        // 防止 circle_points 为空导致的除零/越界
        if (circle_points.empty()) break;
        int current_circle_idx = circle_idx % circle_points.size();

        waypoints_[wp_cnt][0] = circle_points[current_circle_idx](0);
        waypoints_[wp_cnt][1] = circle_points[current_circle_idx](1);
        waypoints_[wp_cnt][2] = z;

        wp_cnt++;
        circle_idx++;
    }

    return wp_cnt;
  }

  bool EGOReplanFSM::tracksWaypointsInOrder() const
  {
    return (strict_waypoint_tracking_ || scan_segment_tracking_) &&
           (target_type_ == PRESET_TARGET || target_type_ == GENERATE_TARGET);
  }

  bool EGOReplanFSM::hasFreshWaypointOdometry() const
  {
    const double age = (ros::Time::now() - odom_stamp_).toSec();
    return have_odom_ && !odom_stamp_.isZero() && age >= -0.1 && age <= 0.5;
  }

  bool EGOReplanFSM::scanSectionReached(const Eigen::Vector3d& pos, double inset) const
  {
    const Eigen::Vector3d &end = wps_[wp_id_];
    const Eigen::Vector3d &begin = wp_id_ ? wps_[wp_id_ - 1] : scan_entry_;
    const Eigen::Vector2d leg = (end - begin).head<2>();
    const Eigen::Vector2d offset = (pos - end).head<2>();
    const bool level = std::abs(end.z() - begin.z()) < 1e-4;
    const double dz = pos.z() - end.z();
    if (dz < -0.35 + inset || pos.z() > max_avoidance_altitude_ ||
        ((!level || wp_id_ + 1 == waypoint_num_) && dz > 0.35 - inset)) return false;
    if (leg.norm() < 1e-4 || (!wp_id_ && leg.norm() < 0.2)) return offset.norm() <= 2.0 - inset;
    const Eigen::Vector2d direction = leg.normalized();
    const double along = offset.dot(direction);
    return along >= inset - std::min(0.15, 0.1 * leg.norm()) && along <= 1.0 - inset &&
           (offset - along * direction).norm() <= 2.0 - inset;
  }

  Eigen::Vector3d EGOReplanFSM::scanTarget() const
  {
    const Eigen::Vector3d &end = wps_[wp_id_];
    const Eigen::Vector3d &begin = wp_id_ ? wps_[wp_id_ - 1] : scan_entry_;
    const Eigen::Vector2d leg = (end - begin).head<2>();
    if (leg.norm() < 1e-4 || (!wp_id_ && leg.norm() < 0.2)) return end;

    // Select a stopping point across the end of this leg. Check a clearance
    // margin against the *inflated* map as individual scans arrive and clear.
    const Eigen::Vector2d direction = leg.normalized();
    const Eigen::Vector2d side(-direction.y(), direction.x());
    auto &map = *planner_manager_->grid_map_;
    Eigen::Vector3d best = end;
    double best_cost = std::numeric_limits<double>::infinity();
    for (int i = -8; i <= 8; ++i)
    {
      Eigen::Vector3d candidate = end;
      candidate.head<2>() += 0.30 * direction + (i * 0.22) * side;
      bool clear = true;
      for (int x = -1; x <= 1 && clear; ++x)
        for (int y = -1; y <= 1 && clear; ++y)
          for (int z = -1; z <= 1 && clear; ++z)
            clear = map.getInflateOccupancy(candidate + 0.15 * Eigen::Vector3d(x, y, z)) == 0;
      if (!clear) continue;
      const double cost = (candidate - odom_pos_).norm() + 0.1 * std::abs(i) +
                          (hasObstacleBetween(odom_pos_, candidate) ? 2.0 : 0.0);
      if (cost < best_cost) { best = candidate; best_cost = cost; }
    }
    return best;
  }

  bool EGOReplanFSM::advanceMissionWaypoint()
  {
    if (!hasFreshWaypointOdometry() ||
        wp_id_ < 0 || wp_id_ >= waypoint_num_ || wp_id_ >= static_cast<int>(wps_.size()))
      return false;
    if (scan_segment_tracking_)
    {
      // Leave room for flight tracking error when issuing the final hold.
      const bool last = wp_id_ + 1 == waypoint_num_;
      if (!scanSectionReached(odom_pos_, last ? 0.15 : 0.0)) return false;
      if (last && odom_vel_.norm() > 0.18) return false;
    }
    else if ((wps_[wp_id_] - odom_pos_).norm() >= kStrictWaypointArrivalRadius ||
             (wp_id_ + 1 == waypoint_num_ && (end_pt_ - odom_pos_).norm() >= 0.2))
      return false;

    ROS_INFO("%s %d completed from odometry.", scan_segment_tracking_ ? "Scan leg" : "Strict waypoint", wp_id_);
    waypoint_replan_failures_ = waypoint_replan_holding_ ? kWaypointReplanFailuresBeforeRestart : 0;
    waypoint_retry_after_ = ros::Time();
    if (wp_id_ + 1 < waypoint_num_)
    {
      ++wp_id_;
      planNextWaypoint(wps_[wp_id_]);
    }
    else
    {
      if (scan_segment_tracking_)
      {
        // The stationary prediction for peers must use the actual hold location.
        end_pt_ = odom_pos_;
        callEmergencyStop(end_pt_);
      }
      waypoint_replan_holding_ = false;
      have_target_ = false;
      have_trigger_ = false;
      changeFSMExecState(WAIT_TARGET, "WP_DONE");
      bridge_goal_completed_ = true;
    }
    return true;
  }

  bool EGOReplanFSM::checkAndFixTarget(Eigen::Vector3d &target, double max_shift)
  {
    if (planner_manager_->grid_map_->getInflateOccupancy(target) == 0)
      return true;

    ROS_WARN_THROTTLE(1.0, "Target [%f, %f, %f] is in obstacle, searching at the requested altitude.",
             target(0), target(1), target(2));

    Eigen::Vector3i center_idx;
    planner_manager_->grid_map_->posToIndex(target, center_idx);

    double res = planner_manager_->grid_map_->getResolution();
    int search_radius_idx = 20; // Default for res=0.1
    if (res > 0.0) {
        search_radius_idx = ceil(max_shift / res);
    }
    
    std::queue<Eigen::Vector3i> q;
    q.push(center_idx);

    // Visited map using relative coordinates to save space
    int dim = 2 * search_radius_idx + 1;
    std::vector<bool> visited(dim * dim, false);

    // Lambda to get flat index for relative position
    auto getVisitedIdx = [&](const Eigen::Vector3i& idx) {
        int x = idx(0) - center_idx(0) + search_radius_idx;
        int y = idx(1) - center_idx(1) + search_radius_idx;
        return x * dim + y;
    };

    // Lambda to check if index is within search box
    auto isValidIdx = [&](const Eigen::Vector3i& idx) {
        int x = idx(0) - center_idx(0);
        int y = idx(1) - center_idx(1);
        return abs(x) <= search_radius_idx && abs(y) <= search_radius_idx;
    };

    // Mark center as visited
    if (isValidIdx(center_idx)) {
        visited[getVisitedIdx(center_idx)] = true;
    }

    // Keep the waypoint's commanded altitude when shifting it out of occupancy.
    const Eigen::Vector3i neighbors[] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}};

    int loop_limit = 10000; // Safety break
    int count = 0;

    while (!q.empty() && count++ < loop_limit) {
        Eigen::Vector3i curr_idx = q.front();
        q.pop();

        // Check if index is valid in grid map
        if (planner_manager_->grid_map_->isInMap(curr_idx)) {
             if (!planner_manager_->grid_map_->isKnownOccupied(curr_idx)) {
                 Eigen::Vector3d new_target;
                 planner_manager_->grid_map_->indexToPos(curr_idx, new_target);
                 new_target.z() = target.z();
                 if (max_shift >= 2.0 || (new_target - target).norm() <= max_shift) {
                     ROS_WARN("Relocated target to [%f, %f, %f]", new_target(0), new_target(1), new_target(2));
                     target = new_target;
                     return true;
                 }
             }
        }

        // Add neighbors
        for (const auto &neighbor : neighbors) {
            Eigen::Vector3i next_idx = curr_idx + neighbor;
            
            if (isValidIdx(next_idx)) {
                int v_idx = getVisitedIdx(next_idx);
                if (!visited[v_idx]) {
                    visited[v_idx] = true;
                    q.push(next_idx);
                }
            }
        }
    }

    ROS_WARN_THROTTLE(1.0, "No free space near the waypoint.");
    return false;
  }

  // 读取预设目标点
  void EGOReplanFSM::readGivenWps()
  {
    scan_entry_ = odom_pos_;
    last_wp_reloc_time_ = ros::Time();
    level_grid_approach_ = !tracksWaypointsInOrder() && target_type_ == TARGET_TYPE::GENERATE_TARGET &&
      wps_.size()>1 && std::all_of(wps_.begin(),wps_.end(),[&](const Eigen::Vector3d &p) {
        return std::abs(p.z()-wps_.front().z())<1e-6;
      });
    if (tracksWaypointsInOrder())
    {
      if (wps_.empty())
      {
        ROS_ERROR("Strict mission requires at least one waypoint.");
        return;
      }
      wp_id_ = 0;
      planNextWaypoint(wps_[wp_id_]);
      return;
    }

    if (waypoint_num_ > 1 && (target_type_ == TARGET_TYPE::PRESET_TARGET || target_type_ == TARGET_TYPE::GENERATE_TARGET))
    {
      bool success = planner_manager_->planGlobalTrajWaypoints(odom_pos_, odom_vel_, Eigen::Vector3d::Zero(), wps_, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
          level_grid_approach_);

      if (success)
      {
        end_pt_ = wps_.back();

        constexpr double step_size_t = 0.1;
        int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
        vector<Eigen::Vector3d> gloabl_traj(i_end);
        for (int i = 0; i < i_end; i++)
        {
          gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
        }

        end_vel_.setZero();
        have_target_ = true;
        have_new_target_ = true;

        wp_id_ = 0;

        if (exec_state_ == WAIT_TARGET)
        {
          if (!bridge_mode_)
            changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
        }
        else if (!bridge_mode_ || exec_state_ != SEQUENTIAL_START)
        {
          while (exec_state_ != EXEC_TRAJ)
          {
            ros::spinOnce();
            ros::Duration(0.001).sleep();
          }
          changeFSMExecState(REPLAN_TRAJ, "TRIG");
        }

        visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0, getColorByDroneId());
      }
      else
      {
        ROS_ERROR("Unable to generate global trajectory through all waypoints!");
      }
    }
    else
    {
      // 执行第一个路径点
      wp_id_ = 0;
      planNextWaypoint(wps_[wp_id_]);
    }
  }

  void EGOReplanFSM::planNextWaypoint(const Eigen::Vector3d next_wp)
  {
    Eigen::Vector3d next_wp_check = scan_segment_tracking_ ? scanTarget() : next_wp;
    const bool strict = tracksWaypointsInOrder();
    if (checkAndFixTarget(next_wp_check, strict ? kStrictWaypointMaxShift : 2.0))
    {
      // Visualize the relocated target point (Color: Yellow)
      visualization_->displayGoalPoint(next_wp_check, Eigen::Vector4d(1.0, 1.0, 0, 1), 0.3, 100 + wp_id_);
    }

    if (!setWaypointReference(next_wp_check)) return;

    if (exec_state_ == WAIT_TARGET)
    {
      if (!bridge_mode_)
        changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
    }
    else if (tracksWaypointsInOrder() && exec_state_ == REPLAN_TRAJ)
    {
      changeFSMExecState(REPLAN_TRAJ, "TRIG");
    }
    else if (!bridge_mode_ || exec_state_ != SEQUENTIAL_START)
    {
      while (exec_state_ != EXEC_TRAJ)
      {
        ros::spinOnce();
        ros::Duration(0.001).sleep();
      }
      changeFSMExecState(REPLAN_TRAJ, "TRIG");
    }
  }

  bool EGOReplanFSM::setWaypointReference(const Eigen::Vector3d &goal)
  {
    Eigen::Vector3d reference_start = odom_pos_, reference_velocity = odom_vel_;
    const bool has_previous_waypoint = target_type_ != MANUAL_TARGET && wp_id_ > 0 &&
                                      wp_id_ < static_cast<int>(wps_.size());
    if (has_previous_waypoint && std::abs(wps_[wp_id_ - 1].z() - goal.z()) < 1e-6)
    {
      reference_start.z() = goal.z();
      reference_velocity.z() = 0.0;
    }
    const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
    const bool success = planner_manager_->planGlobalTraj(reference_start, reference_velocity, zero, goal, zero, zero);

    if (success)
    {
      end_pt_ = goal;

      constexpr double step_size_t = 0.1;
      // planner_manager_->global_data_.global_duration_是整段轨迹的预估时间
      int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
      vector<Eigen::Vector3d> gloabl_traj(i_end);
      for (int i = 0; i < i_end; i++)
      {
        // 按照step_size_t提取路径点,按照时间分布
        gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
      }

      end_vel_.setZero();
      have_target_ = true;
      have_new_target_ = true;

      // 发布GlobalPath用于显示 "/uav_x_ego_planner_node/global_list" - [GlobalPath,大小,id]
      visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0, getColorByDroneId());
    }
    else
    {
      ROS_ERROR("Unable to generate global trajectory!");
    }
    return success;
  }

  void EGOReplanFSM::missionStopCallback(const std_msgs::HeaderConstPtr &msg)
  {
    if (!mission_gate_ || msg->stamp < mission_start_time_ || msg->stamp <= mission_stop_time_) return;
    mission_stop_time_ = msg->stamp;
    mission_active_ = false; level_grid_approach_ = false; have_trigger_ = false; have_target_ = false; have_new_target_ = false;
    planner_manager_->local_data_.start_time_ = ros::Time();
    changeFSMExecState(WAIT_TARGET, "MISSION_STOP");
  }

  void EGOReplanFSM::missionStartCallback(const geometry_msgs::PoseStampedConstPtr &msg)
  {
    const double age = (ros::Time::now() - msg->header.stamp).toSec();
    const double odom_age = (ros::Time::now() - odom_stamp_).toSec();
    if (!mission_gate_ || !mission_initialized_ || mission_active_ || !have_odom_ ||
        msg->header.frame_id != "world" || msg->header.stamp.isZero() ||
        msg->header.stamp <= mission_start_time_ || msg->header.stamp <= mission_stop_time_ || age < -.1 || age > 1. ||
        odom_stamp_.isZero() || odom_age < -.1 || odom_age > .5) return;
    mission_start_time_ = msg->header.stamp;
    mission_active_ = true; have_trigger_ = true; have_target_ = false;
    waypoint_replan_failures_ = 0;
    waypoint_replan_holding_ = false;
    waypoint_retry_after_ = ros::Time();
    init_pt_ = odom_pos_;
    changeFSMExecState(WAIT_TARGET, "MISSION_START");
    // Rebuild from the newest odometry, never from the previous local spline.
    if (target_type_ == PRESET_TARGET || target_type_ == GENERATE_TARGET) {
      for (int i = 0; i < waypoint_num_; ++i)
        wps_[i] = Eigen::Vector3d(waypoints_[i][0], waypoints_[i][1], waypoints_[i][2]);
      readGivenWps();
    }
  }

  void EGOReplanFSM::triggerCallback(const geometry_msgs::PoseStampedPtr &msg)
  {
    have_trigger_ = true;
    cout << "Triggered!" << endl;
    init_pt_ = odom_pos_;
  }

  void EGOReplanFSM::waypointCallback(const geometry_msgs::PoseStampedPtr &msg)
  {
    if (mission_gate_ && !mission_active_) return;
    cout << "EGO: Get goal:" << msg->pose.position.x << "[m]" << msg->pose.position.y<< "[m]" << msg->pose.position.z << "[m]" << endl;
    
    if (msg->pose.position.z < -0.1)
      return;

    // 特殊情况，当x和y值为99.99时，无人机原地悬停
    if(msg->pose.position.x == 99.99 && msg->pose.position.y == 99.99)
    {
      callEmergencyStop(odom_pos_);
      have_target_ = false;
      changeFSMExecState(WAIT_TARGET, "OPERATOR_HOLD");
      return;
    }

    callEmergencyStop(odom_pos_);
    sleep(2.0);

    init_pt_ = odom_pos_;

    Eigen::Vector3d end_wp(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);

    // 发布目标点用于显示 - [目标点,颜色,大小,id]
    visualization_->displayGoalPoint(end_wp, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, 1);

    planNextWaypoint(end_wp);
  }

  void EGOReplanFSM::odometryCallback(const nav_msgs::OdometryConstPtr &msg)
  {
    odom_stamp_ = msg->header.stamp;
    odom_pos_(0) = msg->pose.pose.position.x;
    odom_pos_(1) = msg->pose.pose.position.y;
    odom_pos_(2) = msg->pose.pose.position.z;

    odom_vel_(0) = msg->twist.twist.linear.x;
    odom_vel_(1) = msg->twist.twist.linear.y;
    odom_vel_(2) = msg->twist.twist.linear.z;

    odom_orient_.w() = msg->pose.pose.orientation.w;
    odom_orient_.x() = msg->pose.pose.orientation.x;
    odom_orient_.y() = msg->pose.pose.orientation.y;
    odom_orient_.z() = msg->pose.pose.orientation.z;

    if (odom_twist_in_body_) {
      if (!odom_orient_.coeffs().allFinite() || std::abs(odom_orient_.squaredNorm()-1.0) > 0.02 ||
          !odom_pos_.allFinite() || !odom_vel_.allFinite()) { have_odom_ = false; return; }
      odom_orient_.normalize();
      odom_vel_ = odom_orient_ * odom_vel_;
    }
    have_odom_ = true;
  }

  void EGOReplanFSM::BroadcastBsplineCallback(const traj_utils::BsplinePtr &msg)
  {
    if (msg->drone_id < 0 || msg->drone_id == planner_manager_->pp_.drone_id)
      return;
    const size_t id = msg->drone_id;
    const auto now = ros::Time::now();

    if (!bridge_mode_ && std::abs((now - msg->start_time).toSec()) > 0.25)
    {
      ROS_ERROR("Time difference is too large! Local - Remote Agent %d = %fs",
                msg->drone_id, (ros::Time::now() - msg->start_time).toSec());
      return;
    }

    {
      std::lock_guard<std::mutex> lock(planner_manager_->swarm_traj_mutex_);

      if (bridge_mode_)
      {
        const auto &cache = planner_manager_->swarm_trajs_buf_;
        const auto newest = id < cache.size() && cache[id].drone_id == msg->drone_id
                                ? cache[id].start_time_ : ros::Time();
        if (msg->start_time > now && (msg->start_time - now).toSec() > bridge_clock_bound_)
        {
          ROS_WARN_THROTTLE(2.0, "UAV%d trajectory is ahead of local time beyond the bridge clock budget", msg->drone_id);
          return;
        }
        if (!usableBridgeSnapshot(*msg, msg->drone_id, now, newest, bridge_clock_bound_, true))
          return;
        if (!newest.isZero() && msg->start_time > now && now >= newest &&
            (now - newest).toSec() < cache[id].duration_)
          return;
      }

      /* Fill up the buffer */
      if (planner_manager_->swarm_trajs_buf_.size() <= id)
      {
        for (size_t i = planner_manager_->swarm_trajs_buf_.size(); i <= id; i++)
        {
          OneTrajDataOfSwarm blank;
          blank.drone_id = -1;
          planner_manager_->swarm_trajs_buf_.push_back(blank);
        }
      }

      /* Test distance to the agent */
      Eigen::Vector3d cp0(msg->pos_pts[0].x, msg->pos_pts[0].y, msg->pos_pts[0].z);
      Eigen::Vector3d cp1(msg->pos_pts[1].x, msg->pos_pts[1].y, msg->pos_pts[1].z);
      Eigen::Vector3d cp2(msg->pos_pts[2].x, msg->pos_pts[2].y, msg->pos_pts[2].z);
      Eigen::Vector3d swarm_start_pt = (cp0 + 4 * cp1 + cp2) / 6;
      if (!bridge_mode_ && (swarm_start_pt - odom_pos_).norm() > planning_horizen_ * 4.0f / 3.0f)
      {
        planner_manager_->swarm_trajs_buf_[id].drone_id = -1;
        return; // if the current drone is too far to the received agent.
      }

      /* Store data */
      Eigen::MatrixXd pos_pts(3, msg->pos_pts.size());
      Eigen::VectorXd knots(msg->knots.size());
      for (size_t j = 0; j < msg->knots.size(); ++j)
      {
        knots(j) = msg->knots[j];
      }
      for (size_t j = 0; j < msg->pos_pts.size(); ++j)
      {
        pos_pts(0, j) = msg->pos_pts[j].x;
        pos_pts(1, j) = msg->pos_pts[j].y;
        pos_pts(2, j) = msg->pos_pts[j].z;
      }

      planner_manager_->swarm_trajs_buf_[id].drone_id = id;

      if (bridge_mode_)
      {
        planner_manager_->swarm_trajs_buf_[id].duration_ = msg->knots[msg->pos_pts.size()] - msg->knots[msg->order] - bridge_clock_bound_;
      }
      else if (msg->order % 2)
      {
        double cutback = (double)msg->order / 2 + 1.5;
        planner_manager_->swarm_trajs_buf_[id].duration_ = msg->knots[msg->knots.size() - ceil(cutback)];
      }
      else
      {
        double cutback = (double)msg->order / 2 + 1.5;
        planner_manager_->swarm_trajs_buf_[id].duration_ = (msg->knots[msg->knots.size() - floor(cutback)] + msg->knots[msg->knots.size() - ceil(cutback)]) / 2;
      }

      UniformBspline pos_traj(pos_pts, msg->order, msg->knots[1] - msg->knots[0]);
      pos_traj.setKnot(knots);
      planner_manager_->swarm_trajs_buf_[id].position_traj_ = pos_traj;

      planner_manager_->swarm_trajs_buf_[id].start_pos_ = planner_manager_->swarm_trajs_buf_[id].position_traj_.evaluateDeBoorT(0);

      planner_manager_->swarm_trajs_buf_[id].start_time_ = msg->start_time;

      // Retain the freshest predecessor message for rebuilding a current TCP chain.
      if (bridge_mode_ && int(id) < planner_manager_->pp_.drone_id)
      {
        if (multi_bspline_msgs_buf_.traj.size() <= id)
          multi_bspline_msgs_buf_.traj.resize(id + 1);
        auto &saved = multi_bspline_msgs_buf_.traj[id];
        if (saved.start_time <= msg->start_time) saved = *msg;
      }
    }
    // planner_manager_->swarm_trajs_buf_[id].start_time_ = ros::Time::now(); // Un-reliable time sync

    /* Check Collision */
    // printf("Check Collision\n");
    if ((!bridge_mode_ || (exec_state_ == EXEC_TRAJ && msg->start_time <= now)) &&
        planner_manager_->checkCollision(id))
    {
      changeFSMExecState(REPLAN_TRAJ, "TRAJ_CHECK");
    }
  }

  bool EGOReplanFSM::predecessorsReady(const ros::Time &now) const
  {
    const int local_id = planner_manager_->pp_.drone_id;
    if (local_id <= 1)
      return true;
    if (!bridge_mode_)
      return have_recv_pre_agent_;

    std::lock_guard<std::mutex> lock(planner_manager_->swarm_traj_mutex_);
    const auto &cache = planner_manager_->swarm_trajs_buf_;
    for (int id = 1; id < local_id; ++id)
    {
      if (size_t(id) < cache.size() && cache[id].drone_id == id &&
          now >= cache[id].start_time_ && (now - cache[id].start_time_).toSec() < cache[id].duration_)
        continue;
      ROS_WARN_THROTTLE(2.0, "UDP startup waiting for an active trajectory from UAV%d", id);
      return false;
    }
    return true;
  }

  void EGOReplanFSM::swarmTrajsCallback(const traj_utils::MultiBsplinesPtr &msg)
  {
    if (bridge_mode_)
      return;
    multi_bspline_msgs_buf_ = *msg;

    // cout << "\033[45;33mmulti_bspline_msgs_buf.drone_id_from=" << multi_bspline_msgs_buf_.drone_id_from << " multi_bspline_msgs_buf_.traj.size()=" << multi_bspline_msgs_buf_.traj.size() << "\033[0m" << endl;

    if (!have_odom_)
    {
      ROS_ERROR("swarmTrajsCallback(): no odom!, return.");
      return;
    }

    if ((int)msg->traj.size() != msg->drone_id_from + 1) // drone_id must start from 0
    {
      ROS_ERROR("Wrong trajectory size! msg->traj.size()=%d, msg->drone_id_from+1=%d", (int)msg->traj.size(), msg->drone_id_from + 1);
      return;
    }

    // Step 1. receive the trajectories
    {
      std::lock_guard<std::mutex> lock(planner_manager_->swarm_traj_mutex_);

      auto &cache = planner_manager_->swarm_trajs_buf_;
      cache.clear();
      cache.resize(msg->traj.size());
      for (auto &peer : cache) peer.drone_id = -1;

      for (size_t i = 0; i < msg->traj.size(); i++)
      {
        if (msg->traj[i].pos_pts.size() == 0)
        {
          planner_manager_->swarm_trajs_buf_[i].drone_id = -1;
          continue;
        }

        if (msg->traj[i].order != 3) // only support B-spline order equals 3.
        {
          ROS_ERROR("Only support B-spline order equals 3.");
          planner_manager_->swarm_trajs_buf_[i].drone_id = -1;
          continue;
        }

        Eigen::Vector3d cp0(msg->traj[i].pos_pts[0].x, msg->traj[i].pos_pts[0].y, msg->traj[i].pos_pts[0].z);
        Eigen::Vector3d cp1(msg->traj[i].pos_pts[1].x, msg->traj[i].pos_pts[1].y, msg->traj[i].pos_pts[1].z);
        Eigen::Vector3d cp2(msg->traj[i].pos_pts[2].x, msg->traj[i].pos_pts[2].y, msg->traj[i].pos_pts[2].z);
        Eigen::Vector3d swarm_start_pt = (cp0 + 4 * cp1 + cp2) / 6;
        if ((swarm_start_pt - odom_pos_).norm() > planning_horizen_ * 4.0f / 3.0f)
        {
          planner_manager_->swarm_trajs_buf_[i].drone_id = -1;
          continue;
        }

        Eigen::MatrixXd pos_pts(3, msg->traj[i].pos_pts.size());
        Eigen::VectorXd knots(msg->traj[i].knots.size());
        for (size_t j = 0; j < msg->traj[i].knots.size(); ++j)
        {
          knots(j) = msg->traj[i].knots[j];
        }
        for (size_t j = 0; j < msg->traj[i].pos_pts.size(); ++j)
        {
          pos_pts(0, j) = msg->traj[i].pos_pts[j].x;
          pos_pts(1, j) = msg->traj[i].pos_pts[j].y;
          pos_pts(2, j) = msg->traj[i].pos_pts[j].z;
        }

        planner_manager_->swarm_trajs_buf_[i].drone_id = i;

        if (msg->traj[i].order % 2)
        {
          double cutback = (double)msg->traj[i].order / 2 + 1.5;
          planner_manager_->swarm_trajs_buf_[i].duration_ = msg->traj[i].knots[msg->traj[i].knots.size() - ceil(cutback)];
        }
        else
        {
          double cutback = (double)msg->traj[i].order / 2 + 1.5;
          planner_manager_->swarm_trajs_buf_[i].duration_ = (msg->traj[i].knots[msg->traj[i].knots.size() - floor(cutback)] + msg->traj[i].knots[msg->traj[i].knots.size() - ceil(cutback)]) / 2;
        }

        // planner_manager_->swarm_trajs_buf_[i].position_traj_ =
        UniformBspline pos_traj(pos_pts, msg->traj[i].order, msg->traj[i].knots[1] - msg->traj[i].knots[0]);
        pos_traj.setKnot(knots);
        planner_manager_->swarm_trajs_buf_[i].position_traj_ = pos_traj;

        planner_manager_->swarm_trajs_buf_[i].start_pos_ = planner_manager_->swarm_trajs_buf_[i].position_traj_.evaluateDeBoorT(0);

        planner_manager_->swarm_trajs_buf_[i].start_time_ = msg->traj[i].start_time;
      }
    }

    have_recv_pre_agent_ = true;

    printf("have_recv_pre_agent_==true\n");
  }

  void EGOReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
  {

    if (new_state == exec_state_)
      continously_called_times_++;
    else
      continously_called_times_ = 1;

    if (new_state == EMERGENCY_STOP && exec_state_ != EMERGENCY_STOP)
      flag_escape_emergency_ = true;
    exec_state_ = new_state;
    bridge_goal_completed_ = false;
  }

  std::pair<int, EGOReplanFSM::FSM_EXEC_STATE> EGOReplanFSM::timesOfConsecutiveStateCalls()
  {
    return std::pair<int, FSM_EXEC_STATE>(continously_called_times_, exec_state_);
  }

  void EGOReplanFSM::printFSMExecState()
  {
    static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};

    cout << "/uav"<< planner_manager_->pp_.drone_id <<" planner state: " + state_str[int(exec_state_)] << endl;
  }

  void EGOReplanFSM::updateGridApproach()
  {
    if (level_grid_approach_ && have_odom_ &&
        (exec_state_==GEN_NEW_TRAJ || exec_state_==REPLAN_TRAJ || exec_state_==EXEC_TRAJ) &&
        (odom_pos_-wps_.front()).norm()<.2 && odom_vel_.norm()<.2)
    {
      level_grid_approach_ = false; wp_id_ = 1; have_new_target_ = true;
      planner_manager_->global_data_.last_progress_time_ =
          planner_manager_->global_data_.global_traj_.getTimes().front();
      changeFSMExecState(GEN_NEW_TRAJ, "GRID_CRUISE");
    }
    else if (level_grid_approach_ && have_odom_ && exec_state_==EXEC_TRAJ &&
             (odom_pos_-wps_.front()).norm()>=.2)
    {
      const auto info = &planner_manager_->local_data_;
      const auto now = ros::Time::now();
      const double odom_age = (now-odom_stamp_).toSec();
      const double elapsed = (now-info->start_time_).toSec();
      // The optimized endpoint is soft: an expired spline can stop outside
      // the physical arrival gate. Allow settling, then plan from measured
      // odometry (GEN_NEW_TRAJ), never extrapolate the expired spline.
      if (!info->start_time_.isZero() && std::isfinite(info->duration_) && info->duration_>=0. &&
          elapsed>info->duration_+std::max(0.,replan_thresh_) &&
          !odom_stamp_.isZero() && odom_age>=0. && odom_age<=.5)
      {
        ROS_WARN_THROTTLE(1., "Grid approach ended before arrival; retrying from odometry.");
        changeFSMExecState(GEN_NEW_TRAJ, "GRID_APPROACH_RETRY");
      }
    }
  }

  void EGOReplanFSM::execFSMCallback(const ros::TimerEvent &e)
  {
    if (mission_gate_ && !mission_active_) return;
    updateGridApproach();
    // 暂停计时
    exec_timer_.stop(); // To avoid blockage (阻塞)

    static int fsm_num = 0;
    fsm_num++;
    if (fsm_num == 1000)
    {
      printFSMExecState();
      if (!have_odom_)
        cout << "no odom." << endl;
      if (!have_target_)
        // cout << "wait for goal or trigger." << endl;
      fsm_num = 0;
    }

    switch (exec_state_)
    {
    case INIT:
    {
      if (!have_odom_)
      {
        goto force_return;
        // return;
      }
      changeFSMExecState(WAIT_TARGET, "FSM");
      break;
    }

    case WAIT_TARGET:
    {
      if (!have_target_ || !have_trigger_)
        goto force_return;
      // return;
      else
      {
        changeFSMExecState(SEQUENTIAL_START, "FSM");
      }
      break;
    }

    // 按顺序启动
    case SEQUENTIAL_START: // for swarm
    {
      if (predecessorsReady(ros::Time::now()))
      {
        if (have_odom_ && have_target_ && have_trigger_)
        {
          bool success = planFromGlobalTraj(10); // zx-todo
          if (success)
          {
            changeFSMExecState(EXEC_TRAJ, "FSM");

            publishSwarmTrajs(true);
          }
          else
          {
            ROS_ERROR("Failed to generate the first trajectory!!!");
            changeFSMExecState(SEQUENTIAL_START, "FSM");
          }
        }
        else
        {
          ROS_ERROR("No odom or no target! have_odom_=%d, have_target_=%d", have_odom_, have_target_);
        }
      }

      break;
    }

    case GEN_NEW_TRAJ:
    {

      // Eigen::Vector3d rot_x = odom_orient_.toRotationMatrix().block(0, 0, 3, 1);
      // start_yaw_(0)         = atan2(rot_x(1), rot_x(0));
      // start_yaw_(1) = start_yaw_(2) = 0.0;

      bool success = planFromGlobalTraj(10); // zx-todo
      if (success)
      {
        changeFSMExecState(EXEC_TRAJ, "FSM");
        publishSwarmTrajs(false);
      }
      else
      {
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }
      break;
    }

    case REPLAN_TRAJ:
    {
      if (tracksWaypointsInOrder())
      {
        if (advanceMissionWaypoint() || !hasFreshWaypointOdometry()) break;
        const ros::Time now = ros::Time::now();
        if (now < waypoint_retry_after_) break;

        const auto &local = planner_manager_->local_data_;
        const bool expired = local.start_time_.isZero() ||
                             (now - local.start_time_).toSec() >= local.duration_;
        const bool restart = expired || waypoint_replan_failures_ >= kWaypointReplanFailuresBeforeRestart;
        if (restart)
          ROS_INFO_THROTTLE(1.0, "Restarting waypoint %d planning from current odometry.", wp_id_);
        if (restart ? planFromGlobalTraj(1) : planFromCurrentTraj(1))
        {
          waypoint_replan_failures_ = 0;
          waypoint_replan_holding_ = false;
          waypoint_retry_after_ = ros::Time();
          changeFSMExecState(EXEC_TRAJ, "FSM");
          publishSwarmTrajs(false);
        }
        else
        {
          if (expired && !waypoint_replan_holding_)
          {
            callEmergencyStop(odom_pos_);
            waypoint_replan_holding_ = true;
          }
          waypoint_replan_failures_ = restart ? kWaypointReplanFailuresBeforeRestart + 1 :
                                              waypoint_replan_failures_ + 1;
          if (restart) waypoint_retry_after_ = now + ros::Duration(0.2);
          changeFSMExecState(REPLAN_TRAJ, "WP_RETRY");
          ROS_WARN_THROTTLE(1.0, "Waypoint %d replan failed; retrying with updated occupancy.", wp_id_);
        }
        break;
      }

      if (planFromCurrentTraj(1))
      {
        changeFSMExecState(EXEC_TRAJ, "FSM");
        publishSwarmTrajs(false);
      }
      else
      {
        const auto &local = planner_manager_->local_data_;
        if ((executing_horizontal_ || usesWaypointAltitudePolicy()) &&
            (local.start_time_.isZero() || (ros::Time::now() - local.start_time_).toSec() >= local.duration_))
          changeFSMExecState(EMERGENCY_STOP, "LEVEL_REPLAN");
        else
          changeFSMExecState(REPLAN_TRAJ, "FSM");
      }

      break;
    }

    case EXEC_TRAJ:
    {
      /* determine if need to replan */
      LocalTrajData *info = &planner_manager_->local_data_;
      ros::Time time_now = ros::Time::now();
      double t_cur = (time_now - info->start_time_).toSec();
      t_cur = min(info->duration_, t_cur);

      // 当前位置从轨迹中读取
      Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t_cur);

      if (level_grid_approach_) break; // Keep its zero-speed endpoint until measured arrival.

      /* 1. 动态重定位逻辑：当目标点进入雷达感知范围且被障碍物占据时进行重定位 */
      if (!tracksWaypointsInOrder() && wp_id_ >= 0 && wp_id_ < waypoint_num_ &&
          wp_id_ < static_cast<int>(wps_.size()) &&
          (wps_[wp_id_] - pos).norm() < planning_horizen_ &&
          planner_manager_->grid_map_->getInflateOccupancy(wps_[wp_id_]) == 1 &&
          (last_wp_reloc_time_.isZero() || (time_now - last_wp_reloc_time_).toSec() >= 0.2))
      {
        last_wp_reloc_time_ = time_now;
        Eigen::Vector3d old_wp = wps_[wp_id_];
        if (checkAndFixTarget(wps_[wp_id_], 1.5) && (wps_[wp_id_] - old_wp).norm() > 1e-2)
        {
          ROS_INFO("Waypoint %d enters radar range and relocated, updating global trajectory...", wp_id_);
          visualization_->displayGoalPoint(wps_[wp_id_], Eigen::Vector4d(1.0, 1.0, 0, 1), 0.3, 100 + wp_id_);

          std::vector<Eigen::Vector3d> remaining_wps;
          for (int i = wp_id_; i < waypoint_num_; i++) remaining_wps.push_back(wps_[i]);

          Eigen::Vector3d reference_start = odom_pos_, reference_velocity = odom_vel_;
          const auto &global = planner_manager_->global_data_;
          double altitude = 0.0, run_end = 0.0;
          if (global.global_traj_.getAltitudeRun(global.last_progress_time_, altitude, run_end) &&
              std::abs(old_wp.z() - altitude) < 1e-6)
          {
            reference_start.z() = old_wp.z();
            reference_velocity.z() = 0.0;
          }
          if (planner_manager_->planGlobalTrajWaypoints(reference_start, reference_velocity,
              Eigen::Vector3d::Zero(), remaining_wps, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()))
          {
            end_pt_ = wps_.back();
            have_new_target_ = true;
            constexpr double step_size_t = 0.1;
            int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
            vector<Eigen::Vector3d> global_traj(i_end);
            for (int i = 0; i < i_end; i++) global_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
            visualization_->displayGlobalPathList(global_traj, 0.1, 0, getColorByDroneId());

            changeFSMExecState(REPLAN_TRAJ, "WP_RELOC");
            goto force_return;
          }
        }
      }

      // Strict missions target one waypoint at a time. A planned spline
      // reaching its endpoint does not prove that the physical UAV arrived.
      if (tracksWaypointsInOrder())
      {
        if (!advanceMissionWaypoint() && (t_cur > replan_thresh_ || t_cur >= info->duration_))
          changeFSMExecState(REPLAN_TRAJ, "WP_TRACK");
        break;
      }

      /* 2. 检查是否到达或平滑越过中间路径点 */
      bool passed_intermediate_wp = false;
      if ((target_type_ == TARGET_TYPE::PRESET_TARGET ||
           target_type_ == TARGET_TYPE::GENERATE_TARGET) &&
          wp_id_ >= 0 && wp_id_ < waypoint_num_ - 1 &&
          wp_id_ < static_cast<int>(wps_.size()))
      {
        const Eigen::Vector3d &curr_wp = wps_[wp_id_];
        const Eigen::Vector3d &prev_wp = wp_id_ > 0 ? wps_[wp_id_ - 1] : scan_entry_;
        const bool level_leg = std::abs(curr_wp.z() - prev_wp.z()) < 1e-4;
        if (level_leg)
        {
          passed_intermediate_wp = (curr_wp - pos).head<2>().norm() < no_replan_thresh_;
          if (!passed_intermediate_wp)
          {
            const Eigen::Vector2d leg = (curr_wp - prev_wp).head<2>();
            const Eigen::Vector2d offset = (pos - curr_wp).head<2>();
            if (leg.norm() > 0.2)
            {
              const Eigen::Vector2d dir = leg.normalized();
              const double along = offset.dot(dir);
              const double lateral = (offset - along * dir).norm();
              if (along >= 0.0 && lateral <= 2.5) passed_intermediate_wp = true;
            }
            if (!passed_intermediate_wp && wp_id_ + 1 < static_cast<int>(wps_.size()))
            {
              const Eigen::Vector2d next_leg = (wps_[wp_id_ + 1] - curr_wp).head<2>();
              if (next_leg.norm() > 0.2 &&
                  offset.dot(next_leg.normalized()) > 0.5 &&
                  offset.norm() < 2.5)
                passed_intermediate_wp = true;
            }
          }
        }
        else
        {
          passed_intermediate_wp = (curr_wp - pos).norm() < no_replan_thresh_;
        }
      }
      if (passed_intermediate_wp)
      {
        wp_id_++;
        // 此处不再重新调用 planNextWaypoint，以保持全局轨迹的连续平滑，不减速。
      }
      else if ((local_target_pt_ - end_pt_).norm() < 1e-3) // end_pt_是最终目标点，
      {
        if (t_cur > info->duration_ - 1e-2)
        {
          const double final_goal_tol = usesWaypointAltitudePolicy() ? std::min(no_replan_thresh_, 0.2) : no_replan_thresh_;
          if ((executing_horizontal_ || usesWaypointAltitudePolicy()) && (end_pt_ - odom_pos_).norm() >= final_goal_tol)
          {
            changeFSMExecState(REPLAN_TRAJ, "LEVEL_GOAL_TRACK");
            break;
          }
          have_target_ = false;
          have_trigger_ = false;

          if (target_type_ == TARGET_TYPE::PRESET_TARGET)
          {
            wp_id_ = 0;
            planNextWaypoint(wps_[wp_id_]);
          }

          changeFSMExecState(WAIT_TARGET, "FSM");
          bridge_goal_completed_ = target_type_ != TARGET_TYPE::PRESET_TARGET;
          goto force_return;
          // return;
        }
        else if ((end_pt_ - pos).norm() > no_replan_thresh_ && t_cur > replan_thresh_)
        {
          changeFSMExecState(REPLAN_TRAJ, "FSM");
        }
      }
      else if (t_cur > replan_thresh_)
      {
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }

      break;
    }

    case EMERGENCY_STOP:
    {

      if (flag_escape_emergency_) // Avoiding repeated calls
      {
        callEmergencyStop(odom_pos_);
        waypoint_replan_holding_ = true;
      }
      else
      {
        if (enable_fail_safe_ && hasFreshWaypointOdometry() && odom_vel_.norm() < 0.1)
          changeFSMExecState(tracksWaypointsInOrder() ? REPLAN_TRAJ : GEN_NEW_TRAJ, "STOP_RECOVERY");
      }

      flag_escape_emergency_ = false;
      break;
    }
    }

    data_disp_.header.stamp = ros::Time::now();
    data_disp_pub_.publish(data_disp_);

    force_return:;
    exec_timer_.start();
  }

  bool EGOReplanFSM::planFromGlobalTraj(const int trial_times /*=1*/) //zx-todo
  {
    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    start_acc_.setZero();

    bool flag_random_poly_init;
    // 如果切换了exec状态,timesOfConsecutiveStateCalls().first=1
    if (timesOfConsecutiveStateCalls().first == 1)
      flag_random_poly_init = false;
    else
      flag_random_poly_init = true;

    for (int i = 0; i < trial_times; i++)
    {
      if (callReboundReplan(true, flag_random_poly_init))
      {
        return true;
      }
    }
    return false;
  }

  bool EGOReplanFSM::planFromCurrentTraj(const int trial_times /*=1*/)
  {

    LocalTrajData *info = &planner_manager_->local_data_;
    ros::Time time_now = ros::Time::now();
    double t_cur = (time_now - info->start_time_).toSec();

    if ((executing_horizontal_ || usesWaypointAltitudePolicy()) &&
        (waypoint_replan_holding_ || info->start_time_.isZero() || t_cur >= info->duration_))
      return planFromGlobalTraj(trial_times);

    //cout << "info->velocity_traj_=" << info->velocity_traj_.get_control_points() << endl;

    // 将start_pt改为当前位置?
    start_pt_ = info->position_traj_.evaluateDeBoorT(t_cur);
    start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
    start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

    bool success = callReboundReplan(false, false);

    if (!success)
    {
      success = callReboundReplan(true, false);
      //changeFSMExecState(EXEC_TRAJ, "FSM");
      if (!success)
      {
        for (int i = 0; i < trial_times; i++)
        {
          success = callReboundReplan(true, true);
          if (success)
            break;
        }
        if (!success)
        {
          return false;
        }
      }
    }

    return true;
  }

  void EGOReplanFSM::checkCollisionCallback(const ros::TimerEvent &e)
  {

    if (mission_gate_ && !mission_active_) return;
    LocalTrajData *info = &planner_manager_->local_data_;
    auto map = planner_manager_->grid_map_;

    if (exec_state_ == WAIT_TARGET || (bridge_mode_ && exec_state_ == SEQUENTIAL_START) ||
        info->start_time_.toSec() < 1e-5)
      return;

    /* ---------- check lost of depth ---------- */
    if(map->getOdomDepthTimeout())
    {
      ROS_ERROR("Depth Lost! EMERGENCY_STOP");
      enable_fail_safe_ = false;
      changeFSMExecState(EMERGENCY_STOP, "SAFETY");
    }
    else
    {
      if(enable_fail_safe_ == false)
      {
        ROS_INFO("Depth Get! GEN_NEW_TRAJ");
        enable_fail_safe_ = true;
      }
    }

    if (exec_state_ == EMERGENCY_STOP || (waypoint_replan_holding_ && exec_state_ != EXEC_TRAJ)) return;

    /* ---------- snapshot swarm trajectories under lock ---------- */
    SwarmTrajData swarm_trajs_snapshot;
    {
      std::lock_guard<std::mutex> lock(planner_manager_->swarm_traj_mutex_);
      swarm_trajs_snapshot = planner_manager_->swarm_trajs_buf_;
    }

    /* ---------- check trajectory ---------- */
    constexpr double time_step = 0.01;
    double t_cur = (ros::Time::now() - info->start_time_).toSec();
    Eigen::Vector3d p_cur = info->position_traj_.evaluateDeBoorT(t_cur);
    const double CLEARANCE = 1.0 * planner_manager_->getSwarmClearance();
    double t_cur_global = ros::Time::now().toSec();
    double t_2_3 = info->duration_ * 2 / 3;
    for (double t = t_cur; t < info->duration_; t += time_step)
    {
      if (!executing_horizontal_ && !usesWaypointAltitudePolicy() && t_cur < t_2_3 && t >= t_2_3)
        break; // Legacy 3D candidates are only checked over their planning horizon.

      bool occ = false;
      occ |= map->getInflateOccupancy(info->position_traj_.evaluateDeBoorT(t));

      for (size_t id = 0; id < swarm_trajs_snapshot.size(); id++)
      {
        if ((swarm_trajs_snapshot.at(id).drone_id != (int)id) || (swarm_trajs_snapshot.at(id).drone_id == planner_manager_->pp_.drone_id))
        {
          continue;
        }

        double t_X = t_cur_global - swarm_trajs_snapshot.at(id).start_time_.toSec();
        double neighbor_dur = swarm_trajs_snapshot.at(id).duration_;
        // Skip neighbor trajectories that have already expired to avoid
        // false collision detection when neighbor has finished its trajectory.
        if (t_X < 0.0 || t_X > neighbor_dur)
        {
          continue;
        }

        Eigen::Vector3d swarm_pridicted = swarm_trajs_snapshot.at(id).position_traj_.evaluateDeBoorT(t_X);
        double dist = (p_cur - swarm_pridicted).norm();

        if (dist < CLEARANCE)
        {
          occ = true;
          break;
        }
      }

      if (occ)
      {
        if ((executing_horizontal_ || usesWaypointAltitudePolicy()) && t - t_cur < emergency_time_)
        {
          // Do not spend the remaining stop window on lateral replanning.
          changeFSMExecState(EMERGENCY_STOP, "LEVEL_SAFETY");
          return;
        }
        if (planFromCurrentTraj()) // Make a chance
        {
          changeFSMExecState(EXEC_TRAJ, "SAFETY");
          publishSwarmTrajs(false);
          return;
        }
        else
        {
          if (t - t_cur < emergency_time_) // 0.8s of emergency time
          {
            ROS_WARN("Suddenly discovered obstacles. emergency stop! time=%f", t - t_cur);
            changeFSMExecState(EMERGENCY_STOP, "SAFETY");
          }
          else
          {
            ROS_WARN("current traj in collision, replan.");
            changeFSMExecState(REPLAN_TRAJ, "SAFETY");
          }
          return;
        }
        break;
      }
    }
  }

  bool EGOReplanFSM::usesWaypointAltitudePolicy() const
  {
    return target_type_ == PRESET_TARGET || target_type_ == GENERATE_TARGET;
  }

  bool EGOReplanFSM::hasObstacleBetween(const Eigen::Vector3d &start, const Eigen::Vector3d &goal) const
  {
    auto &map = *planner_manager_->grid_map_;
    const Eigen::Vector3d travel = goal - start;
    const int steps = std::max(1, static_cast<int>(std::ceil(2.0 * travel.norm() / map.getResolution())));
    for (int i = 0; i <= steps; ++i)
      if (map.getInflateOccupancy(start + travel * (static_cast<double>(i) / steps)) != 0) return true;
    return false;
  }

  bool EGOReplanFSM::planLevelWaypoint(bool use_poly_init, bool random_poly, bool &used_horizontal)
  {
    auto &manager = *planner_manager_;
    auto &map = *manager.grid_map_;
    const Eigen::Vector3d requested = local_target_pt_;
    const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
    const double cruise = requested.z();
    const bool above_cruise = start_pt_.z() > cruise + 0.25;
    const double floor_altitude = std::min(start_pt_.z(), cruise);
    const bool strict_order = tracksWaypointsInOrder();
    const bool at_final_goal = (requested - end_pt_).norm() < 0.2;
    const double shift_limit = (strict_waypoint_tracking_ && at_final_goal) ? kStrictWaypointMaxShift : 1.5;

    Eigen::Vector3d target = requested;
    target.z() = cruise;
    const bool has_level_target = checkAndFixTarget(target, shift_limit);

    // Prepare lateral track candidates along the current scan leg (if enabled).
    struct TrackCandidate
    {
      Eigen::Vector3d point;
      double cost;
    };
    std::vector<TrackCandidate> tracks;
    double track_along = 0.0;
    double leg_length = 0.0;
    const bool scan = scan_segment_tracking_ && wp_id_ >= 0 && wp_id_ < static_cast<int>(wps_.size());
    if (scan)
    {
      const Eigen::Vector3d &end = wps_[wp_id_];
      const Eigen::Vector3d &begin = wp_id_ ? wps_[wp_id_ - 1] : scan_entry_;
      const Eigen::Vector2d leg = (end - begin).head<2>();
      leg_length = leg.norm();
      if (leg_length > 0.2)
      {
        const Eigen::Vector2d direction = leg.normalized();
        const Eigen::Vector2d side(-direction.y(), direction.x());
        track_along = std::min(leg_length + 0.30,
            (start_pt_ - begin).head<2>().dot(direction) + planning_horizen_);
        const bool near_leg_end = track_along >= leg_length - 0.1;
        const int half_slots = near_leg_end ? 5 : 6;
        const double lateral = (start_pt_ - begin).head<2>().dot(side);
        Eigen::Vector3d level_start = start_pt_;
        level_start.z() = cruise;
        for (int i = -half_slots; i <= half_slots; ++i)
        {
          Eigen::Vector3d point = end;
          point.head<2>() = begin.head<2>() + track_along * direction + (0.35 * i) * side;
          point.z() = cruise;
          if (map.getInflateOccupancy(point) != 0) continue;
          if (near_leg_end)
          {
            bool clear = true;
            for (int x = -1; x <= 1 && clear; ++x)
              for (int y = -1; y <= 1 && clear; ++y)
                clear = map.getInflateOccupancy(point + 0.15 * Eigen::Vector3d(x, y, 0.0)) == 0;
            if (!clear) continue;
          }
          const double candidate_lateral = 0.35 * i;
          const double cost = std::abs(candidate_lateral - lateral) + 0.25 * std::abs(candidate_lateral) +
                              (hasObstacleBetween(level_start, point) ? 2.0 : 0.0);
          tracks.push_back({point, cost});
        }
        std::sort(tracks.begin(), tracks.end(), [](const TrackCandidate &a, const TrackCandidate &b) {
          return a.cost < b.cost;
        });
      }
    }
    else if (!at_final_goal)
    {
      const Eigen::Vector2d leg = (requested - start_pt_).head<2>();
      leg_length = leg.norm();
      if (leg_length > 0.2)
      {
        const Eigen::Vector2d direction = leg.normalized();
        const Eigen::Vector2d side(-direction.y(), direction.x());
        Eigen::Vector3d level_start = start_pt_;
        level_start.z() = cruise;
        for (int i = -6; i <= 6; ++i)
        {
          if (i == 0) continue;
          Eigen::Vector3d point = requested;
          point.head<2>() += (0.35 * i) * side;
          point.z() = cruise;
          if (map.getInflateOccupancy(point) != 0) continue;
          const double cost = 0.25 * std::abs(0.35 * i) +
                              (hasObstacleBetween(level_start, point) ? 2.0 : 0.0);
          tracks.push_back({point, cost});
        }
        std::sort(tracks.begin(), tracks.end(), [](const TrackCandidate &a, const TrackCandidate &b) {
          return a.cost < b.cost;
        });
      }
    }

    // Priority 1: strict horizontal detour when already near mission altitude.
    if (!above_cruise)
    {
      if (has_level_target)
      {
        Eigen::Vector3d velocity = target.isApprox(requested) ? local_target_vel_ : zero;
        if (manager.reboundReplan(start_pt_, start_vel_, start_acc_, target, velocity,
                                 use_poly_init || !executing_horizontal_, random_poly, true, strict_order,
                                 floor_altitude, max_avoidance_altitude_))
        {
          used_horizontal = true;
          return true;
        }
        if (velocity.squaredNorm() > 1e-6 &&
            manager.reboundReplan(start_pt_, start_vel_, start_acc_, target, zero,
                                  true, false, true, strict_order,
                                  floor_altitude, max_avoidance_altitude_))
        {
          used_horizontal = true;
          return true;
        }
      }

      const size_t max_level_attempts = std::min<size_t>(4, tracks.size());
      for (size_t k = 0; k < max_level_attempts; ++k)
      {
        const auto &point = tracks[k].point;
        if (manager.reboundReplan(start_pt_, start_vel_, start_acc_, point, zero, true, false,
                                 true, true, floor_altitude, max_avoidance_altitude_))
        {
          if (scan && track_along > leg_length) setWaypointReference(point);
          used_horizontal = true;
          return true;
        }
      }
    }

    // Priority 2: bounded upward 3D detour within [floor_altitude, max_avoidance_altitude_].
    // Also handles smooth bounded descent back to cruise when above_cruise is true.
    if (max_avoidance_altitude_ <= cruise + 0.1) return false;
    const bool poly_init_3d = use_poly_init || executing_horizontal_;
    if (!above_cruise)
    {
      ROS_INFO_THROTTLE(1.0, "Horizontal detour blocked; trying bounded upward avoidance in [%.2f, %.2f].",
                        floor_altitude, max_avoidance_altitude_);
    }

    if (has_level_target)
    {
      Eigen::Vector3d velocity = (above_cruise && target.isApprox(requested)) ? local_target_vel_ : zero;
      if (manager.reboundReplan(start_pt_, start_vel_, start_acc_, target, velocity,
                               poly_init_3d, false, false, strict_order,
                               floor_altitude, max_avoidance_altitude_))
      {
        used_horizontal = false;
        return true;
      }
      if (velocity.squaredNorm() > 1e-6 &&
          manager.reboundReplan(start_pt_, start_vel_, start_acc_, target, zero,
                                true, false, false, strict_order,
                                floor_altitude, max_avoidance_altitude_))
      {
        used_horizontal = false;
        return true;
      }
    }

    const size_t max_3d_tracks = std::min<size_t>(3, tracks.size());
    for (size_t k = 0; k < max_3d_tracks; ++k)
    {
      const auto &point = tracks[k].point;
      if (manager.reboundReplan(start_pt_, start_vel_, start_acc_, point, zero, true, false,
                               false, true, floor_altitude, max_avoidance_altitude_))
      {
        if (scan && track_along > leg_length) setWaypointReference(point);
        used_horizontal = false;
        return true;
      }
    }

    // If the cruise-level lookahead itself is buried inside brush, temporarily
    // aim over the obstacle within max_avoidance_altitude_; once past it,
    // above_cruise will smoothly guide the vehicle back down to cruise.
    const bool can_raise_goal = !at_final_goal || (scan && wp_id_ + 1 < waypoint_num_);
    if (can_raise_goal)
    {
      const double start_z = above_cruise ? std::min(start_pt_.z(), max_avoidance_altitude_) :
                                            std::min(cruise + 0.6, max_avoidance_altitude_);
      for (double z = start_z; z <= max_avoidance_altitude_ + 1e-6; z += 0.6)
      {
        const double goal_z = std::min(z, max_avoidance_altitude_);
        Eigen::Vector3d raised = requested;
        raised.z() = goal_z;
        if (checkAndFixTarget(raised, shift_limit) &&
            manager.reboundReplan(start_pt_, start_vel_, start_acc_, raised, zero, true, false,
                                 false, strict_order, floor_altitude, max_avoidance_altitude_))
        {
          used_horizontal = false;
          return true;
        }
        if (goal_z >= max_avoidance_altitude_ - 1e-6) break;
      }
    }
    return false;
  }

  bool EGOReplanFSM::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj)
  {
    const bool strict = tracksWaypointsInOrder() && wp_id_ >= 0 &&
                        wp_id_ < static_cast<int>(wps_.size());
    if (strict && !hasFreshWaypointOdometry()) return false;
    auto &map = planner_manager_->grid_map_;
    if (strict && (map->getInflateOccupancy(end_pt_) != 0 ||
        (scan_segment_tracking_ && waypoint_replan_failures_ >= kWaypointReplanFailuresBeforeRestart)))
    {
      const auto &requested = wps_[wp_id_];
      Eigen::Vector3d candidate = scan_segment_tracking_ ? scanTarget() : requested;
      if (checkAndFixTarget(candidate, kStrictWaypointMaxShift) && setWaypointReference(candidate))
      {
        visualization_->displayGoalPoint(candidate, Eigen::Vector4d(1.0, 1.0, 0, 1), 0.3, 100 + wp_id_);
        start_pt_ = odom_pos_;
        start_vel_ = odom_vel_;
        start_acc_.setZero();
      }
    }

    auto &progress = planner_manager_->global_data_.last_progress_time_;
    const double previous_progress = progress;
    const bool horizontal = getLocalTarget();
    const bool waypoint_altitude = usesWaypointAltitudePolicy();
    const bool use_poly_init = have_new_target_ || flag_use_poly_init || horizontal != executing_horizontal_;

    const bool level_leg = waypoint_altitude && horizontal;
    bool used_horizontal = horizontal;
    bool plan_and_refine_success;
    if (level_leg)
    {
      plan_and_refine_success = planLevelWaypoint(use_poly_init, flag_randomPolyTraj, used_horizontal);
    }
    else
    {
      double minimum = -std::numeric_limits<double>::infinity();
      double maximum = std::numeric_limits<double>::infinity();
      if (waypoint_altitude)
      {
        minimum = std::min(start_pt_.z(), local_target_pt_.z());
        maximum = max_avoidance_altitude_;
      }
      plan_and_refine_success = planner_manager_->reboundReplan(
          start_pt_, start_vel_, start_acc_, local_target_pt_, local_target_vel_,
          use_poly_init, flag_randomPolyTraj, horizontal, strict, minimum, maximum);
    }
    if (!plan_and_refine_success) progress = previous_progress;
    have_new_target_ = false;

    // comment
    // cout << "refine_success=" << plan_and_refine_success << endl;

    if (plan_and_refine_success)
    {
      waypoint_replan_holding_ = false;
      executing_horizontal_ = used_horizontal;
      auto info = &planner_manager_->local_data_;

      traj_utils::Bspline bspline;
      bspline.order = 3;
      bspline.start_time = info->start_time_;
      bspline.traj_id = info->traj_id_;

      Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
      bspline.pos_pts.reserve(pos_pts.cols());
      for (int i = 0; i < pos_pts.cols(); ++i)
      {
        geometry_msgs::Point pt;
        pt.x = pos_pts(0, i);
        pt.y = pos_pts(1, i);
        pt.z = pos_pts(2, i);
        bspline.pos_pts.push_back(pt);
      }

      Eigen::VectorXd knots = info->position_traj_.getKnot();
      // cout << knots.transpose() << endl;
      bspline.knots.reserve(knots.rows());
      for (int i = 0; i < knots.rows(); ++i)
      {
        bspline.knots.push_back(knots(i));
      }

      /* 1. publish traj to traj_server */
      bspline_pub_.publish(bspline);

      /* 2. publish traj to the next drone of swarm */

      /* 3. publish traj for visualization */
      // 发布优化后的轨迹   "/optimal_list" , 颜色和scale已经内置
      visualization_->displayOptimalList(info->position_traj_.get_control_points(), 0);
    }

    return plan_and_refine_success;
  }

  void EGOReplanFSM::bridgeRequestCallback(const std_msgs::EmptyConstPtr &)
  {
    // Only a currently executing trajectory may repair a missed startup chain.
    // Preserve its source time, and never revive an expired or emergency path.
    if (!have_odom_ || exec_state_ != EXEC_TRAJ) return;
    const auto info = &planner_manager_->local_data_;
    const auto now = ros::Time::now();
    const double age = (now - info->start_time_).toSec();
    if (info->start_time_.isZero() || !std::isfinite(age) || age < 0 ||
        !std::isfinite(info->duration_) || age >= info->duration_) return;
    const int id = planner_manager_->pp_.drone_id;
    if (id > 1 && multi_bspline_msgs_buf_.traj.size() < size_t(id)) return;
    for (int i = 1; i < id; ++i)
    {
      const auto &m = multi_bspline_msgs_buf_.traj[i];
      if (m.drone_id != i || m.order != 3 || m.pos_pts.size() < 4 ||
          m.knots.size() != m.pos_pts.size() + 4 || m.start_time.isZero()) return;
      const double predecessor_age = (now - m.start_time).toSec();
      const double end = m.knots[m.pos_pts.size()];
      if (!std::isfinite(end) || predecessor_age < 0 || predecessor_age >= end) return;
    }
    publishSwarmTrajs(true, false);
  }

  bool EGOReplanFSM::getCurrentTrajectory(traj_utils::GetCurrentTrajectory::Request &,
                                         traj_utils::GetCurrentTrajectory::Response &response)
  {
    response = traj_utils::GetCurrentTrajectory::Response();
    response.valid = currentTrajectory(response.trajectory);
    return true;
  }

  bool EGOReplanFSM::currentTrajectory(traj_utils::Bspline &trajectory)
  {
    if (!have_odom_ || exec_state_ != EXEC_TRAJ || (mission_gate_ && !mission_active_))
      return false;
    const auto now = ros::Time::now();
    const auto &local = planner_manager_->local_data_;
    if (local.start_time_.isZero() || now < local.start_time_ || !std::isfinite(local.duration_) ||
        (now - local.start_time_).toSec() >= local.duration_)
      return false;

    auto spline = makeLocalSpline();
    if (!usableBridgeSnapshot(spline, planner_manager_->pp_.drone_id, now, ros::Time(), 0.0))
      return false;
    trajectory = std::move(spline);
    return true;
  }

  bool EGOReplanFSM::bridgeBroadcastTrajectory(traj_utils::Bspline &trajectory)
  {
    if (currentTrajectory(trajectory))
      return true;

    if (!bridge_goal_completed_ || exec_state_ != WAIT_TARGET || have_target_ ||
        !have_odom_ || (mission_gate_ && !mission_active_) || odom_stamp_.isZero() ||
        !odom_pos_.allFinite() || !odom_vel_.allFinite())
      return false;

    const double age = (ros::Time::now() - odom_stamp_).toSec();
    constexpr double max_odom_age = 0.5;
    constexpr double settled_speed = 0.2;
    constexpr double endpoint_tolerance = 0.5;
    constexpr double prediction_horizon = 2.0;
    if (age < 0.0 || age > max_odom_age || odom_vel_.norm() > settled_speed ||
        (odom_pos_ - end_pt_).norm() > endpoint_tolerance)
      return false;

    // A fresh, short-lived prediction from the measured position. Do not change
    // the local spline or trajectory server, and do not revive the finished path.
    trajectory = traj_utils::Bspline();
    trajectory.drone_id = planner_manager_->pp_.drone_id;
    trajectory.order = 3;
    trajectory.traj_id = planner_manager_->local_data_.traj_id_;
    trajectory.start_time = odom_stamp_;
    for (int i = -3; i <= 4; ++i)
      trajectory.knots.push_back(i * prediction_horizon);
    geometry_msgs::Point point;
    point.x = odom_pos_.x();
    point.y = odom_pos_.y();
    point.z = odom_pos_.z();
    trajectory.pos_pts.assign(4, point);
    return true;
  }

  void EGOReplanFSM::bridgeTrajectoryTick(const ros::TimerEvent &)
  {
    traj_utils::Bspline trajectory;
    if (bridgeBroadcastTrajectory(trajectory))
      broadcast_bspline_pub_.publish(trajectory);
  }

  void EGOReplanFSM::publishNeighborTrajectories(const ros::WallTimerEvent &)
  {
    constexpr double min_remaining = 0.1; // Match the optimizer's end-of-spline margin.
    std_msgs::Int32MultiArray usable;
    const auto now = ros::Time::now();
    {
      std::lock_guard<std::mutex> lock(planner_manager_->swarm_traj_mutex_);
      for (const auto &peer : planner_manager_->swarm_trajs_buf_)
      {
        if (peer.drone_id <= 0 || peer.drone_id == planner_manager_->pp_.drone_id ||
            peer.start_time_.isZero() || now < peer.start_time_)
          continue;
        if (peer.duration_ - (now - peer.start_time_).toSec() > min_remaining)
          usable.data.push_back(peer.drone_id);
      }
    }
    neighbor_trajectory_pub_.publish(usable);
  }

  traj_utils::Bspline EGOReplanFSM::makeLocalSpline()
  {
    auto info = &planner_manager_->local_data_;

    traj_utils::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.drone_id = planner_manager_->pp_.drone_id;
    bspline.traj_id = info->traj_id_;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();
    // cout << knots.transpose() << endl;
    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    return bspline;
  }

  void EGOReplanFSM::publishSwarmTrajs(bool startup_pub, bool broadcast)
  {
    const auto bspline = makeLocalSpline();
    if (startup_pub)
    {
      multi_bspline_msgs_buf_.drone_id_from = planner_manager_->pp_.drone_id; // zx-todo
      if ((int)multi_bspline_msgs_buf_.traj.size() == planner_manager_->pp_.drone_id + 1)
      {
        multi_bspline_msgs_buf_.traj.back() = bspline;
      }
      else if ((int)multi_bspline_msgs_buf_.traj.size() == planner_manager_->pp_.drone_id)
      {
        multi_bspline_msgs_buf_.traj.push_back(bspline);
      }
      else if (planner_manager_->pp_.drone_id == 1 && (int)multi_bspline_msgs_buf_.traj.size() == 0)
      {
        multi_bspline_msgs_buf_.traj.push_back(traj_utils::Bspline());
        multi_bspline_msgs_buf_.traj.push_back(bspline);
      }
      else
      {
        ROS_ERROR("Wrong traj nums and drone_id pair!!! traj.size()=%d, drone_id=%d", (int)multi_bspline_msgs_buf_.traj.size(), planner_manager_->pp_.drone_id);
        // return plan_and_refine_success;
      }
      swarm_trajs_pub_.publish(multi_bspline_msgs_buf_);
    }

    if (broadcast) broadcast_bspline_pub_.publish(bspline);
  }

  bool EGOReplanFSM::callEmergencyStop(Eigen::Vector3d stop_pos)
  {

    planner_manager_->EmergencyStop(stop_pos);
    executing_horizontal_ = false;

    auto info = &planner_manager_->local_data_;

    /* publish traj */
    traj_utils::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.traj_id = info->traj_id_;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();
    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    bspline_pub_.publish(bspline);

    return true;
  }

  bool EGOReplanFSM::getLocalTarget()
  {
    auto &global = planner_manager_->global_data_;
    auto &reference = global.global_traj_;
    double altitude = 0.0, run_end = 0.0;
    if (level_grid_approach_)
    {
      local_target_pt_ = wps_.front();
      local_target_vel_.setZero();
      return reference.getAltitudeRun(0.0, altitude, run_end);
    }

    const double duration = global.global_duration_;
    const double step = planning_horizen_ / (20 * planner_manager_->pp_.max_vel_);
    double progress = global.last_progress_time_;
    bool horizontal = reference.getAltitudeRun(progress, altitude, run_end);
    if (run_end < duration && (global.getPosition(run_end) - start_pt_).norm() < 0.2)
    {
      // Avoid starting the next altitude run before reaching the shared waypoint.
      progress = run_end;
      horizontal = reference.getAltitudeRun(progress, altitude, run_end);
    }

    const double limit = run_end;
    double closest = progress, min_distance = std::numeric_limits<double>::infinity();
    double t = progress;
    for (; t < limit; t = std::min(t + step, limit))
    {
      const double distance = (global.getPosition(t) - start_pt_).norm();
      if (distance < min_distance)
      {
        closest = t;
        min_distance = distance;
      }
      // When far from the reference, look for where the route re-enters the horizon.
      if (distance >= planning_horizen_ && min_distance < planning_horizen_) break;
    }
    global.last_progress_time_ = closest;
    if (min_distance >= planning_horizen_)
    {
      const Eigen::Vector3d rejoin = closest >= duration ? end_pt_ : global.getPosition(closest);
      const Eigen::Vector3d delta = rejoin - start_pt_;
      const double dist = delta.norm();
      local_target_pt_ = dist > planning_horizen_ ? start_pt_ + delta * (planning_horizen_ / dist) : rejoin;
      local_target_vel_.setZero();
      if (horizontal)
      {
        local_target_pt_.z() = altitude;
        if (!tracksWaypointsInOrder() && planner_manager_->grid_map_ &&
            planner_manager_->grid_map_->getInflateOccupancy(local_target_pt_) != 0)
          checkAndFixTarget(local_target_pt_);
      }
      return horizontal;
    }
    local_target_pt_ = t >= duration ? end_pt_ : global.getPosition(t);
    const auto &params = planner_manager_->pp_;
    const Eigen::Vector3d run_goal = limit >= duration ? end_pt_ : global.getPosition(limit);
    if ((run_goal - local_target_pt_).norm() < params.max_vel_ * params.max_vel_ / (2 * params.max_acc_))
      local_target_vel_.setZero();
    else
    {
      local_target_vel_ = global.getVelocity(t);
      const double speed = local_target_vel_.norm();
      // Leave velocity headroom below max_vel_ so obstacle detours do not
      // trigger time-reallocation refinement failures on every replan.
      const double target_speed_limit = 0.75 * params.max_vel_;
      if (speed > target_speed_limit)
        local_target_vel_ *= target_speed_limit / speed;
    }

    if (horizontal)
    {
      local_target_pt_.z() = altitude;
      local_target_vel_.z() = 0.0;
      if (!tracksWaypointsInOrder() && t < limit && planner_manager_->grid_map_ &&
          planner_manager_->grid_map_->getInflateOccupancy(local_target_pt_) != 0)
      {
        // An occupied lookahead point can still have a free lateral waypoint nearby.
        if (checkAndFixTarget(local_target_pt_)) local_target_vel_.setZero();
      }
    }
    return horizontal;
  }

} // namespace ego_planner
