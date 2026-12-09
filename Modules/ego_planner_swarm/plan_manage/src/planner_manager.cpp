// #include <fstream>
#include <plan_manage/planner_manager.h>
#include <thread>
#include <algorithm>
#include <cmath>
#include <limits>
#include "visualization_msgs/Marker.h" // zx-todo

namespace ego_planner
{

  // SECTION interfaces for setup and query

  EGOPlannerManager::EGOPlannerManager() {}

  EGOPlannerManager::~EGOPlannerManager() {}

  void EGOPlannerManager::initPlanModules(ros::NodeHandle &nh, PlanningVisualization::Ptr vis)
  {
    /* read algorithm parameters */
    // 最大速度
    nh.param("manager/max_vel", pp_.max_vel_, -1.0);
    // 最大加速度
    nh.param("manager/max_acc", pp_.max_acc_, -1.0);
    // 最大加加速度
    nh.param("manager/max_jerk", pp_.max_jerk_, -1.0);
    // 可行性参数
    nh.param("manager/feasibility_tolerance", pp_.feasibility_tolerance_, 0.0);
    // 控制点距离
    nh.param("manager/control_points_distance", pp_.ctrl_pt_dist, -1.0);
    // 规划范围
    nh.param("manager/planning_horizon", pp_.planning_horizen_, 5.0);
    // ？
    nh.param("manager/use_distinctive_trajs", pp_.use_distinctive_trajs, false);
    // 无人机ID
    nh.param("manager/drone_id", pp_.drone_id, 0);

    local_data_.traj_id_ = 0;
    grid_map_.reset(new GridMap);
    grid_map_->initMap(nh);

    // obj_predictor_.reset(new fast_planner::ObjPredictor(nh));
    // obj_predictor_->init();
    // obj_pub_ = nh.advertise<visualization_msgs::Marker>("/dynamic/obj_prdi", 10); // zx-todo

    bspline_optimizer_.reset(new BsplineOptimizer);
    bspline_optimizer_->setParam(nh);
    bspline_optimizer_->setEnvironment(grid_map_, obj_predictor_);
    bspline_optimizer_->a_star_.reset(new AStar);
    bspline_optimizer_->a_star_->initGridMap(grid_map_, Eigen::Vector3i(100, 100, 100));

    visualization_ = vis;
  }

  // !SECTION

  namespace
  {
    void setLevelAltitude(Eigen::MatrixXd &points, double interval, double altitude,
                          double start_z, double start_vz, double start_az)
    {
      // The first three cubic controls retain the incoming Z position, velocity and acceleration.
      const double dv = start_vz * interval;
      const double da = start_az * interval * interval;
      points.row(2).setConstant(altitude);
      points(2, 0) = start_z - dv + da / 3.0;
      points(2, 1) = start_z - da / 6.0;
      points(2, 2) = start_z + dv + da / 3.0;
    }
  }

  // SECTION rebond replanning

  bool EGOPlannerManager::reboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
                                        Eigen::Vector3d start_acc, Eigen::Vector3d local_target_pt,
                                        Eigen::Vector3d local_target_vel, bool flag_polyInit, bool flag_randomPolyTraj,
                                        bool horizontal, bool strict_waypoint, double min_altitude, double max_altitude)
  {
    static int count = 0;
    printf("\033[47;30m\n[uav %d replan %d]==============================================\033[0m\n", pp_.drone_id, count++);
    // cout.precision(3);
    // cout << "start: " << start_pt.transpose() << ", " << start_vel.transpose() << "\ngoal:" << local_target_pt.transpose() << ", " << local_target_vel.transpose()
    //      << endl;

    const double target_distance = (start_pt - local_target_pt).norm();
    if (target_distance < (strict_waypoint ? 1e-3 : 0.2))
    {
      cout << "Close to goal" << endl;
      continous_failures_count_++;
      return false;
    }

    if (local_target_pt.z() < min_altitude - 1e-6 || local_target_pt.z() > max_altitude + 1e-6)
    {
      ROS_WARN_THROTTLE(1.0, "Rejected target altitude %.2f outside [%.2f, %.2f].",
                        local_target_pt.z(), min_altitude, max_altitude);
      continous_failures_count_++;
      return false;
    }

    bspline_optimizer_->setLocalTargetPt(local_target_pt);
    bspline_optimizer_->setHorizontalPlanning(horizontal);
    bspline_optimizer_->setAltitudeBounds(min_altitude, max_altitude);

    ros::Time t_start = ros::Time::now();
    ros::Duration t_init, t_opt, t_refine;

    /*** STEP 1: INIT ***/
    double ts = target_distance > 0.1 ? pp_.ctrl_pt_dist / pp_.max_vel_ * 1.5 : pp_.ctrl_pt_dist / pp_.max_vel_ * 5; // pp_.ctrl_pt_dist / pp_.max_vel_ is too tense, and will surely exceed the acc/vel limits
    vector<Eigen::Vector3d> point_set, start_end_derivatives;
    static bool flag_first_call = true, flag_force_polynomial = false;
    bool flag_regenerate = false;
    do
    {
      point_set.clear();
      start_end_derivatives.clear();
      flag_regenerate = false;

      if (flag_first_call || flag_polyInit || flag_force_polynomial || target_distance < 0.2)
      {
        flag_first_call = false;
        flag_force_polynomial = false;

        PolynomialTraj gl_traj;

        double dist = (start_pt - local_target_pt).norm();
        double time = pow(pp_.max_vel_, 2) / pp_.max_acc_ > dist ? sqrt(dist / pp_.max_acc_) : (dist - pow(pp_.max_vel_, 2) / pp_.max_acc_) / pp_.max_vel_ + 2 * pp_.max_vel_ / pp_.max_acc_;

        if (!flag_randomPolyTraj || (start_pt - local_target_pt).head<2>().squaredNorm() < 1e-12)
        {
          gl_traj = PolynomialTraj::one_segment_traj_gen(start_pt, start_vel, start_acc, local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), time);
        }
        else
        {
          Eigen::Vector3d horizen_dir = ((start_pt - local_target_pt).cross(Eigen::Vector3d(0, 0, 1))).normalized();
          const double offset = dist * (-0.978 / (continous_failures_count_ + 0.989) + 0.989);
          Eigen::Vector3d random_inserted_pt = (start_pt + local_target_pt) / 2 +
              (static_cast<double>(rand()) / RAND_MAX - 0.5) * offset * horizen_dir * 0.8;
          if (!horizontal)
          {
            const Eigen::Vector3d vertical_dir = (start_pt - local_target_pt).cross(horizen_dir).normalized();
            random_inserted_pt += (static_cast<double>(rand()) / RAND_MAX - 0.5) * offset * vertical_dir * 0.4;
            if (std::isfinite(min_altitude)) random_inserted_pt.z() = std::max(random_inserted_pt.z(), min_altitude);
            if (std::isfinite(max_altitude)) random_inserted_pt.z() = std::min(random_inserted_pt.z(), max_altitude);
          }
          Eigen::MatrixXd pos(3, 3);
          pos.col(0) = start_pt;
          pos.col(1) = random_inserted_pt;
          pos.col(2) = local_target_pt;
          Eigen::VectorXd t(2);
          t(0) = t(1) = time / 2;
          gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, local_target_vel, start_acc, Eigen::Vector3d::Zero(), t);
        }

        double t;
        bool flag_too_far;
        ts *= 1.5; // ts will be divided by 1.5 in the next
        do
        {
          ts /= 1.5;
          if (strict_waypoint) ts = time / std::ceil(time / ts);
          const double sample_end = strict_waypoint ? time - 0.5 * ts : time;
          point_set.clear();
          flag_too_far = false;
          Eigen::Vector3d last_pt = gl_traj.evaluate(0);
          for (t = 0; t < sample_end; t += ts)
          {
            Eigen::Vector3d pt = gl_traj.evaluate(t);
            if ((last_pt - pt).norm() > pp_.ctrl_pt_dist * 1.5)
            {
              flag_too_far = true;
              break;
            }
            last_pt = pt;
            point_set.push_back(pt);
          }
          if (strict_waypoint && (local_target_pt - last_pt).norm() > pp_.ctrl_pt_dist * 1.5)
            flag_too_far = true;
        } while (flag_too_far || point_set.size() < 7); // To make sure the initial path has enough points.
        t -= ts;
        if (strict_waypoint)
        {
          point_set.push_back(local_target_pt);
          t = time;
        }
        start_end_derivatives.push_back(gl_traj.evaluateVel(0));
        start_end_derivatives.push_back(local_target_vel);
        start_end_derivatives.push_back(gl_traj.evaluateAcc(0));
        start_end_derivatives.push_back(gl_traj.evaluateAcc(t));
      }
      else // Initial path generated from previous trajectory.
      {

        double t;
        double t_cur = (ros::Time::now() - local_data_.start_time_).toSec();

        vector<double> pseudo_arc_length;
        vector<Eigen::Vector3d> segment_point;
        pseudo_arc_length.push_back(0.0);
        for (t = t_cur; t < local_data_.duration_ + 1e-3; t += ts)
        {
          segment_point.push_back(local_data_.position_traj_.evaluateDeBoorT(t));
          if (t > t_cur)
          {
            pseudo_arc_length.push_back((segment_point.back() - segment_point[segment_point.size() - 2]).norm() + pseudo_arc_length.back());
          }
        }
        if (segment_point.empty())
        {
          flag_force_polynomial = true;
          flag_regenerate = true;
          continue;
        }
        t -= ts;

        double poly_time = (local_data_.position_traj_.evaluateDeBoorT(t) - local_target_pt).norm() / pp_.max_vel_ * 2;
        if (poly_time > ts)
        {
          PolynomialTraj gl_traj = PolynomialTraj::one_segment_traj_gen(local_data_.position_traj_.evaluateDeBoorT(t),
                                                                        local_data_.velocity_traj_.evaluateDeBoorT(t),
                                                                        local_data_.acceleration_traj_.evaluateDeBoorT(t),
                                                                        local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), poly_time);

          for (t = ts; t < poly_time; t += ts)
          {
            segment_point.push_back(gl_traj.evaluate(t));
            pseudo_arc_length.push_back((segment_point.back() - segment_point[segment_point.size() - 2]).norm() + pseudo_arc_length.back());
          }
        }

        if (pseudo_arc_length.size() < 2 || pseudo_arc_length.back() <= 1e-6)
        {
          flag_force_polynomial = true;
          flag_regenerate = true;
          continue;
        }

        double sample_length = 0;
        double cps_dist = pp_.ctrl_pt_dist * 1.5; // cps_dist will be divided by 1.5 in the next
        size_t id = 0;
        do
        {
          cps_dist /= 1.5;
          point_set.clear();
          sample_length = 0;
          id = 0;
          while ((id <= pseudo_arc_length.size() - 2) && sample_length <= pseudo_arc_length.back())
          {
            if (sample_length >= pseudo_arc_length[id] && sample_length < pseudo_arc_length[id + 1])
            {
              point_set.push_back((sample_length - pseudo_arc_length[id]) / (pseudo_arc_length[id + 1] - pseudo_arc_length[id]) * segment_point[id + 1] +
                                  (pseudo_arc_length[id + 1] - sample_length) / (pseudo_arc_length[id + 1] - pseudo_arc_length[id]) * segment_point[id]);
              sample_length += cps_dist;
            }
            else
              id++;
          }
          point_set.push_back(local_target_pt);
        } while (point_set.size() < 7); // If the start point is very close to end point, this will help

        start_end_derivatives.push_back(local_data_.velocity_traj_.evaluateDeBoorT(t_cur));
        start_end_derivatives.push_back(local_target_vel);
        start_end_derivatives.push_back(local_data_.acceleration_traj_.evaluateDeBoorT(t_cur));
        start_end_derivatives.push_back(Eigen::Vector3d::Zero());

        if (point_set.size() > pp_.planning_horizen_ / pp_.ctrl_pt_dist * 3) // The initial path is unnormally too long!
        {
          flag_force_polynomial = true;
          flag_regenerate = true;
        }
      }
    } while (flag_regenerate);

    Eigen::MatrixXd ctrl_pts, ctrl_pts_temp;
    if (horizontal)
    {
      start_end_derivatives[0].z() = start_vel.z();
      start_end_derivatives[1].z() = 0.0;
      start_end_derivatives[2].z() = start_acc.z();
      start_end_derivatives[3].z() = 0.0;
    }
    UniformBspline::parameterizeToBspline(ts, point_set, start_end_derivatives, ctrl_pts);
    if (horizontal)
      setLevelAltitude(ctrl_pts, ts, local_target_pt.z(), start_pt.z(), start_vel.z(), start_acc.z());

    vector<std::pair<int, int>> segments;
    segments = bspline_optimizer_->initControlPoints(ctrl_pts, true);

    t_init = ros::Time::now() - t_start;
    t_start = ros::Time::now();

    /*** STEP 2: OPTIMIZE ***/
    {
      std::lock_guard<std::mutex> lock(swarm_traj_mutex_);
      bspline_optimizer_->setSwarmTrajsSnapshot(swarm_trajs_buf_);
    }

    bool flag_step_1_success = false;
    vector<vector<Eigen::Vector3d>> vis_trajs;

    if (pp_.use_distinctive_trajs)
    {
      // cout << "enter" << endl;
      std::vector<ControlPoints> trajs = bspline_optimizer_->distinctiveTrajs(segments);
      cout << "\033[1;33m"
           << "multi-trajs=" << trajs.size() << "\033[1;0m" << endl;

      double final_cost, min_cost = std::numeric_limits<double>::infinity();
      for (int i = trajs.size() - 1; i >= 0; i--)
      {
        if (bspline_optimizer_->BsplineOptimizeTrajRebound(ctrl_pts_temp, final_cost, trajs[i], ts))
        {

          cout << "traj " << trajs.size() - i << " success." << endl;

          flag_step_1_success = true;
          if (final_cost < min_cost)
          {
            min_cost = final_cost;
            ctrl_pts = ctrl_pts_temp;
          }

          // visualization
          point_set.clear();
          for (int j = 0; j < ctrl_pts_temp.cols(); j++)
          {
            point_set.push_back(ctrl_pts_temp.col(j));
          }
          vis_trajs.push_back(point_set);
        }
        else
        {
          cout << "traj " << trajs.size() - i << " failed." << endl;
        }
      }

      t_opt = ros::Time::now() - t_start;

      visualization_->displayMultiInitPathList(vis_trajs, 0.2); // This visuallization will take up several milliseconds.
    }
    else
    {
      flag_step_1_success = bspline_optimizer_->BsplineOptimizeTrajRebound(ctrl_pts, ts);
      t_opt = ros::Time::now() - t_start;
      //static int vis_id = 0;
      visualization_->displayInitPathList(point_set, 0.2, 0);
    }

    cout << "plan_success=" << flag_step_1_success << endl;
    if (!flag_step_1_success)
    {
      visualization_->displayOptimalList(ctrl_pts, 0);
      continous_failures_count_++;
      return false;
    }

    t_start = ros::Time::now();

    UniformBspline pos = UniformBspline(ctrl_pts, 3, ts);
    pos.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);

    /*** STEP 3: REFINE(RE-ALLOCATE TIME) IF NECESSARY ***/
    double ratio;
    bool flag_step_2_success = true;
    if (!pos.checkFeasibility(ratio, false))
    {
      cout << "Need to reallocate time." << endl;

      Eigen::MatrixXd optimal_control_points;
      flag_step_2_success = refineTrajAlgo(pos, start_end_derivatives, ratio, ts, optimal_control_points,
                                          horizontal, local_target_pt.z());
      if (flag_step_2_success)
        pos = UniformBspline(optimal_control_points, 3, ts);
    }

    if (!flag_step_2_success)
    {
      printf("\033[34mThis refined trajectory hits obstacles. It doesn't matter if appeares occasionally. But if continously appearing, Increase parameter \"lambda_fitness\".\n\033[0m");
      continous_failures_count_++;
      return false;
    }

    if (strict_waypoint)
    {
      const Eigen::Vector3d endpoint = pos.evaluateDeBoorT(pos.getTimeSum());
      if (grid_map_->getInflateOccupancy(endpoint) != 0)
      {
        ROS_WARN_THROTTLE(1.0, "Sampled spline endpoint [%f, %f, %f] is in inflated occupancy.",
                          endpoint.x(), endpoint.y(), endpoint.z());
        continous_failures_count_++;
        return false;
      }
    }

    if (std::isfinite(min_altitude) || std::isfinite(max_altitude))
    {
      constexpr double kLowerMargin = 0.05;
      constexpr double kUpperMargin = 1e-3;
      const Eigen::MatrixXd ctrl = pos.getControlPoint();
      if (ctrl.cols() > 3)
      {
        const auto tail_heights = ctrl.row(2).tail(ctrl.cols() - 3);
        if (tail_heights.minCoeff() < min_altitude - kLowerMargin ||
            tail_heights.maxCoeff() > max_altitude + kUpperMargin)
        {
          ROS_WARN_THROTTLE(1.0, "Rejected spline outside the allowed altitude range [%.2f, %.2f] (ctrl z in [%.2f, %.2f]).",
                            min_altitude, max_altitude, tail_heights.minCoeff(), tail_heights.maxCoeff());
          continous_failures_count_++;
          return false;
        }
      }
      const double duration = pos.getTimeSum();
      const double step = std::min(0.02, grid_map_->getResolution() / std::max(0.5, 2.0 * pp_.max_vel_));
      for (double t = 0.0; ; t += step)
      {
        const double z = pos.evaluateDeBoorT(std::min(t, duration)).z();
        if (z < min_altitude - kLowerMargin || z > max_altitude + kUpperMargin)
        {
          ROS_WARN_THROTTLE(1.0, "Rejected spline outside the allowed altitude range [%.2f, %.2f] (sample z=%.2f).",
                            min_altitude, max_altitude, z);
          continous_failures_count_++;
          return false;
        }
        if (t >= duration) break;
      }
    }

    t_refine = ros::Time::now() - t_start;

    // save planned results
    updateTrajInfo(pos, ros::Time::now());

    static double sum_time = 0;
    static int count_success = 0;
    sum_time += (t_init + t_opt + t_refine).toSec();
    count_success++;
    cout << "total time:\033[42m" << (t_init + t_opt + t_refine).toSec() << "\033[0m,optimize:" << (t_init + t_opt).toSec() << ",refine:" << t_refine.toSec() << ",avg_time=" << sum_time / count_success << endl;

    // success. YoY
    continous_failures_count_ = 0;
    return true;
  }

  bool EGOPlannerManager::EmergencyStop(Eigen::Vector3d stop_pos)
  {
    Eigen::MatrixXd control_points(3, 6);
    for (int i = 0; i < 6; i++)
    {
      control_points.col(i) = stop_pos;
    }

    updateTrajInfo(UniformBspline(control_points, 3, 1.0), ros::Time::now());

    return true;
  }

  bool EGOPlannerManager::checkCollision(int drone_id)
  {
    if (local_data_.start_time_.toSec() < 1e9) // It means my first planning has not started
      return false;

    SwarmTrajData swarm_trajs_snapshot;
    {
      std::lock_guard<std::mutex> lock(swarm_traj_mutex_);
      swarm_trajs_snapshot = swarm_trajs_buf_;
    }

    double my_traj_start_time = local_data_.start_time_.toSec();
    double other_traj_start_time = swarm_trajs_snapshot[drone_id].start_time_.toSec();

    double t_start = max(my_traj_start_time, other_traj_start_time);
    double t_end = min(my_traj_start_time + local_data_.duration_ * 2 / 3, other_traj_start_time + swarm_trajs_snapshot[drone_id].duration_);

    for (double t = t_start; t < t_end; t += 0.03)
    {
      if ((local_data_.position_traj_.evaluateDeBoorT(t - my_traj_start_time) - swarm_trajs_snapshot[drone_id].position_traj_.evaluateDeBoorT(t - other_traj_start_time)).norm() < bspline_optimizer_->getSwarmClearance())
      {
        return true;
      }
    }

    return false;
  }

  bool EGOPlannerManager::planGlobalTrajWaypoints(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                                  const std::vector<Eigen::Vector3d> &waypoints, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc,
                                                  bool separate_level_start)
  {

    if (waypoints.empty() || !std::isfinite(pp_.max_vel_) || pp_.max_vel_ <= 0.) return false;
    const bool split = separate_level_start && waypoints.size() > 1 &&
      std::all_of(waypoints.begin(), waypoints.end(), [&](const Eigen::Vector3d &p) {
        return std::abs(p.z()-waypoints.front().z()) < 1e-6;
      });
    const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
    Eigen::Vector3d initial_vel = split ? zero : start_vel;
    Eigen::Vector3d initial_acc = split ? zero : start_acc;
    if (!split && std::all_of(waypoints.begin(), waypoints.end(), [&](const Eigen::Vector3d &p) {
          return std::abs(p.z() - start_pos.z()) < 1e-6;
        }))
    {
      initial_vel.z() = 0.0;
      initial_acc.z() = 0.0;
    }

    vector<Eigen::Vector3d> points;
    if (!split && (start_pos - waypoints.front()).squaredNorm() > 1e-12)
      points.push_back(start_pos);

    for (const auto &waypoint : waypoints)
      if (points.empty() || (points.back() - waypoint).squaredNorm() > 1e-12)
        points.push_back(waypoint);
    if (points.size() < 2) return false;

    double total_len = 0;
    if (!split) total_len += (start_pos - waypoints[0]).norm();
    for (size_t i = 0; i < waypoints.size() - 1; i++)
    {
      total_len += (waypoints[i + 1] - waypoints[i]).norm();
    }

    // insert intermediate points if too far
    vector<Eigen::Vector3d> inter_points;
    double dist_thresh = max(total_len / 8, 4.0);

    for (size_t i = 0; i < points.size() - 1; ++i)
    {
      inter_points.push_back(points.at(i));
      double dist = (points.at(i + 1) - points.at(i)).norm();

      if (dist > dist_thresh)
      {
        int id_num = floor(dist / dist_thresh) + 1;

        for (int j = 1; j < id_num; ++j)
        {
          Eigen::Vector3d inter_pt =
              points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
          inter_points.push_back(inter_pt);
        }
      }
    }

    inter_points.push_back(points.back());

    // for ( int i=0; i<inter_points.size(); i++ )
    // {
    //   cout << inter_points[i].transpose() << endl;
    // }

    // write position matrix
    int pt_num = inter_points.size();
    Eigen::MatrixXd pos(3, pt_num);
    for (int i = 0; i < pt_num; ++i)
      pos.col(i) = inter_points[i];

    Eigen::VectorXd time(pt_num - 1);
    for (int i = 0; i < pt_num - 1; ++i)
    {
      time(i) = (pos.col(i + 1) - pos.col(i)).norm() / (pp_.max_vel_);
    }

    time(0) *= 2.0;
    time(time.rows() - 1) *= 2.0;

    PolynomialTraj gl_traj;
    if (pos.cols() >= 3)
      gl_traj = PolynomialTraj::minSnapTraj(pos, initial_vel, end_vel, initial_acc, end_acc, time);
    else if (pos.cols() == 2)
      gl_traj = PolynomialTraj::one_segment_traj_gen(pos.col(0), initial_vel, initial_acc, pos.col(1), end_vel, end_acc, time(0));
    else
      return false;

    if (!split)
    {
      // A coupled minimum-snap fit can bend a same-height leg in Z when an
      // adjacent leg climbs or descends. Keep XY and join the Z legs at rest.
      bool has_level = false, has_altitude_change = false;
      for (int i = 0; i + 1 < pt_num; ++i)
      {
        const bool level = std::abs(pos(2, i + 1) - pos(2, i)) < 1e-6;
        has_level |= level;
        has_altitude_change |= !level;
      }
      if (has_level && has_altitude_change)
      {
        PolynomialTraj joined;
        const auto x = gl_traj.getCoef(0), y = gl_traj.getCoef(1);
        for (int i = 0; i + 1 < pt_num; ++i)
        {
          const bool level = std::abs(pos(2, i + 1) - pos(2, i)) < 1e-6;
          const auto z_segment = PolynomialTraj::one_segment_traj_gen(
              pos.col(i), i == 0 && !level ? initial_vel : zero, i == 0 && !level ? initial_acc : zero,
              pos.col(i + 1), i == pt_num - 2 && !level ? end_vel : zero,
              i == pt_num - 2 && !level ? end_acc : zero, time(i));
          joined.addSegment(x[i], y[i], z_segment.getCoef(2).front(), time(i));
        }
        gl_traj = joined;
      }
    }

    if (split)
    {
      // Stop at the first grid point so climb derivatives cannot bend the level cruise.
      const double approach_time = std::max(1., 2.*(waypoints.front()-start_pos).norm()/pp_.max_vel_);
      PolynomialTraj joined = PolynomialTraj::one_segment_traj_gen(
        start_pos, start_vel, start_acc, waypoints.front(), zero, zero, approach_time);
      const auto times = gl_traj.getTimes();
      const auto x = gl_traj.getCoef(0), y = gl_traj.getCoef(1), z = gl_traj.getCoef(2);
      for (size_t i=0; i<times.size(); ++i) joined.addSegment(x[i],y[i],z[i],times[i]);
      gl_traj = joined;
    }

    auto time_now = ros::Time::now();
    global_data_.setGlobalTraj(gl_traj, time_now);

    return true;
  }

  bool EGOPlannerManager::planGlobalTraj(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                         const Eigen::Vector3d &end_pos, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc)
  {

    if ((end_pos - start_pos).squaredNorm() <= 1e-12) return false;

    // generate global reference trajectory
    vector<Eigen::Vector3d> points;
    points.push_back(start_pos);
    points.push_back(end_pos);

    // insert intermediate points if too far
    vector<Eigen::Vector3d> inter_points;
    const double dist_thresh = 4.0;

    for (size_t i = 0; i < points.size() - 1; ++i)
    {
      inter_points.push_back(points.at(i));
      double dist = (points.at(i + 1) - points.at(i)).norm();

      if (dist > dist_thresh)
      {
        int id_num = floor(dist / dist_thresh) + 1;

        for (int j = 1; j < id_num; ++j)
        {
          Eigen::Vector3d inter_pt =
              points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
          inter_points.push_back(inter_pt);
        }
      }
    }

    inter_points.push_back(points.back());

    // write position matrix
    int pt_num = inter_points.size();
    Eigen::MatrixXd pos(3, pt_num);
    for (int i = 0; i < pt_num; ++i)
      pos.col(i) = inter_points[i];

    Eigen::Vector3d zero(0, 0, 0);
    Eigen::VectorXd time(pt_num - 1);
    for (int i = 0; i < pt_num - 1; ++i)
    {
      time(i) = (pos.col(i + 1) - pos.col(i)).norm() / (pp_.max_vel_);
    }

    time(0) *= 2.0;
    time(time.rows() - 1) *= 2.0;

    const bool level = std::abs(start_pos.z() - end_pos.z()) < 1e-6;
    Eigen::Vector3d reference_vel = start_vel, reference_acc = start_acc;
    if (level)
    {
      reference_vel.z() = 0.0;
      reference_acc.z() = 0.0;
    }
    PolynomialTraj gl_traj;
    if (pos.cols() >= 3)
      gl_traj = PolynomialTraj::minSnapTraj(pos, reference_vel, end_vel, reference_acc, end_acc, time);
    else if (pos.cols() == 2)
      gl_traj = PolynomialTraj::one_segment_traj_gen(start_pos, reference_vel, reference_acc, end_pos, end_vel, end_acc, time(0));
    else
      return false;

    auto time_now = ros::Time::now();
    global_data_.setGlobalTraj(gl_traj, time_now);

    return true;
  }

  bool EGOPlannerManager::refineTrajAlgo(UniformBspline &traj, vector<Eigen::Vector3d> &start_end_derivative, double ratio, double &ts,
                                         Eigen::MatrixXd &optimal_control_points, bool horizontal, double altitude)
  {
    double t_inc;
    const double start_z = traj.evaluateDeBoorT(0.0).z();

    Eigen::MatrixXd ctrl_pts; // = traj.getControlPoint()

    // std::cout << "ratio: " << ratio << std::endl;
    reparamBspline(traj, start_end_derivative, ratio, ctrl_pts, ts, t_inc);
    if (horizontal)
      setLevelAltitude(ctrl_pts, ts, altitude, start_z, start_end_derivative[0].z(), start_end_derivative[2].z());

    traj = UniformBspline(ctrl_pts, 3, ts);

    double t_step = traj.getTimeSum() / (ctrl_pts.cols() - 3);
    bspline_optimizer_->ref_pts_.clear();
    for (double t = 0; t < traj.getTimeSum() + 1e-4; t += t_step)
      bspline_optimizer_->ref_pts_.push_back(traj.evaluateDeBoorT(t));

    bool success = bspline_optimizer_->BsplineOptimizeTrajRefine(ctrl_pts, ts, optimal_control_points);

    return success;
  }

  void EGOPlannerManager::updateTrajInfo(const UniformBspline &position_traj, const ros::Time time_now)
  {
    local_data_.start_time_ = time_now;
    local_data_.position_traj_ = position_traj;
    local_data_.velocity_traj_ = local_data_.position_traj_.getDerivative();
    local_data_.acceleration_traj_ = local_data_.velocity_traj_.getDerivative();
    local_data_.start_pos_ = local_data_.position_traj_.evaluateDeBoorT(0.0);
    local_data_.duration_ = local_data_.position_traj_.getTimeSum();
    local_data_.traj_id_ += 1;
  }

  void EGOPlannerManager::reparamBspline(UniformBspline &bspline, vector<Eigen::Vector3d> &start_end_derivative, double ratio,
                                         Eigen::MatrixXd &ctrl_pts, double &dt, double &time_inc)
  {
    double time_origin = bspline.getTimeSum();
    int seg_num = bspline.getControlPoint().cols() - 3;
    // double length = bspline.getLength(0.1);
    // int seg_num = ceil(length / pp_.ctrl_pt_dist);

    bspline.lengthenTime(ratio);
    double duration = bspline.getTimeSum();
    dt = duration / double(seg_num);
    time_inc = duration - time_origin;

    vector<Eigen::Vector3d> point_set;
    for (double time = 0.0; time <= duration + 1e-4; time += dt)
    {
      point_set.push_back(bspline.evaluateDeBoorT(time));
    }
    UniformBspline::parameterizeToBspline(dt, point_set, start_end_derivative, ctrl_pts);
  }

} // namespace ego_planner
