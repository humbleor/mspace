#ifndef _REBO_REPLAN_FSM_H_
#define _REBO_REPLAN_FSM_H_

#include <Eigen/Eigen>
#include <algorithm>
#include <iostream>
#include <nav_msgs/Path.h>
#include <sensor_msgs/Imu.h>
#include <ros/ros.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Header.h>
#include <vector>
#include <visualization_msgs/Marker.h>

#include <boost/thread/mutex.hpp>
#include <bspline_opt/bspline_optimizer.h>
#include <plan_env/grid_map.h>
#include <traj_utils/Bspline.h>
#include <traj_utils/MultiBsplines.h>
#include <geometry_msgs/PoseStamped.h>
#include <traj_utils/DataDisp.h>
#include <plan_manage/planner_manager.h>
#include <traj_utils/planning_visualization.h>
#include <traj_utils/GetCurrentTrajectory.h>

using std::vector;

namespace ego_planner
{

  class EGOReplanFSM
  {

  private:
    /* ---------- flag ---------- */
    enum FSM_EXEC_STATE
    {
      INIT,
      WAIT_TARGET,
      GEN_NEW_TRAJ,
      REPLAN_TRAJ,
      EXEC_TRAJ,
      EMERGENCY_STOP,
      SEQUENTIAL_START
    };
    enum TARGET_TYPE
    {
      MANUAL_TARGET = 1,
      PRESET_TARGET = 2,
      GENERATE_TARGET = 3,
      REFENCE_PATH = 4
    };

    /* planning utils */
    EGOPlannerManager::Ptr planner_manager_;
    PlanningVisualization::Ptr visualization_;
    traj_utils::DataDisp data_disp_;
    traj_utils::MultiBsplines multi_bspline_msgs_buf_;

    /* parameters */
    int target_type_ = MANUAL_TARGET; // 1 mannual select, 2 hard code
    double no_replan_thresh_, replan_thresh_;
    double waypoints_[300][3];
    int waypoint_num_, wp_id_;
    int numSpiralSegments_, waypointDistriFlag_;
    double box_min_x, box_min_y, box_min_z, box_max_x, box_max_y, box_max_z;
    double stepXY_, stepX_, stepY_, stepZ_, coordinate_X_, coordinate_Y_;
    double radius_R_, minZ_rotate_, maxZ_rotate_, stepZ_rotate_;
    int grid_direction_; // 0 = Y轴推进+X轴折返, 1 = X轴推进+Y轴折返
    double planning_horizen_, planning_horizen_time_;
    double emergency_time_;
    bool flag_realworld_experiment_;
    bool odom_twist_in_body_ = false;
    void updateGridApproach();
    bool level_grid_approach_ = false; // Complete the initial approach before looking into cruise.
    bool strict_waypoint_tracking_ = false; // Confirm each mission point from odometry.
    bool enable_fail_safe_;
    bool bridge_mode_ = false;
    bool bridge_goal_completed_ = false;
    double bridge_clock_bound_ = 0.1;
    bool mission_gate_ = false, mission_active_ = false, mission_initialized_ = false;
    ros::Time odom_stamp_, mission_start_time_, mission_stop_time_;
    ros::Subscriber mission_start_sub_, mission_stop_sub_;
    ros::Publisher mission_ready_pub_;
    void missionStartCallback(const geometry_msgs::PoseStampedConstPtr &msg);
    void missionStopCallback(const std_msgs::HeaderConstPtr &msg);

    /* planning data */
    bool have_trigger_, have_target_, have_odom_, have_new_target_, have_recv_pre_agent_;
    FSM_EXEC_STATE exec_state_;
    int continously_called_times_{0};

    Eigen::Vector3d odom_pos_, odom_vel_, odom_acc_; // odometry state
    Eigen::Quaterniond odom_orient_;

    Eigen::Vector3d init_pt_, start_pt_, start_vel_, start_acc_, start_yaw_; // start state
    Eigen::Vector3d end_pt_, end_vel_;                                       // goal state
    Eigen::Vector3d local_target_pt_, local_target_vel_;                     // local target state
    std::vector<Eigen::Vector3d> wps_;
    int current_wp_;

    bool flag_escape_emergency_ = false;
    bool executing_horizontal_ = false;
    int waypoint_replan_failures_ = 0;
    bool waypoint_replan_holding_ = false;
    bool scan_segment_tracking_ = false;
    Eigen::Vector3d scan_entry_ = Eigen::Vector3d::Zero();
    bool scanSectionReached(const Eigen::Vector3d& pos, double inset = 0.0) const;
    Eigen::Vector3d scanTarget() const;
    double max_avoidance_altitude_ = 4.0;
    ros::Time waypoint_retry_after_;
    ros::Time last_wp_reloc_time_;

    /* ROS utils */
    ros::NodeHandle node_;
    ros::Timer exec_timer_, safety_timer_;
    ros::Subscriber bridge_request_sub_;
    ros::ServiceServer current_trajectory_service_;
    ros::Timer bridge_trajectory_timer_;
    ros::WallTimer neighbor_trajectory_timer_;
    ros::Publisher neighbor_trajectory_pub_;
    ros::Subscriber waypoint_sub_, odom_sub_, swarm_trajs_sub_, broadcast_bspline_sub_, trigger_sub_;
    ros::Publisher replan_pub_, new_pub_, bspline_pub_, data_disp_pub_, swarm_trajs_pub_, broadcast_bspline_pub_;

    /* helper functions */
    bool callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj); // front-end and back-end method
    bool callEmergencyStop(Eigen::Vector3d stop_pos);                          // front-end and back-end method
    bool planFromGlobalTraj(const int trial_times = 1);
    bool planFromCurrentTraj(const int trial_times = 1);

    /* return value: std::pair< Times of the same state be continuously called, current continuously called state > */
    void changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call);
    std::pair<int, EGOReplanFSM::FSM_EXEC_STATE> timesOfConsecutiveStateCalls();
    void printFSMExecState();

    void readGivenWps();
    void planNextWaypoint(const Eigen::Vector3d next_wp);
    bool setWaypointReference(const Eigen::Vector3d &goal);
    bool tracksWaypointsInOrder() const;
    bool hasFreshWaypointOdometry() const;
    bool advanceMissionWaypoint();
    bool getLocalTarget();
    bool usesWaypointAltitudePolicy() const;
    bool planLevelWaypoint(bool use_poly_init, bool random_poly, bool &used_horizontal);
    bool hasObstacleBetween(const Eigen::Vector3d &start, const Eigen::Vector3d &goal) const;
    bool checkAndFixTarget(Eigen::Vector3d &target, double max_shift = 2.0);
    void generateWps();
    Eigen::Vector4d getColorByDroneId();
    // 水平方向遍历
    int generateGridWaypoints(double minX, double maxX, double minY, double maxY, double minZ, double maxZ, double stepX, double stepY,double stepZ);
    // 垂直方向遍历
    int generateSinWaypoints(double minX, double maxX, double minY, double maxY, double minZ, double maxZ, double stepXY);
    // 螺旋式上升
    // X,Y是单木的水平坐标，R是环绕飞行的半径，numSpiralSegments_是一个水平圆周上分布几个点，stepZ是绕飞的垂直步长
    int  generateSpiralWaypoints(double X, double Y, double R, int number, double minZ, double maxZ, double stepZ);

    /* ROS functions */
    bool predecessorsReady(const ros::Time &now) const;
    void execFSMCallback(const ros::TimerEvent &e);
    void checkCollisionCallback(const ros::TimerEvent &e);
    void waypointCallback(const geometry_msgs::PoseStampedPtr &msg);
    void triggerCallback(const geometry_msgs::PoseStampedPtr &msg);
    void odometryCallback(const nav_msgs::OdometryConstPtr &msg);
    void swarmTrajsCallback(const traj_utils::MultiBsplinesPtr &msg);
    void BroadcastBsplineCallback(const traj_utils::BsplinePtr &msg);

    bool checkCollision();
    void publishSwarmTrajs(bool startup_pub, bool broadcast = true);
    void bridgeRequestCallback(const std_msgs::EmptyConstPtr &msg);
    traj_utils::Bspline makeLocalSpline();
    bool getCurrentTrajectory(traj_utils::GetCurrentTrajectory::Request &,
                              traj_utils::GetCurrentTrajectory::Response &response);
    bool currentTrajectory(traj_utils::Bspline &trajectory);
    bool bridgeBroadcastTrajectory(traj_utils::Bspline &trajectory);
    void bridgeTrajectoryTick(const ros::TimerEvent &);
    void publishNeighborTrajectories(const ros::WallTimerEvent &);

  public:
    EGOReplanFSM(/* args */)
    {
    }
    ~EGOReplanFSM()
    {
    }

    void init(ros::NodeHandle &nh);

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

} // namespace ego_planner

#endif
