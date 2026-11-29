
#include <plan_manage/ego_replan_fsm.h>
#include <boost/property_tree/json_parser.hpp>
#include <sstream>
#include <std_msgs/Bool.h>

namespace ego_planner
{
  constexpr double kCloudAge = 0.35;
  constexpr double kPoseAge = 0.5;

  bool freshStamp(const ros::Time& now, const ros::Time& stamp, double max_age)
  {
    return !stamp.isZero() && stamp <= now && (now - stamp).toSec() <= max_age;
  }

  void EGOReplanFSM::init(ros::NodeHandle &nh)
  {
    current_wp_ = 0;
    exec_state_ = FSM_EXEC_STATE::INIT;
    have_target_ = false;
    have_odom_ = false;
    have_new_target_ = false;
    trigger_ = false;
    flag_escape_emergency_ = false;

    /*  fsm param  */
    nh.param("fsm/flight_type", target_type_, -1);
    nh.param("fsm/thresh_replan", replan_thresh_, -1.0);
    nh.param("fsm/thresh_no_replan", no_replan_thresh_, -1.0);
    nh.param("fsm/planning_horizon", planning_horizen_, -1.0);
    nh.param("fsm/planning_horizen_time", planning_horizen_time_, -1.0);
    nh.param("fsm/emergency_time_", emergency_time_, 1.0);
    nh.param("fsm/require_fresh_inputs", require_fresh_inputs_, false);
    bool trace_timing = false;
    nh.param("fsm/trace_timing", trace_timing, false);
    if (trace_timing)
      timing_pub_ = nh.advertise<std_msgs::String>("timing", 20);

    nh.param("fsm/waypoint_num", waypoint_num_, -1);
    for (int i = 0; i < waypoint_num_; i++)
    {
      nh.param("fsm/waypoint" + to_string(i) + "_x", waypoints_[i][0], -1.0);
      nh.param("fsm/waypoint" + to_string(i) + "_y", waypoints_[i][1], -1.0);
      nh.param("fsm/waypoint" + to_string(i) + "_z", waypoints_[i][2], -1.0);
    }

    /* initialize main modules */
    visualization_.reset(new PlanningVisualization(nh));
    planner_manager_.reset(new EGOPlannerManager);
    planner_manager_->initPlanModules(nh, visualization_);

    /* callback */
    exec_timer_ = nh.createTimer(ros::Duration(0.01), &EGOReplanFSM::execFSMCallback, this);
    safety_timer_ = nh.createTimer(ros::Duration(0.05), &EGOReplanFSM::checkCollisionCallback, this);

    odom_sub_ = nh.subscribe("/odom_world", 1, &EGOReplanFSM::odometryCallback, this);
    if (require_fresh_inputs_)
    {
      cloud_sub_ = nh.subscribe("/grid_map/cloud", 1, &EGOReplanFSM::cloudCallback, this);
      start_occupied_pub_ = nh.advertise<std_msgs::Bool>("start_occupied", 1, true);
      std::string status_topic;
      nh.getParam("fsm/localization_status_topic", status_topic);
      track_reference_ = !status_topic.empty();
      if (track_reference_)
      {
        planner_manager_->grid_map_->useSessionPointCloud();
        localization_sub_ = nh.subscribe(status_topic, 20, &EGOReplanFSM::localizationCallback, this);
        route_rejection_sub_ = nh.subscribe("route_rejected", 4, &EGOReplanFSM::routeRejectedCallback, this);
      }
    }

    bspline_pub_ = nh.advertise<ego_planner::Bspline>("/planning/bspline", 10);
    data_disp_pub_ = nh.advertise<ego_planner::DataDisp>("/planning/data_display", 100);

    if (target_type_ == TARGET_TYPE::MANUAL_TARGET)
      waypoint_sub_ = nh.subscribe("/waypoint_generator/waypoints", 1, &EGOReplanFSM::waypointCallback, this);
    else if (target_type_ == TARGET_TYPE::PRESET_TARGET)
    {
      ros::Duration(1.0).sleep();
      while (ros::ok() && !have_odom_)
        ros::spinOnce();
      planGlobalTrajbyGivenWps();
    }
    else
      cout << "Wrong target_type_ value! target_type_=" << target_type_ << endl;
  }

  void EGOReplanFSM::planGlobalTrajbyGivenWps()
  {
    std::vector<Eigen::Vector3d> wps(waypoint_num_);
    for (int i = 0; i < waypoint_num_; i++)
    {
      wps[i](0) = waypoints_[i][0];
      wps[i](1) = waypoints_[i][1];
      wps[i](2) = waypoints_[i][2];

      end_pt_ = wps.back();
    }
    bool success = planner_manager_->planGlobalTrajWaypoints(odom_pos_, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), wps, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

    for (size_t i = 0; i < (size_t)waypoint_num_; i++)
    {
      visualization_->displayGoalPoint(wps[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
      ros::Duration(0.001).sleep();
    }

    if (success)
    {

      /*** display ***/
      constexpr double step_size_t = 0.1;
      int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
      std::vector<Eigen::Vector3d> gloabl_traj(i_end);
      for (int i = 0; i < i_end; i++)
      {
        gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
      }

      end_vel_.setZero();
      have_target_ = true;
      have_new_target_ = true;

      /*** FSM ***/
      // if (exec_state_ == WAIT_TARGET)
      changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
      // else if (exec_state_ == EXEC_TRAJ)
      //   changeFSMExecState(REPLAN_TRAJ, "TRIG");

      // visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(1, 0, 0, 1), 0.3, 0);
      ros::Duration(0.001).sleep();
      visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
      ros::Duration(0.001).sleep();
    }
    else
    {
      ROS_ERROR("Unable to generate global trajectory!");
    }
  }

  void EGOReplanFSM::waypointCallback(const nav_msgs::PathConstPtr &msg)
  {
    if (msg->poses.empty())
      return;
    const ros::Time now = ros::Time::now();
    if (track_reference_ && (reference_stamp_.isZero() || reference_closed_ || msg->header.frame_id != "global" ||
                             msg->header.stamp < reference_stamp_ || msg->header.stamp <= last_goal_stamp_ || msg->header.stamp > now))
      return;
    const auto& target = msg->poses[0].pose.position;
    if (target.z < -0.1)
      return;
    // 融合台架收到新目标时，用当前有效里程计高度固定目标高度。
    // 后续重规划继续使用已保存的目标，避免重规划时反复抬高或降低目标。
    if (track_reference_ && !poseReady(now))
    {
      ROS_WARN_THROTTLE(1.0, "Fusion goal ignored: waiting for valid localization");
      return;
    }
    const Eigen::Vector3d goal(target.x, target.y, track_reference_ ? odom_pos_.z() : 1.0);
    if (!goal.allFinite() || (require_fresh_inputs_ && !planner_manager_->grid_map_->isInMap(goal)))
    {
      ROS_WARN("Planning goal is invalid or outside the map");
      return;
    }

    if (track_reference_)
    {
      // 只记目标坐标。遇阻或数据过期绝不执行旧轨迹，待当前会话条件恢复再用实测起点求解。
      withdrawRoute(now);
      last_goal_stamp_ = msg->header.stamp;
      end_pt_ = goal;
      pending_goal_ = true;
      last_plan_cloud_ = ros::Time();
      return;
    }
    if (inputsReady())
      planToGoal(goal);
  }

  void EGOReplanFSM::planToGoal(const Eigen::Vector3d& goal)
  {
    // 首次收目标和点云恢复走同一条 EGO 全局规划链，起点取最新实测位置和速度。
    bool success = planner_manager_->planGlobalTraj(odom_pos_, odom_vel_, Eigen::Vector3d::Zero(), goal, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

    visualization_->displayGoalPoint(goal, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, 0);

    if (success)
    {
      trigger_ = true;
      init_pt_ = odom_pos_;
      end_pt_ = goal;

      /*** display ***/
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

      /*** FSM ***/
      if (exec_state_ == WAIT_TARGET)
        changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
      else if (exec_state_ == EXEC_TRAJ)
        changeFSMExecState(REPLAN_TRAJ, "TRIG");

      // visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(1, 0, 0, 1), 0.3, 0);
      visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    }
    else
    {
      ROS_ERROR("Unable to generate global trajectory!");
    }
  }

  void EGOReplanFSM::odometryCallback(const nav_msgs::OdometryConstPtr &msg)
  {
    if (track_reference_)
    {
      const auto& stamp = msg->header.stamp;
      if (reference_closed_ || reference_stamp_.isZero() || msg->header.frame_id != "global" ||
          stamp < reference_stamp_ || stamp <= odom_stamp_ || !freshStamp(ros::Time::now(), stamp, kPoseAge))
        return;
      planner_manager_->grid_map_->odomCallback(msg);
    }
    odom_pos_(0) = msg->pose.pose.position.x;
    odom_pos_(1) = msg->pose.pose.position.y;
    odom_pos_(2) = msg->pose.pose.position.z;

    odom_vel_(0) = msg->twist.twist.linear.x;
    odom_vel_(1) = msg->twist.twist.linear.y;
    odom_vel_(2) = msg->twist.twist.linear.z;

    //odom_acc_ = estimateAcc( msg );

    odom_orient_.w() = msg->pose.pose.orientation.w;
    odom_orient_.x() = msg->pose.pose.orientation.x;
    odom_orient_.y() = msg->pose.pose.orientation.y;
    odom_orient_.z() = msg->pose.pose.orientation.z;

    have_odom_ = true;
    odom_stamp_ = msg->header.stamp;
  }

  void EGOReplanFSM::cloudCallback(const ros::MessageEvent<sensor_msgs::PointCloud2 const> &event)
  {
    const auto& msg = event.getMessage();
    if (track_reference_)
    {
      if (!poseReady(ros::Time::now()) || msg->header.frame_id != "global" || msg->header.stamp < reference_stamp_ ||
          msg->header.stamp <= cloud_stamp_ || !freshStamp(ros::Time::now(), msg->header.stamp, kCloudAge))
        return;
      planner_manager_->grid_map_->cloudCallback(msg);
    }
    cloud_stamp_ = msg->width && msg->height ? msg->header.stamp : ros::Time();
    traceTiming("cloud", msg->header.stamp, event.getReceiptTime());
  }

  void EGOReplanFSM::localizationCallback(const std_msgs::StringConstPtr& msg)
  {
    ros::Time stamp, reference;
    bool closed = false;
    try
    {
      boost::property_tree::ptree status;
      std::istringstream input(msg->data);
      boost::property_tree::read_json(input, status);
      const auto recovery = status.get<std::string>("recovery_state", "");
      closed = recovery == "waiting_still" || recovery == "reinitializing" ||
               (recovery.empty() && (status.count("estimator_fault") ||
                                      status.get<std::string>("message", "").find("请重启定位") != std::string::npos));
      reference.fromSec(status.get<double>("reference_stamp", 0.0));
      if (status.get<bool>("valid") && status.get<bool>("fusion_ready", true))
      {
        stamp.fromSec(status.get<double>("stamp"));
      }
    }
    catch (const std::exception& error)
    {
      ROS_WARN_THROTTLE(2, "Invalid localization status: %s", error.what());
      stamp = reference = ros::Time();
    }

    const ros::Time now = ros::Time::now();
    if (!reference.isZero() && reference < reference_stamp_)
      return;
    if (closed)
    {
      if (!reference_closed_)
        clearReference(now);
      reference_closed_ = true;
      reference_stamp_ = std::max(reference_stamp_, reference);
      return;
    }
    if (reference_closed_ && reference <= reference_stamp_)
      return;
    if (reference.isZero() || !freshStamp(now, stamp, kPoseAge))
    {
      localization_stamp_ = ros::Time();
      pending_goal_ |= have_target_;
      withdrawRoute(now);
      return;
    }
    if (stamp < reference || stamp < localization_stamp_)
      return;
    if (reference != reference_stamp_)
    {
      clearReference(now);
      reference_closed_ = false;
      reference_stamp_ = reference;
    }
    localization_stamp_ = stamp;
  }

  void EGOReplanFSM::routeRejectedCallback(const std_msgs::TimeConstPtr& msg)
  {
    // 只撤下仍在使用的那条运动样条。新点云到达后，由现有 FSM 以实测位姿重新求解。
    if (!have_target_ || holding_position_ || msg->data.isZero() ||
        msg->data != planner_manager_->local_data_.start_time_)
      return;
    pending_goal_ = true;
    last_plan_cloud_ = cloud_stamp_;
    withdrawRoute(ros::Time::now());
  }

  void EGOReplanFSM::clearReference(const ros::Time& now)
  {
    // 坐标段是目标、位姿及点云地图的共同边界。ROS 使用单线程 spin，清理与地图更新不会交错。
    withdrawRoute(now);
    pending_goal_ = have_odom_ = false;
    last_plan_cloud_ = last_goal_stamp_ = localization_stamp_ = odom_stamp_ = cloud_stamp_ = ros::Time();
    planner_manager_->grid_map_->clearSessionPointCloud();
  }

  void EGOReplanFSM::traceTiming(const char* event, const ros::Time& stamp, const ros::Time& received)
  {
    if (!timing_pub_)
      return;
    std::ostringstream fields;
    fields << "{\"event\":\"" << event << "\",\"stamp_ns\":" << stamp.toNSec()
           << ",\"observed_ns\":" << ros::Time::now().toNSec()
           << ",\"received_ns\":" << received.toNSec()
           << ",\"cloud_stamp_ns\":" << cloud_stamp_.toNSec()
           << ",\"odom_stamp_ns\":" << odom_stamp_.toNSec() << "}";
    std_msgs::String message;
    message.data = fields.str();
    timing_pub_.publish(message);
  }

  bool EGOReplanFSM::poseReady(const ros::Time& now) const
  {
    return have_odom_ && freshStamp(now, odom_stamp_, kPoseAge) &&
           (!track_reference_ || (!reference_closed_ && freshStamp(now, localization_stamp_, kPoseAge) && odom_stamp_ >= reference_stamp_));
  }

  bool EGOReplanFSM::inputsReady() const
  {
    const ros::Time now = ros::Time::now();
    return !require_fresh_inputs_ ||
           (poseReady(now) && cloud_stamp_ >= reference_stamp_ && freshStamp(now, cloud_stamp_, kCloudAge));
  }

  void EGOReplanFSM::withdrawRoute(const ros::Time& now, bool hold_position)
  {
    if (!have_target_ && exec_state_ == INIT && !holding_position_)
      return;
    traceTiming("invalidated", now);
    have_target_ = have_new_target_ = trigger_ = flag_escape_emergency_ = false;
    // 起点被占用时沿用 EGO 的原地急停样条；观测过期时连停驻样条也必须撤下。
    holding_position_ = hold_position;
    if (hold_position)
      callEmergencyStop(odom_pos_);
    else
    {
      ego_planner::Bspline invalid;
      invalid.start_time = now;
      bspline_pub_.publish(invalid);
    }
    planner_manager_->local_data_.start_time_ = ros::Time();
    changeFSMExecState(INIT, "INPUT");
  }

  void EGOReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
  {

    if (new_state == exec_state_)
      continously_called_times_++;
    else
      continously_called_times_ = 1;

    static string state_str[7] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP"};
    int pre_s = int(exec_state_);
    exec_state_ = new_state;
    cout << "[" + pos_call + "]: from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
  }

  std::pair<int, EGOReplanFSM::FSM_EXEC_STATE> EGOReplanFSM::timesOfConsecutiveStateCalls()
  {
    return std::pair<int, FSM_EXEC_STATE>(continously_called_times_, exec_state_);
  }

  void EGOReplanFSM::printFSMExecState()
  {
    static string state_str[7] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP"};

    cout << "[FSM]: state: " + state_str[int(exec_state_)] << endl;
  }

  void EGOReplanFSM::execFSMCallback(const ros::TimerEvent &e)
  {
    const ros::Time now = ros::Time::now();
    const bool ready = inputsReady();
    if (require_fresh_inputs_)
    {
      const bool occupied = ready && planner_manager_->grid_map_->getInflateOccupancy(odom_pos_) == 1;
      if (occupied != start_occupied_)
      {
        start_occupied_ = occupied;
        std_msgs::Bool status;
        status.data = occupied;
        start_occupied_pub_.publish(status);
      }
    }
    if (!ready || (track_reference_ && planner_manager_->grid_map_->getInflateOccupancy(odom_pos_) != 0))
    {
      if (have_target_ || exec_state_ != INIT || (holding_position_ && !ready))
      {
        ROS_WARN("Fusion route paused: start occupied=%d, odometry age %.0f ms, cloud age %.0f ms (-1 = missing)", start_occupied_,
                 odom_stamp_.isZero() ? -1.0 : (now - odom_stamp_).toSec() * 1000.0,
                 cloud_stamp_.isZero() ? -1.0 : (now - cloud_stamp_).toSec() * 1000.0);
        if (track_reference_ && have_target_)
          pending_goal_ = true;
        withdrawRoute(now, ready && start_occupied_);
      }
      return;
    }
    if (pending_goal_ && cloud_stamp_ != last_plan_cloud_)
    {
      if (holding_position_)
        withdrawRoute(now);
      if ((end_pt_ - odom_pos_).norm() <= no_replan_thresh_)
      {
        pending_goal_ = false;
        return;
      }
      const bool resuming = !last_plan_cloud_.isZero();
      last_plan_cloud_ = cloud_stamp_;
      planToGoal(end_pt_);
      pending_goal_ = !have_target_;
      if (have_target_) traceTiming(resuming ? "cloud_recovery" : "goal_planned", now);
    }

    static int fsm_num = 0;
    fsm_num++;
    if (fsm_num == 100)
    {
      printFSMExecState();
      if (!have_odom_)
        cout << "no odom." << endl;
      if (!trigger_)
        cout << "wait for goal." << endl;
      fsm_num = 0;
    }

    switch (exec_state_)
    {
    case INIT:
    {
      if (!have_odom_)
      {
        return;
      }
      if (!trigger_)
      {
        return;
      }
      changeFSMExecState(WAIT_TARGET, "FSM");
      break;
    }

    case WAIT_TARGET:
    {
      if (!have_target_)
        return;
      else
      {
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }
      break;
    }

    case GEN_NEW_TRAJ:
    {
      if (start_occupied_)
        return;
      start_pt_ = odom_pos_;
      start_vel_ = odom_vel_;
      start_acc_.setZero();

      // Eigen::Vector3d rot_x = odom_orient_.toRotationMatrix().block(0, 0, 3, 1);
      // start_yaw_(0)         = atan2(rot_x(1), rot_x(0));
      // start_yaw_(1) = start_yaw_(2) = 0.0;

      bool flag_random_poly_init;
      if (timesOfConsecutiveStateCalls().first == 1)
        flag_random_poly_init = false;
      else
        flag_random_poly_init = true;

      bool success = callReboundReplan(true, flag_random_poly_init);
      if (success)
      {

        changeFSMExecState(EXEC_TRAJ, "FSM");
        flag_escape_emergency_ = true;
      }
      else
      {
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }
      break;
    }

    case REPLAN_TRAJ:
    {

      if (planFromCurrentTraj())
      {
        changeFSMExecState(EXEC_TRAJ, "FSM");
      }
      else
      {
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

      Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t_cur);

      /* && (end_pt_ - pos).norm() < 0.5 */
      if (t_cur > info->duration_ - 1e-2)
      {
        // 手持测试中样条到期不代表相机已抵达目标，要按实测位姿决定是否重新规划。
        if (track_reference_ && (end_pt_ - odom_pos_).norm() > no_replan_thresh_)
        {
          pending_goal_ = true;
          withdrawRoute(now);
          return;
        }
        have_target_ = false;

        changeFSMExecState(WAIT_TARGET, "FSM");
        return;
      }
      else if ((end_pt_ - pos).norm() < no_replan_thresh_)
      {
        // cout << "near end" << endl;
        return;
      }
      else if ((info->start_pos_ - pos).norm() < replan_thresh_)
      {
        // cout << "near start" << endl;
        return;
      }
      else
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
      }
      else
      {
        if (odom_vel_.norm() < 0.1)
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }

      flag_escape_emergency_ = false;
      break;
    }
    }

    data_disp_.header.stamp = ros::Time::now();
    data_disp_pub_.publish(data_disp_);
  }

  bool EGOReplanFSM::planFromCurrentTraj()
  {

    LocalTrajData *info = &planner_manager_->local_data_;
    ros::Time time_now = ros::Time::now();
    double t_cur = (time_now - info->start_time_).toSec();

    //cout << "info->velocity_traj_=" << info->velocity_traj_.get_control_points() << endl;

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
        success = callReboundReplan(true, true);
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
    if (!inputsReady() || (track_reference_ && (!have_target_ || planner_manager_->grid_map_->getInflateOccupancy(odom_pos_) != 0)))
      return;
    LocalTrajData *info = &planner_manager_->local_data_;
    auto map = planner_manager_->grid_map_;

    if (exec_state_ == WAIT_TARGET || info->start_time_.toSec() < 1e-5)
      return;

    /* ---------- check trajectory ---------- */
    constexpr double time_step = 0.01;
    double t_cur = (ros::Time::now() - info->start_time_).toSec();
    double t_2_3 = info->duration_ * 2 / 3;
    for (double t = t_cur; t < info->duration_; t += time_step)
    {
      if (t_cur < t_2_3 && t >= t_2_3) // If t_cur < t_2_3, only the first 2/3 partition of the trajectory is considered valid and will get checked.
        break;

      if (map->getInflateOccupancy(info->position_traj_.evaluateDeBoorT(t)))
      {
        if (planFromCurrentTraj()) // Make a chance
        {
          changeFSMExecState(EXEC_TRAJ, "SAFETY");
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
            //ROS_WARN("current traj in collision, replan.");
            changeFSMExecState(REPLAN_TRAJ, "SAFETY");
          }
          return;
        }
        break;
      }
    }
  }

  bool EGOReplanFSM::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj)
  {

    getLocalTarget();

    bool plan_success =
        planner_manager_->reboundReplan(start_pt_, start_vel_, start_acc_, local_target_pt_, local_target_vel_, (have_new_target_ || flag_use_poly_init), flag_randomPolyTraj);
    have_new_target_ = false;

    cout << "final_plan_success=" << plan_success << endl;

    if (plan_success)
    {

      auto info = &planner_manager_->local_data_;

      /* publish traj */
      ego_planner::Bspline bspline;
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
      traceTiming("route", bspline.start_time);

      visualization_->displayOptimalList(info->position_traj_.get_control_points(), 0);
    }

    return plan_success;
  }

  bool EGOReplanFSM::callEmergencyStop(Eigen::Vector3d stop_pos)
  {

    planner_manager_->EmergencyStop(stop_pos);

    auto info = &planner_manager_->local_data_;

    /* publish traj */
    ego_planner::Bspline bspline;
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
    traceTiming("hold", bspline.start_time);

    return true;
  }

  void EGOReplanFSM::getLocalTarget()
  {
    double t;

    double t_step = planning_horizen_ / 20 / planner_manager_->pp_.max_vel_;
    double dist_min = 9999, dist_min_t = 0.0;
    for (t = planner_manager_->global_data_.last_progress_time_; t < planner_manager_->global_data_.global_duration_; t += t_step)
    {
      Eigen::Vector3d pos_t = planner_manager_->global_data_.getPosition(t);
      double dist = (pos_t - start_pt_).norm();

      if (t < planner_manager_->global_data_.last_progress_time_ + 1e-5 && dist > planning_horizen_)
      {
        // todo
        ROS_ERROR("last_progress_time_ ERROR !!!!!!!!!");
        ROS_ERROR("last_progress_time_ ERROR !!!!!!!!!");
        ROS_ERROR("last_progress_time_ ERROR !!!!!!!!!");
        ROS_ERROR("last_progress_time_ ERROR !!!!!!!!!");
        ROS_ERROR("last_progress_time_ ERROR !!!!!!!!!");
        return;
      }
      if (dist < dist_min)
      {
        dist_min = dist;
        dist_min_t = t;
      }
      if (dist >= planning_horizen_)
      {
        local_target_pt_ = pos_t;
        planner_manager_->global_data_.last_progress_time_ = dist_min_t;
        break;
      }
    }
    if (t > planner_manager_->global_data_.global_duration_) // Last global point
    {
      local_target_pt_ = end_pt_;
    }

    if ((end_pt_ - local_target_pt_).norm() < (planner_manager_->pp_.max_vel_ * planner_manager_->pp_.max_vel_) / (2 * planner_manager_->pp_.max_acc_))
    {
      // local_target_vel_ = (end_pt_ - init_pt_).normalized() * planner_manager_->pp_.max_vel_ * (( end_pt_ - local_target_pt_ ).norm() / ((planner_manager_->pp_.max_vel_*planner_manager_->pp_.max_vel_)/(2*planner_manager_->pp_.max_acc_)));
      // cout << "A" << endl;
      local_target_vel_ = Eigen::Vector3d::Zero();
    }
    else
    {
      local_target_vel_ = planner_manager_->global_data_.getVelocity(t);
      // cout << "AA" << endl;
    }
  }

} // namespace ego_planner
