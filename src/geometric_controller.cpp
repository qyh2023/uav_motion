//  July/2018, ETHZ, Jaeyoung Lim, jalim@student.ethz.ch

#include "uav_motion/geometric_controller.h"
#include "uav_motion/uavMath.hpp"
#include <geometry_msgs/Point.h>

using namespace Eigen;
using namespace std;

// for calling release service, run 'rosservice call release "request: true"'

// Constructor
geometricCtrl::geometricCtrl(const ros::NodeHandle &nh, const ros::NodeHandle &nh_private) : nh_(nh),
                                                                                             nh_private_(nh_private),
                                                                                             fail_detec_(false),
                                                                                             ctrl_enable_(true),
                                                                                             landing_commanded_(false),
                                                                                             feedthrough_enable_(false),
                                                                                             node_state(WAITING_FOR_HOME_POSE),
                                                                                             docking_state(INIT_ALIGN),
                                                                                             init_x_(0.0),
                                                                                             init_y_(0.0),
                                                                                             init_z_(1.0)

{

  flatreferenceSub_ = nh_.subscribe("reference/flatsetpoint", 1, &geometricCtrl::flattargetCallback, this, ros::TransportHints().tcpNoDelay());
  yawreferenceSub_ = nh_.subscribe("reference/yaw", 1, &geometricCtrl::yawtargetCallback, this, ros::TransportHints().tcpNoDelay());
  // referenceSub_ = nh_.subscribe("reference/setpoint", 1, &geometricCtrl::targetCallback, this, ros::TransportHints().tcpNoDelay());
  // multiDOFJointSub_ = nh_.subscribe("/command/trajectory", 1, &geometricCtrl::multiDOFJointCallback, this, ros::TransportHints().tcpNoDelay());
  // legacy: redundant subscribers, trajectory related

  mavstateSub_ = nh_.subscribe("/mavros/state", 1, &geometricCtrl::mavstateCallback, this, ros::TransportHints().tcpNoDelay());
  mavposeSub_ = nh_.subscribe("/mavros/local_position/pose", 1, &geometricCtrl::mavposeCallback, this, ros::TransportHints().tcpNoDelay());
  mavtwistSub_ = nh_.subscribe("/mavros/local_position/velocity_local", 1, &geometricCtrl::mavtwistCallback, this, ros::TransportHints().tcpNoDelay());
  mavimuSub_ = nh_.subscribe("/mavros/imu/data", 1, &geometricCtrl::mavimuCallback, this, ros::TransportHints().tcpNoDelay());
  mavBatterySub_ = nh_.subscribe("/mavros/battery", 1, &geometricCtrl::mavBatteryCallback, this, ros::TransportHints().tcpNoDelay());

  waypointsStatusSub_ = nh_.subscribe("/tracking_completed", 1, &geometricCtrl::waypointsStatusCallback, this, ros::TransportHints().tcpNoDelay());

  // ctrltriggerServ_ = nh_.advertiseService("tigger_rlcontroller", &geometricCtrl::ctrltriggerCallback, this);
  // legacy: redundant service, control related

  // const bool oneshot = false;
  // const bool autostart = false;
  // pathloop_timer_ = nh_.createTimer(ros::Duration(0.5), &geometricCtrl::pathloopCallback, this, oneshot, autostart);
  // legacy: redundant subscribers, trajectory related

  angularVelPub_ = nh_.advertise<mavros_msgs::AttitudeTarget>("command/bodyrate_command", 1);
  referencePosePub_ = nh_.advertise<geometry_msgs::PoseStamped>("reference/pose", 1);
  // target_pose_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("/mavros/setpoint_position/local", 10);
  // legacy: redundant functions, landing motion related

  // posehistoryPub_ = nh_.advertise<nav_msgs::Path>("/geometric_controller/path", 10);
  // legacy: redundant functions, rviz related

  systemstatusPub_ = nh_.advertise<mavros_msgs::CompanionProcessStatus>("/mavros/companion_process/status", 1);

  jointAnglePub_ = nh_.advertise<std_msgs::Float64>("/dynamixel_goal_position", 10);
  flightStatePub_ = nh_.advertise<std_msgs::UInt8>("/flight_state", 10);
  desiredForcePub_ = nh_.advertise<geometry_msgs::Vector3Stamped>("/controller/desired_force", 10);
  feedbackForcePub_ = nh_.advertise<geometry_msgs::Vector3Stamped>("/controller/feedback_force", 10);

  arming_client_ = nh_.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
  set_mode_client_ = nh_.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");
  // land_service_ = nh_.advertiseService("land", &geometricCtrl::landCallback, this);

  // release_service_ = nh_.advertiseService("release", &geometricCtrl::releaseCallback, this);
  // path_client_ = nh_.serviceClient<uav_motion::generatePath>("generate_path");
  // legacy: redundant subscribers, px4 service related

  cmdloop_timer_ = nh_.createTimer(ros::Duration(0.01), &geometricCtrl::cmdloopCallback, this);    // Define timer for constant loop rate
  statusloop_timer_ = nh_.createTimer(ros::Duration(1), &geometricCtrl::statusloopCallback, this); // Define timer for constant loop rate

  nh_private_.param<string>("mavname", mav_name_, "iris");
  nh_private_.param<int>("ctrl_mode", ctrl_mode_, ERROR_QUATERNION);
  nh_private_.param<bool>("enable_sim", sim_enable_, true);
  nh_private_.param<bool>("velocity_yaw", velocity_yaw_, false);
  nh_private_.param<double>("max_acc", max_fb_acc_, 9.0);
  nh_private_.param<double>("yaw_heading", mavYaw_, 0.0);
  nh_private_.param<double>("drag_dx", dx_, 0.0);
  nh_private_.param<double>("drag_dy", dy_, 0.0);
  nh_private_.param<double>("drag_dz", dz_, 0.0);
  nh_private_.param<double>("attctrl_constant", attctrl_tau_, 0.1);
  // nh_private_.param<double>("normalizedthrust_constant", norm_thrust_const_, 0.05); // 1 / max acceleration
  // nh_private_.param<double>("normalizedthrust_offset", norm_thrust_offset_, 0.1);   // 1 / max acceleration
  nh_private_.param<double>("Kp_x", Kpos_x_, 8.0);
  nh_private_.param<double>("Kp_y", Kpos_y_, 8.0);
  nh_private_.param<double>("Kp_z", Kpos_z_, 10.0);
  nh_private_.param<double>("Kv_x", Kvel_x_, 1.5);
  nh_private_.param<double>("Kv_y", Kvel_y_, 1.5);
  nh_private_.param<double>("Kv_z", Kvel_z_, 3.3);
  nh_private_.param<int>("posehistory_window", posehistory_window_, 200);
  nh_private_.param<double>("init_x", init_x_, init_x_);
  nh_private_.param<double>("init_y", init_y_, init_y_);
  nh_private_.param<double>("init_z", init_z_, init_z_);

  targetPos_ << init_x_, init_y_, init_z_; // Initial Position
  ROS_INFO("target position: %.2f, %.2f, %.2f", targetPos_(0), targetPos_(1), targetPos_(2));
  targetVel_ << 0.0, 0.0, 0.0;
  mavPos_ << 0.0, 0.0, 0.0;
  mavVel_ << 0.0, 0.0, 0.0;
  g_ << 0.0, 0.0, -9.8;
  Kpos_ << -Kpos_x_, -Kpos_y_, -Kpos_z_;
  Kvel_ << -Kvel_x_, -Kvel_y_, -Kvel_z_;

  D_ << dx_, dy_, dz_;

  nh_.param<double>("/thrust/normalizedthrust_constant", norm_thrust_const_, 0.05); // 1 / max acceleration
  nh_.param<double>("/thrust/normalizedthrust_offset", norm_thrust_offset_, 0.1);

  double position_p_x, position_p_y, position_p_z;
  double position_Kp1_x, position_Kp1_y, position_Kp1_z;
  double position_Kp2_x, position_Kp2_y, position_Kp2_z;

  nh_.param<double>("/controller/position_p/x", position_p_x, 3.0);
  nh_.param<double>("/controller/position_p/y", position_p_y, 3.0);
  nh_.param<double>("/controller/position_p/z", position_p_z, 3.0);
  nh_.param<double>("/controller/position_Kp1/x", position_Kp1_x, 1.2);
  nh_.param<double>("/controller/position_Kp1/y", position_Kp1_y, 1.2);
  nh_.param<double>("/controller/position_Kp1/z", position_Kp1_z, 2.0);
  nh_.param<double>("/controller/position_Kp2/x", position_Kp2_x, 0.01);
  nh_.param<double>("/controller/position_Kp2/y", position_Kp2_y, 0.01);
  nh_.param<double>("/controller/position_Kp2/z", position_Kp2_z, 0.02);
  nh_.param<double>("/controller/position_sigma", sigma_1, 0.02);

  nh_.param<double>("/controller/gamma_1", gamma_1, 0.02);
  nh_.param<double>("/uav/mass", vehicle_mass, 1.0);

  Kp << position_p_x, position_p_y, position_p_z;
  Kp_1 << position_Kp1_x, position_Kp1_y, position_Kp1_z;
  Kp_2 << position_Kp2_x, position_Kp2_y, position_Kp2_z;
  lambda_1 << position_p_x / position_Kp1_x, position_p_y / position_Kp1_y, position_p_z / position_Kp1_z;
  mass_hat = vehicle_mass;

  nh_.param<double>("/release/idle_thrust", vehicle_idle_thrust, 0.15);  // 范围(0,1)
  nh_.param<double>("/release/release_thrust", vehicle_release_thrust, 0.15);
  nh_.param<double>("/release/release_rate_z", vehicle_release_rate_z, 0.05);
  nh_.param<double>("/release/max_rate_yaw", max_rate_yaw, 0.5);

  double docking_x_, docking_y_, docking_z_;
  nh_.param<double>("/docking/position/x", docking_x_, 0.0);
  nh_.param<double>("/docking/position/y", docking_y_, 0.0);
  nh_.param<double>("/docking/position/z", docking_z_, 0.6);
  nh_.param<double>("/docking/docking_final_altitude", docking_final_altitude, 1.05);
  nh_.param<double>("/docking/docking_actual_altitude", docking_actual_altitude, 1.0);
  nh_.param<double>("/docking/force_desired", force_desired, -2.0);
  nh_.param<double>("/docking/disarm_thrust", vehicle_disarm_thrust, 0.10);
  dockingPos_ << docking_x_, docking_y_, docking_z_;
  force_desired_vec << 0.0, 0.0, force_desired;

  nh_.param<int>("/uav/mission", mission_, 0);
  nh_.param<int>("/uav/test_mode", test_mode, 0);

  nh_.param<double>("/morph/max_angle", joint_max_angle, 140);
  nh_.param<double>("/morph/min_angle", joint_min_angle, 100);
  nh_.param<double>("/morph/morphing_start_time", morphing_start_time, 25);
  nh_.param<double>("/morph/morphing_time", morphing_time, 1);
  joint_angle_ = joint_max_angle;
  control_step = 0;
  retry_times = 0;

  cmdReleasingRate_ << 0.0, 0.0, vehicle_release_rate_z, vehicle_release_thrust;
  cmdIdleRate_ << 0.0, 0.0, 0.0, vehicle_idle_thrust;
  cmdDisarmRate_ << 0.0, 0.0, 0.0, vehicle_disarm_thrust;

  double K_f_x, K_f_y, K_f_z;
  nh_.param<double>("/estimator/K_f/x", K_f_x, 3.0);
  nh_.param<double>("/estimator/K_f/y", K_f_y, 3.0);
  nh_.param<double>("/estimator/K_f/z", K_f_z, 3.0);
  nh_.param<int>("/estimator/estimator_enable", estimator_enable, 0);
  K_f << K_f_x, K_f_y, K_f_z;

  // observer & sliding window filter
  force_ext_estimator.initialize(vehicle_mass, K_f);
  force_ext_filter.set_filter(3, 10);

  outFile.open("/home/ubuntu/docking_ws/record/record.csv");
  outFileParamCheck.open("/home/ubuntu/docking_ws/record/ParamCheck.csv");
  outFileInnerCheck.open("/home/ubuntu/docking_ws/record/InnerCheck.csv");

  if (!outFile.is_open())
    ROS_ERROR("Failed to open /home/ubuntu/docking_ws/record/record.csv");
  else
    ROS_INFO("Opened /home/ubuntu/docking_ws/record/record.csv");

  if (!outFileParamCheck.is_open())
    ROS_ERROR("Failed to open /home/ubuntu/docking_ws/record/ParamCheck.csv");
  else
    ROS_INFO("Opened /home/ubuntu/docking_ws/record/ParamCheck.csv");

  if (!outFileInnerCheck.is_open())
    ROS_ERROR("Failed to open /home/ubuntu/docking_ws/record/InnerCheck.csv");
  else
    ROS_INFO("Opened /home/ubuntu/docking_ws/record/InnerCheck.csv");
}

geometricCtrl::~geometricCtrl()
{
  if (outFile.is_open())
  {
    outFile.flush();
    outFile.close();
  }
  if (outFileParamCheck.is_open())
  {
    outFileParamCheck.flush();
    outFileParamCheck.close();
  }
  if (outFileInnerCheck.is_open())
  {
    outFileInnerCheck.flush();
    outFileInnerCheck.close();
  }
}

void geometricCtrl::flattargetCallback(const controller_msgs::FlatTarget &msg)
{

  reference_request_last_ = reference_request_now_;

  targetPos_prev_ = targetPos_;
  targetVel_prev_ = targetVel_;

  reference_request_now_ = ros::Time::now();
  reference_request_dt_ = (reference_request_now_ - reference_request_last_).toSec();

  targetPos_ = toEigen(msg.position);
  targetVel_ = toEigen(msg.velocity);

  if (msg.type_mask == 1)
  {
    targetAcc_ = toEigen(msg.acceleration);
    targetJerk_ = toEigen(msg.jerk);
    targetSnap_ = Eigen::Vector3d::Zero();
  }
  else if (msg.type_mask == 2)  // 现在写死成2了
  {

    targetAcc_ = Eigen::Vector3d::Zero();
    targetJerk_ = Eigen::Vector3d::Zero();
    targetSnap_ = Eigen::Vector3d::Zero();
  }
  else if (msg.type_mask == 4)
  {

    targetAcc_ = Eigen::Vector3d::Zero();
    targetJerk_ = Eigen::Vector3d::Zero();
    targetSnap_ = Eigen::Vector3d::Zero();
  }
  else
  {

    targetAcc_ = toEigen(msg.acceleration);
    targetJerk_ = toEigen(msg.jerk);
    targetSnap_ = toEigen(msg.snap);
  }
}

void geometricCtrl::yawtargetCallback(const std_msgs::Float32 &msg)
{
  if (!velocity_yaw_)  // 当 velocity_yaw_ == false 时，yaw 由 reference/yaw 话题直接给（回调里赋值
  {
    double yaw = double(msg.data);
    // while (yaw > 3.141592653589793) yaw = yaw - 6.283185307179586;
    // while (yaw < -3.14159265358979) yaw = yaw + 6.28318530717958;

    mavYaw_ = yaw;
  }
}

// void geometricCtrl::targetCallback(const geometry_msgs::TwistStamped &msg)
// {

//   reference_request_last_ = reference_request_now_;
//   targetPos_prev_ = targetPos_;
//   targetVel_prev_ = targetVel_;

//   reference_request_now_ = ros::Time::now();
//   reference_request_dt_ = (reference_request_now_ - reference_request_last_).toSec();

//   targetPos_ = toEigen(msg.twist.angular);
//   targetVel_ = toEigen(msg.twist.linear);

//   if (reference_request_dt_ > 0)
//     targetAcc_ = (targetVel_ - targetVel_prev_) / reference_request_dt_;
//   else
//     targetAcc_ = Eigen::Vector3d::Zero();
// }

// void geometricCtrl::multiDOFJointCallback(const trajectory_msgs::MultiDOFJointTrajectory &msg)
// {

//   trajectory_msgs::MultiDOFJointTrajectoryPoint pt = msg.points[0];
//   reference_request_last_ = reference_request_now_;

//   targetPos_prev_ = targetPos_;
//   targetVel_prev_ = targetVel_;

//   reference_request_now_ = ros::Time::now();
//   reference_request_dt_ = (reference_request_now_ - reference_request_last_).toSec();

//   targetPos_ << pt.transforms[0].translation.x, pt.transforms[0].translation.y, pt.transforms[0].translation.z;
//   targetVel_ << pt.velocities[0].linear.x, pt.velocities[0].linear.y, pt.velocities[0].linear.z;

//   targetAcc_ << pt.accelerations[0].linear.x, pt.accelerations[0].linear.y, pt.accelerations[0].linear.z;
//   targetJerk_ = Eigen::Vector3d::Zero();
//   targetSnap_ = Eigen::Vector3d::Zero();
// }
// legacy: redundant subscribers, trajectory related

void geometricCtrl::mavstateCallback(const mavros_msgs::State::ConstPtr &msg)
{
  current_state_ = *msg;
  if (current_state_.mode == "OFFBOARD" && current_state_.armed && current_state_.system_status != 8)
  {
    // offboard && armed && not killed
    control_available_ = true;
  }
  else
    control_available_ = false;
}

void geometricCtrl::mavposeCallback(const geometry_msgs::PoseStamped &msg)
{
  if (!received_home_pose)
  {
    received_home_pose = true;
    home_pose_ = msg.pose;
    ROS_INFO_STREAM("Home pose initialized to: " << home_pose_);
  }
  mavPos_ = toEigen(msg.pose.position);
  mavAtt_(0) = msg.pose.orientation.w;
  mavAtt_(1) = msg.pose.orientation.x;
  mavAtt_(2) = msg.pose.orientation.y;
  mavAtt_(3) = msg.pose.orientation.z;

  Eigen::Matrix3d rotmat;
  rotmat = quat2RotMatrix(mavAtt_);
  mavAtt_euler_ = rotmat2Euler(rotmat);
}

void geometricCtrl::mavtwistCallback(const geometry_msgs::TwistStamped &msg)
{
  mavVel_ = toEigen(msg.twist.linear);  // 当前线速度 (vx, vy, vz)
  mavRate_ = toEigen(msg.twist.angular);  // 当前角速度 (wx, wy, wz)
}

void geometricCtrl::mavimuCallback(const sensor_msgs::Imu &msg)
{
  mavAcc_ = toEigen(msg.linear_acceleration);  // msg.linear_acceleration 来自 /mavros/imu/data，类型是 geometry_msgs::Vector3
  // mavAcc_ = [acc_x, acc_y, acc_z]
  if (mavAcc_(2) < 7.0 && mavPos_(2) < (docking_actual_altitude - 0.02))
    dropping_detected = true;
}

void geometricCtrl::mavBatteryCallback(const sensor_msgs::BatteryState &msg)
{
  batteryVoltage = double(msg.voltage);
}

// void geometricCtrl::mavThrustCallback(const mavros_msgs::ThrustSPFromPX4 &msg)
// {
//   thrustFromPX4 = msg.xyz[2];
// }

void geometricCtrl::waypointsStatusCallback(const std_msgs::Bool &msg)
{
  if (msg.data)
    ready_to_dock_ = true;
  ROS_INFO("waypoints publishing finished");
}

// bool geometricCtrl::landCallback(std_srvs::SetBool::Request &request, std_srvs::SetBool::Response &response)
// {
//   node_state = LANDING;
// }

// bool geometricCtrl::releaseCallback(uav_motion::release::Request &req, uav_motion::release::Response &res)
// {
//   if (req.request)
//   {
//     ROS_INFO("got release call");
//     call_for_release = true;
//     res.success = true;
//   }
//   else
//   {
//     res.success = false;
//   }
//   return true;
// }
// legacy: redundant service

void geometricCtrl::cmdloopCallback(const ros::TimerEvent &event)
{
  switch (node_state)
  {
  case WAITING_FOR_HOME_POSE:
    waitForPredicate(&received_home_pose, "Waiting for home pose...");
    ROS_INFO("Got pose! Drone Ready to be armed.");
    // note: 收到第一帧位置信息时，会将初始位置作为第一个追踪点
    // 实机实验时比较安全，因为到第一个追踪点中间是无轨迹规划的
    targetPos_ = mavPos_;
    node_state = WAITING_FOR_OFFBOARD_TRIGGER;
    break;

  case WAITING_FOR_OFFBOARD_TRIGGER:
    pubRateCommands(cmdIdleRate_);  //向飞控持续发送 offboard 的原始姿态目标（角速度+推力） cmdIdleRate_ = [0,0,0,0.15] 角速度，油门
    if (control_available_)
    {
      if (mission_)
        node_state = REALEASING;
      else
      {
        node_state = TRACKING;
      }
    }
    break;

  case REALEASING:
    ROS_INFO("Now releasing");
    pubRateCommands(cmdReleasingRate_);  //  cmdReleasingRate_ << 0.0, 0.0, vehicle_release_rate_z, vehicle_release_thrust;
    // yaml传入：release_thrust: 0.25    release_rate_z: 0.2
    if (dropping_detected)
    {
      ROS_INFO("Dropping detected");
      droppingPos_ = mavPos_;
      targetPos_ << mavPos_(0), mavPos_(1), mavPos_(2) - 0.1;
      node_state = TRACKING;
    }
    break;

  case TRACKING:
    // note: 这里可以选择使用的控制器
    computeBodyRateCmd(cmdBodyRate_);     // 控制器根据目标位置和当前位置，输出控制量
    // computeThrustCmd_asmc();
    pubReferencePose(targetPos_, q_des);  // 发布目标位置和期望姿态，给轨迹规划器当起点
    if (test_mode)
      pubRateCommands(cmdIdleRate_);
    else
      pubRateCommands(cmdBodyRate_);  // 发给px4
    pubJointAngle();
    // appendPoseHistory();
    // pubPoseHistory();
    // legacy: redundant functions, rviz related
    if (ready_to_dock_)
    {
      if (mission_)
      {
        node_state = DOCKING;
        ROS_INFO("switch to docking");
      }
      else
      {
        ROS_INFO("stay hovering");
      }
    }
    break;
  case DOCKING:
    computeThrustCmd_asmc();
    pubReferencePose(targetPos_, q_des);
    if (test_mode)
      pubRateCommands(cmdIdleRate_);
    else
      pubRateCommands(cmdBodyRate_);
    checkDockingPos();
    break;
    // how to end docking ?
  case FINISHED:
    pubRateCommands(cmdDisarmRate_);
    break;
    // case LANDING:
    // {
    //   geometry_msgs::PoseStamped landingmsg;
    //   landingmsg.header.stamp = ros::Time::now();
    //   landingmsg.pose = home_pose_;
    //   landingmsg.pose.position.z = landingmsg.pose.position.z + 1.0;
    //   target_pose_pub_.publish(landingmsg);
    //   node_state = LANDED;
    //   ros::spinOnce();
    //   break;
    // }

    // case LANDED:
    //   ROS_INFO("Landed. Please set to position control and disarm.");
    //   cmdloop_timer_.stop();
    //   break;
  }
  pubFlightState();
  if (control_available_)
  {
    outFileParamCheck << "Kp1" << "," << Kp_1(0) << "," << Kp_1(1) << "," << Kp_1(2) << ",\n";
    outFileParamCheck << "Kp2" << "," << Kp_2(0) << "," << Kp_2(1) << "," << Kp_2(2) << ",\n";
    outFileParamCheck << "lambda1" << "," << lambda_1(0) << "," << lambda_1(1) << "," << lambda_1(2) << ",\n";
    outFileParamCheck << "Kpos_" << "," << Kpos_(0) << "," << Kpos_(1) << "," << Kpos_(2) << ",\n";
    outFileParamCheck << "Kvel_" << "," << Kvel_(0) << "," << Kvel_(1) << "," << Kvel_(2) << ",\n";

    outFile << "setpoint" << "," << targetPos_(0) << "," << targetPos_(1) << "," << targetPos_(2) << "," << "\n";
    outFile << "currentPose" << "," << mavPos_(0) << "," << mavPos_(1) << "," << mavPos_(2) << "," << "\n";
    outFile << "targetVel" << "," << targetVel_(0) << "," << targetVel_(1) << "," << targetVel_(2) << "," << "\n";
    outFile << "currentVel" << "," << mavVel_(0) << "," << mavVel_(1) << "," << mavVel_(2) << "," << "\n";
    outFile << "currentAcc" << "," << mavAcc_(0) << "," << mavAcc_(1) << "," << mavAcc_(2) << "," << "\n";
    outFile << "targetAttEuler" << "," << att_des_euler(0) << "," << att_des_euler(1) << "," << att_des_euler(2) << "," << "\n";
    outFile << "currentAttEuler" << "," << mavAtt_euler_(0) << "," << mavAtt_euler_(1) << "," << mavAtt_euler_(2) << "," << "\n";
    outFile << "cmdActual" << "," << cmdActual_(0) << "," << cmdActual_(1) << "," << cmdActual_(2) << "," << cmdActual_(3) << "," << "\n";
    outFile << "current_rate" << "," << mavRate_(0) << "," << mavRate_(1) << "," << mavRate_(2) << "," << "\n";
    outFile << "force_3d" << "," << force_3d(0) << "," << force_3d(1) << "," << force_3d(2) << "," << "\n";
    outFile << "force_feedback" << "," << force_feedback(0) << "," << force_feedback(1) << "," << force_feedback(2) << "," << "\n";
    outFile << "else" << "," << int(use_impedance_control) << "," << int(docking_state) << "," << control_step << "," << retry_times << "," << "\n";
    outFile << "force_ext" << "," << force_ext(0) << "," << force_ext(1) << "," << force_ext(2) << "," << force_desired_vec(2) << "," << "\n";
    outFile << "force_ext_filtered" << "," << force_ext_filtered(0) << "," << force_ext_filtered(1) << "," << force_ext_filtered(2) << "," << "\n";
    outFile.flush();
    outFileParamCheck.flush();

    if (node_state == TRACKING)
      control_step = control_step + 1;
  }
}

void geometricCtrl::statusloopCallback(const ros::TimerEvent &event)
{
  if (sim_enable_)
  {
    // Enable OFFBoard mode and arm automatically
    // This is only run if the vehicle is simulated
    arm_cmd_.request.value = true;
    offb_set_mode_.request.custom_mode = "OFFBOARD";
    if (current_state_.mode != "OFFBOARD" && (ros::Time::now() - last_request_ > ros::Duration(5.0)))
    {
      if (set_mode_client_.call(offb_set_mode_) && offb_set_mode_.response.mode_sent)
      {
        ROS_INFO("Offboard enabled");
      }
      last_request_ = ros::Time::now();
    }
    else
    {
      if (!current_state_.armed && (ros::Time::now() - last_request_ > ros::Duration(5.0)))
      {
        if (arming_client_.call(arm_cmd_) && arm_cmd_.response.success)
        {
          ROS_INFO("Vehicle armed");
        }
        last_request_ = ros::Time::now();
      }
    }
  }
  pubSystemStatus();
}

void geometricCtrl::pubReferencePose(const Eigen::Vector3d &target_position, const Eigen::Vector4d &target_attitude)
{
  geometry_msgs::PoseStamped msg;

  msg.header.stamp = ros::Time::now();
  msg.header.frame_id = "map";
  msg.pose.position.x = target_position(0);
  msg.pose.position.y = target_position(1);
  msg.pose.position.z = target_position(2);
  msg.pose.orientation.w = target_attitude(0);
  msg.pose.orientation.x = target_attitude(1);
  msg.pose.orientation.y = target_attitude(2);
  msg.pose.orientation.z = target_attitude(3);
  referencePosePub_.publish(msg);
}

void geometricCtrl::pubForceDebug(const Eigen::Vector3d &desired_force,
                                  const Eigen::Vector3d &feedback_force)
{
  geometry_msgs::Vector3Stamped msg;
  msg.header.stamp = ros::Time::now();
  msg.header.frame_id = "map";

  msg.vector.x = desired_force(0);
  msg.vector.y = desired_force(1);
  msg.vector.z = desired_force(2);
  desiredForcePub_.publish(msg);

  msg.vector.x = feedback_force(0);
  msg.vector.y = feedback_force(1);
  msg.vector.z = feedback_force(2);
  feedbackForcePub_.publish(msg);
}

void geometricCtrl::pubRateCommands(const Eigen::Vector4d &cmd)
{
  mavros_msgs::AttitudeTarget msg;

  msg.header.stamp = ros::Time::now();
  msg.header.frame_id = "map";
  msg.body_rate.x = cmd(0);
  msg.body_rate.y = cmd(1);
  msg.body_rate.z = cmd(2);
  msg.type_mask = 128; // Ignore orientation messages
  msg.thrust = cmd(3);

  cmdActual_ = cmd;

  angularVelPub_.publish(msg);
}

void geometricCtrl::pubJointAngle()
{
  double morphing_start_step = morphing_start_time * 100;
  double morphing_step = morphing_time * 100;
  if (control_step > (morphing_start_step) && control_step <= (morphing_start_step + morphing_step))
  {
    joint_angle_ = joint_max_angle - (joint_max_angle - joint_min_angle) * (control_step - morphing_start_step) / morphing_step;
  }
  std_msgs::Float64 joint_angle;
  joint_angle.data = joint_angle_;
  jointAnglePub_.publish(joint_angle);
  // ROS_INFO("joint angle: %lf", joint_angle_);
}

void geometricCtrl::pubFlightState()
{
  std_msgs::UInt8 msg;
  msg.data = static_cast<uint8_t>(node_state);
  flightStatePub_.publish(msg);
}

// void geometricCtrl::pubPoseHistory()
// {
//   nav_msgs::Path msg;

//   msg.header.stamp = ros::Time::now();
//   msg.header.frame_id = "map";
//   msg.poses = posehistory_vector_;

//   posehistoryPub_.publish(msg);
// }
// legacy: redundant functions, rviz related

void geometricCtrl::pubSystemStatus()
{
  mavros_msgs::CompanionProcessStatus msg;

  msg.header.stamp = ros::Time::now();
  msg.component = 196; // MAV_COMPONENT_ID_AVOIDANCE
  msg.state = (int)companion_state_;

  systemstatusPub_.publish(msg);
}

// void geometricCtrl::appendPoseHistory()
// {
//   posehistory_vector_.insert(posehistory_vector_.begin(), vector3d2PoseStampedMsg(mavPos_, mavAtt_));
//   if (posehistory_vector_.size() > posehistory_window_)
//   {
//     posehistory_vector_.pop_back();
//   }
// }
// legacy: redundant functions, rviz related

geometry_msgs::PoseStamped geometricCtrl::vector3d2PoseStampedMsg(Eigen::Vector3d &position, Eigen::Vector4d &orientation)
{
  geometry_msgs::PoseStamped encode_msg;
  encode_msg.header.stamp = ros::Time::now();
  encode_msg.header.frame_id = "map";
  encode_msg.pose.orientation.w = orientation(0);
  encode_msg.pose.orientation.x = orientation(1);
  encode_msg.pose.orientation.y = orientation(2);
  encode_msg.pose.orientation.z = orientation(3);
  encode_msg.pose.position.x = position(0);
  encode_msg.pose.position.y = position(1);
  encode_msg.pose.position.z = position(2);
  return encode_msg;
}

void geometricCtrl::computeBodyRateCmd(Eigen::Vector4d &bodyrate_cmd)
{

  /// Compute BodyRate commands using differential flatness
  /// Controller based on Faessler 2017
  const Eigen::Vector3d a_ref = targetAcc_;  // 取参考加速度  
  // 现在 sampler 发的 FlatTarget type_mask=2 时，控制器把 targetAcc_ 置 0（即参考加速度不用/没有）： geometric_controller.cpp:L206-L212
  // When FlatTarget::type_mask is 2, flattargetCallback() sets
  // targetAcc_ to zero, so this controller runs without acceleration feedforward.

  if (velocity_yaw_)  // 当 velocity_yaw_ == true 时，会在控制计算里用当前速度方向算 yaw
  {
    mavYaw_ = std::atan2(-1.0 * mavVel_(1), mavVel_(0));  
    // mavVel_ 是控制器内部保存的 当前无人机速度估计值 （Eigen::Vector3d），来源于 MAVROS 的速度话题：/mavros/local_position/velocity_local
  }

  const Eigen::Vector4d q_ref = acc2quaternion(a_ref - g_, mavYaw_);  // 期望的四元数（去掉重力？）
  const Eigen::Matrix3d R_ref = quat2RotMatrix(q_ref);    // 四元数转化为旋转矩阵（3×3，为x,y,z3个方向在世界坐标系下的加速度）
  // R_ref 是一个期望机体坐标系相对于世界坐标系的旋转矩阵，这个期望机体坐标系的 z 轴对准 a_ref - g_

  const Eigen::Vector3d pos_error = mavPos_ - targetPos_;
  const Eigen::Vector3d vel_error = mavVel_ - targetVel_;

  a_fb = Kpos_.asDiagonal() * pos_error + Kvel_.asDiagonal() * vel_error; // feedforward term for trajectory error  
  // PID 的 PD 控制
  if (a_fb.norm() > max_fb_acc_)
    a_fb = (max_fb_acc_ / a_fb.norm()) * a_fb; // Clip acceleration if reference is too large // 方向不变，缩小长度

  // a_rd : 阻力模型，机体系下的阻力加速度 = D * 机体系下速度（前馈）
  const Eigen::Vector3d a_rd = R_ref * D_.asDiagonal() * R_ref.transpose() * targetVel_; // Rotor drag  // 速度相关的阻力补偿（drag）
  // a_rd 估计的是飞行时由于速度产生的阻力加速度
  // 世界速度 targetVel_-> 转到参考机体系: R_ref.transpose() * targetVel_-> 乘阻力系数: D * (...) -> 再转回世界系: R_ref * (...)

  a_des = a_fb + a_ref - a_rd - g_;  // 是最终送进姿态控制器的：期望总加速度方向 / 期望推力方向
  //    误差反馈加速度 + 轨迹前馈加速度 - 阻力前馈补偿 - 重力补偿 = 最终期望加速度

  q_des = acc2quaternion(a_des, mavYaw_);  // 把 a_des + yaw_des 再转成期望姿态 q_des

  bodyrate_cmd = geometric_attcontroller(q_des, a_des, mavAtt_); // Calculate BodyRate  // 用姿态控制器把“期望姿态”转换成“机体系角速度命令”
  pubForceDebug(vehicle_mass * a_des, vehicle_mass * a_fb);
}

void geometricCtrl::computeThrustCmd_asmc()
{
  // compute thrust and torque commands using adaptive sliding mode controller
  // controller based on Xu 2024
  const Eigen::Vector3d e_1 = mavPos_ - targetPos_;
  const Eigen::Vector3d e_1_diff = mavVel_ - targetVel_;

  Eigen::Vector3d s_1 = e_1_diff + lambda_1.asDiagonal() * e_1;
  Eigen::Vector3d delta_1 = s_1;
  if (sigma_1 != 0)
    delta_1 = s_1 - sigma_1 * sat(s_1 / sigma_1);

  Eigen::Matrix<double, 3, 1> p_r_diff2 = targetAcc_ - lambda_1.asDiagonal() * e_1_diff;

  // Calculate desired force
  // the gravity direction is opposite to that in our paper
  Eigen::Vector3d force_tmp;
  force_tmp = vehicle_mass * (-g_ + p_r_diff2) - Kp_1.asDiagonal() * delta_1;
  if (sigma_1 != 0)
    force_tmp = vehicle_mass * (-g_ + p_r_diff2) - Kp_1.asDiagonal() * delta_1 - Kp_2.asDiagonal() * sat(s_1 / sigma_1);

  // mass sometimes ignored since it is just around 1
  // acc_des_asmc = force_tmp / vehicle_mass;
  force_feedback = force_tmp - targetAcc_ - (-g_);

  // Clip acceleration if the part of feedback is too large
  if (force_feedback.norm() > max_fb_acc_)
  {
    force_feedback = (max_fb_acc_ / force_feedback.norm()) * force_feedback;
  }
  if (use_impedance_control)
    force_3d = force_feedback + targetAcc_ + (-g_) - force_desired_vec;
    // 用阻抗控制：飞机已经接近/接触机械臂，不再一味追位置，而是希望以一个合适的接触力“柔和地顶住/挂住”机械臂
  else
    force_3d = force_feedback + targetAcc_ + (-g_) - force_ext;  // 不用阻抗控制：飞机主要想跟踪 targetPos_，外力只是扰动，尽量抵消掉

  q_des = acc2quaternion(force_3d, mavYaw_);

  cmdBodyRate_ = geometric_attcontroller(q_des, force_3d, mavAtt_); // Calculate BodyRate

  if (node_state == TRACKING || node_state == DOCKING)
  {
    // update external force estimation
    if (estimator_enable)
    {
      double time_now = ros::Time::now().toSec();
      force_ext_estimator.setControlForce(force_3d);  // 当前控制力输入 f_control = force_3d，给外部力估计器用来预测下一步的状态
      force_ext_estimator.update_force(mavVel_, time_now);  // 用当前速度 mavVel_ 和时间更新外力估计
      // 算出f_est
    }
    force_ext = force_ext_estimator.getForceEstimate();  // force_ext = f_est
    if (node_state == TRACKING)
    {
      force_ext_filtered = force_ext_filter.update(force_ext);
      force_desired_vec << 0, 0, force_ext_filtered(2) + force_desired;
    }
    if (docking_state == IMPEDANCE_CTRL)
    {
      force_desired_vec << 0, 0, force_ext_filtered(2) + force_desired;
    }
    if (docking_state == RETRY_ALIGN)
    {
      force_desired_vec << 0, 0, force_ext(2);
    }
  }
}

void geometricCtrl::computeThrustCmd_normal()
{
  const Eigen::Vector3d errPos = mavPos_ - targetPos_;
  const Eigen::Vector3d errVel = mavVel_ - targetVel_;

  force_feedback = -(Kp.asDiagonal() * errPos + Kp_1.asDiagonal() * errVel);
  // feedback force clip
  // note that we directly compare force with acc since mass is just around 1
  if (force_feedback.norm() > max_fb_acc_)
  {
    force_feedback = (max_fb_acc_ / force_feedback.norm()) * force_feedback;
  }

  if (use_impedance_control)
    force_3d = force_feedback - vehicle_mass * g_ + vehicle_mass * targetAcc_ - force_desired_vec;
  else
    force_3d = force_feedback - vehicle_mass * g_ + vehicle_mass * targetAcc_ - force_ext;

  q_des = acc2quaternion(force_3d, mavYaw_);
  cmdBodyRate_ = geometric_attcontroller(q_des, force_3d, mavAtt_); // Calculate BodyRate

  if (node_state == TRACKING || node_state == DOCKING)
  {
    // update external force estimation
    if (estimator_enable)
    {
      double time_now = ros::Time::now().toSec();
      force_ext_estimator.setControlForce(force_3d);  // 把当前控制器算出来的控制力传给估计器
      force_ext_estimator.update_force(mavVel_, time_now);
    }
    force_ext = force_ext_estimator.getForceEstimate();
  }
}


// INIT_ALIGN
// -> ASCEND_TRACK
// -> IMPEDANCE_CTRL
// -> RETRY_ALIGN
// -> INIT_ALIGN 或 IDLE
// -> FINISHED
void geometricCtrl::checkDockingPos()
{
  switch (docking_state)
  {
  case INIT_ALIGN:
    if ((mavPos_.head(2) - dockingPos_.head(2)).cwiseAbs().maxCoeff() < 0.02 && targetPos_(2) < docking_final_altitude)
    // 接近对接时的(x,y) 且 当前目标高度还低于 docking_final_altitude  // mavPos_.head(2)，只取 x, y，不取 z
    {
      docking_state = ASCEND_TRACK;
      use_impedance_control = false;  // 关闭阻抗控制
    }
    break;

  case ASCEND_TRACK:
    if ((mavPos_.head(2) - dockingPos_.head(2)).cwiseAbs().maxCoeff() < 0.02 && targetPos_(2) <= docking_final_altitude)
    // 接近对接时的(x,y) 且 当前目标高度还低于 docking_final_altitude
    {
      // already closed to actual altitude
      if (abs(mavPos_(2) - docking_actual_altitude) < 0.015) // 真实高度接近 docking_actual_altitude
      {
        docking_state = IMPEDANCE_CTRL;  // 计入下一个状态：阻抗控制
        docking_count = 0;
      }
      // force protection
      // we use 'less than' since force_ext and force_desired are both negative
      else if (force_ext(2) < force_desired_vec(2) - 0.5)  // 如果力太大（力为负）
      {
        targetPos_(2) = docking_actual_altitude - 0.05;   // 目标高度下降0.05
        use_impedance_control = false;
      }

      else  // 正常上升阶段
      {
        targetPos_(2) = min(targetPos_(2) + 0.001, docking_final_altitude);
        use_impedance_control = false;
      }
    }

    else if ((mavPos_.head(2) - dockingPos_.head(2)).cwiseAbs().maxCoeff() > 0.015 && targetPos_(2) >= docking_actual_altitude)
    // 如果已经升得比较高了，但 XY 偏差超过 1.5 cm，就先降下来一点，避免在没对准时硬顶上去。
    {
      targetPos_(2) = docking_actual_altitude - 0.05;
      use_impedance_control = false;
    }
    break;

  case IMPEDANCE_CTRL:
    docking_count++;
    use_impedance_control = true;
    if (docking_count > 400)
    {
      targetPos_(2) = docking_actual_altitude - 0.1; // 下降到实际对接位置下方10cm
      retry_count = 0;
      docking_state = RETRY_ALIGN;
    }
    break;

  case RETRY_ALIGN:
    if (mavPos_(2) < docking_actual_altitude - 0.02)
    {
      retry_count = 0;
      retry_times++;
      force_desired -= 0.7;
      docking_state = INIT_ALIGN; // 重新开始对接流程
    }
    else
    {
      retry_count++;
      if (retry_count > 300)
      {
        docking_state = IDLE;
      } // 对接成功，切换到空闲
    }
    break;

  case IDLE:
    node_state = FINISHED;
    // 成功对接后的静止状态，可以切换主状态或等待指令
    break;
  }
}

Eigen::Vector4d geometricCtrl::quatMultiplication(const Eigen::Vector4d &q, const Eigen::Vector4d &p)
{
  Eigen::Vector4d quat;
  quat << p(0) * q(0) - p(1) * q(1) - p(2) * q(2) - p(3) * q(3),
      p(0) * q(1) + p(1) * q(0) - p(2) * q(3) + p(3) * q(2),
      p(0) * q(2) + p(1) * q(3) + p(2) * q(0) - p(3) * q(1),
      p(0) * q(3) - p(1) * q(2) + p(2) * q(1) + p(3) * q(0);
  return quat;
}

Eigen::Matrix3d geometricCtrl::quat2RotMatrix(const Eigen::Vector4d q)
{
  Eigen::Matrix3d rotmat;
  rotmat << q(0) * q(0) + q(1) * q(1) - q(2) * q(2) - q(3) * q(3),
      2 * q(1) * q(2) - 2 * q(0) * q(3),
      2 * q(0) * q(2) + 2 * q(1) * q(3),

      2 * q(0) * q(3) + 2 * q(1) * q(2),
      q(0) * q(0) - q(1) * q(1) + q(2) * q(2) - q(3) * q(3),
      2 * q(2) * q(3) - 2 * q(0) * q(1),

      2 * q(1) * q(3) - 2 * q(0) * q(2),
      2 * q(0) * q(1) + 2 * q(2) * q(3),
      q(0) * q(0) - q(1) * q(1) - q(2) * q(2) + q(3) * q(3);
  return rotmat;
}

Eigen::Vector4d geometricCtrl::rot2Quaternion(const Eigen::Matrix3d R)
{
  Eigen::Vector4d quat;
  double tr = R.trace();
  if (tr > 0.0)
  {
    double S = sqrt(tr + 1.0) * 2.0; // S=4*qw
    quat(0) = 0.25 * S;
    quat(1) = (R(2, 1) - R(1, 2)) / S;
    quat(2) = (R(0, 2) - R(2, 0)) / S;
    quat(3) = (R(1, 0) - R(0, 1)) / S;
  }
  else if ((R(0, 0) > R(1, 1)) & (R(0, 0) > R(2, 2)))
  {
    double S = sqrt(1.0 + R(0, 0) - R(1, 1) - R(2, 2)) * 2.0; // S=4*qx
    quat(0) = (R(2, 1) - R(1, 2)) / S;
    quat(1) = 0.25 * S;
    quat(2) = (R(0, 1) + R(1, 0)) / S;
    quat(3) = (R(0, 2) + R(2, 0)) / S;
  }
  else if (R(1, 1) > R(2, 2))
  {
    double S = sqrt(1.0 + R(1, 1) - R(0, 0) - R(2, 2)) * 2.0; // S=4*qy
    quat(0) = (R(0, 2) - R(2, 0)) / S;
    quat(1) = (R(0, 1) + R(1, 0)) / S;
    quat(2) = 0.25 * S;
    quat(3) = (R(1, 2) + R(2, 1)) / S;
  }
  else
  {
    double S = sqrt(1.0 + R(2, 2) - R(0, 0) - R(1, 1)) * 2.0; // S=4*qz
    quat(0) = (R(1, 0) - R(0, 1)) / S;
    quat(1) = (R(0, 2) + R(2, 0)) / S;
    quat(2) = (R(1, 2) + R(2, 1)) / S;
    quat(3) = 0.25 * S;
  }
  return quat;
}

Eigen::Vector4d geometricCtrl::acc2quaternion(const Eigen::Vector3d vector_acc, double yaw)
{  // 输入：世界坐标系下的(x,y,z)期望加速度 + 世界坐标系下水平面内yaw角度
  Eigen::Vector4d quat;
  Eigen::Vector3d zb_des, yb_des, xb_des, proj_xb_des;
  Eigen::Matrix3d rotmat;

  proj_xb_des << std::cos(yaw), std::sin(yaw), 0.0;

  zb_des = vector_acc / vector_acc.norm();
  yb_des = zb_des.cross(proj_xb_des) / (zb_des.cross(proj_xb_des)).norm();  // 先用z方向和yaw叉乘计算y方向
  xb_des = yb_des.cross(zb_des) / (yb_des.cross(zb_des)).norm();  // 再y方向和z方向叉乘计算x方向

  rotmat << xb_des(0), yb_des(0), zb_des(0),
      xb_des(1), yb_des(1), zb_des(1),
      xb_des(2), yb_des(2), zb_des(2);
  quat = rot2Quaternion(rotmat);
  return quat;
}

Eigen::Vector3d geometricCtrl::rotmat2Euler(const Eigen::Matrix3d &rotmat)
{
  Eigen::Vector3d rpy;
  rpy << atan2(rotmat(2, 1), rotmat(2, 2)),
      atan2(-rotmat(2, 0), sqrt(rotmat(2, 1) * rotmat(2, 1) + rotmat(2, 2) * rotmat(2, 2))),
      atan2(rotmat(1, 0), rotmat(0, 0));
  return rpy;
}

Eigen::Vector4d geometricCtrl::geometric_attcontroller(const Eigen::Vector4d &ref_att, const Eigen::Vector3d &ref_acc, Eigen::Vector4d &curr_att)
{
  // Geometric attitude controller
  // Attitude error is defined as in Lee, Taeyoung, Melvin Leok, and N. Harris McClamroch. "Geometric tracking control of a quadrotor UAV on SE (3)." 49th IEEE conference on decision and control (CDC). IEEE, 2010.
  // The original paper inputs moment commands, but for offboard control angular rate commands are sent

  Eigen::Vector4d ratecmd;
  Eigen::Matrix3d rotmat;   // Rotation matrix of current atttitude
  Eigen::Matrix3d rotmat_d; // Rotation matrix of desired attitude
  Eigen::Vector3d zb;
  Eigen::Vector3d error_att;

  rotmat = quat2RotMatrix(curr_att);
  rotmat_d = quat2RotMatrix(ref_att);

  att_des_euler = rotmat2Euler(rotmat_d);

  error_att = 0.5 * matrix_hat_inv(rotmat_d.transpose() * rotmat - rotmat.transpose() * rotmat);
  ratecmd.head(3) = (2.0 / attctrl_tau_) * error_att;

  if (ratecmd(2) > max_rate_yaw)
    ratecmd(2) = max_rate_yaw;
  else if (ratecmd(2) < -max_rate_yaw)
    ratecmd(2) = -max_rate_yaw;

  zb = rotmat.col(2);

  ratecmd(3) = std::max(0.0, std::min(1.0, norm_thrust_const_ * ref_acc.dot(zb) + norm_thrust_offset_)); // Calculate thrust
  double scaling_factor = mass_hat / vehicle_mass;
  ratecmd(3) = ratecmd(3) * scaling_factor;

  return ratecmd;
}

Eigen::Matrix3d geometricCtrl::matrix_hat(const Eigen::Vector3d &v)
{
  Eigen::Matrix3d m;
  // Sanity checks on M
  m << 0.0, -v(2), v(1),
      v(2), 0.0, -v(0),
      -v(1), v(0), 0.0;
  return m;
}

Eigen::Vector3d geometricCtrl::matrix_hat_inv(const Eigen::Matrix3d &m)
{
  Eigen::Vector3d v;
  // TODO: Sanity checks if m is skew symmetric
  v << m(7), m(2), m(3);
  return v;
}

void geometricCtrl::getStates(Eigen::Vector3d &pos, Eigen::Vector4d &att, Eigen::Vector3d &vel, Eigen::Vector3d &angvel)
{
  pos = mavPos_;
  att = mavAtt_;
  vel = mavVel_;
  angvel = mavRate_;
}

void geometricCtrl::getErrors(Eigen::Vector3d &pos, Eigen::Vector3d &vel)
{
  pos = mavPos_ - targetPos_;
  vel = mavVel_ - targetVel_;
}

// bool geometricCtrl::ctrltriggerCallback(std_srvs::SetBool::Request &req,
//                                         std_srvs::SetBool::Response &res)
// {
//   unsigned char mode = req.data;

//   ctrl_mode_ = mode;
//   res.success = ctrl_mode_;
//   res.message = "controller triggered";
// }
// legacy: redundant service, control related

void geometricCtrl::setBodyRateCommand(Eigen::Vector4d bodyrate_command)
{
  cmdBodyRate_ = bodyrate_command;
}

// void geometricCtrl::setFeedthrough(bool feed_through)
// {
//   feedthrough_enable_ = feed_through;
// }

// void geometricCtrl::dynamicReconfigureCallback(geometric_controller::GeometricControllerConfig &config, uint32_t level)
// {

//   if (max_fb_acc_ != config.max_acc)
//   {
//     max_fb_acc_ = config.max_acc;
//     ROS_INFO("Reconfigure request : max_acc = %.2f ", config.max_acc);
//   }
//   else if (Kpos_x_ != config.Kp_x)
//   {
//     Kpos_x_ = config.Kp_x;
//     ROS_INFO("Reconfigure request : Kp_x  = %.2f  ", config.Kp_x);
//   }
//   else if (Kpos_y_ != config.Kp_y)
//   {
//     Kpos_y_ = config.Kp_y;
//     ROS_INFO("Reconfigure request : Kp_y  = %.2f  ", config.Kp_y);
//   }
//   else if (Kpos_z_ != config.Kp_z)
//   {
//     Kpos_z_ = config.Kp_z;
//     ROS_INFO("Reconfigure request : Kp_z  = %.2f  ", config.Kp_z);
//   }
//   else if (Kvel_x_ != config.Kv_x)
//   {
//     Kvel_x_ = config.Kv_x;
//     ROS_INFO("Reconfigure request : Kv_x  = %.2f  ", config.Kv_x);
//   }
//   else if (Kvel_y_ != config.Kv_y)
//   {
//     Kvel_y_ = config.Kv_y;
//     ROS_INFO("Reconfigure request : Kv_y =%.2f  ", config.Kv_y);
//   }
//   else if (Kvel_z_ != config.Kv_z)
//   {
//     Kvel_z_ = config.Kv_z;
//     ROS_INFO("Reconfigure request : Kv_z  = %.2f  ", config.Kv_z);
//   }

//   Kpos_ << -Kpos_x_, -Kpos_y_, -Kpos_z_;
//   Kvel_ << -Kvel_x_, -Kvel_z_, -Kvel_z_;
// }
// legacy: redundant functions, dynamic reconfigure related

// using namespace RAI;
int main(int argc, char **argv)
{
  ros::init(argc, argv, "geometric_controller");
  ros::NodeHandle nh("");
  ros::NodeHandle nh_private("~");

  geometricCtrl *geometricController = new geometricCtrl(nh, nh_private);

  // dynamic_reconfigure::Server<geometric_controller::GeometricControllerConfig> srv;
  // dynamic_reconfigure::Server<geometric_controller::GeometricControllerConfig>::CallbackType f;
  // f = boost::bind(&geometricCtrl::dynamicReconfigureCallback, geometricController, _1, _2);
  // srv.setCallback(f);
  // legacy: redundant functions, dynamic reconfigure related

  ros::spin();
  return 0;
}
