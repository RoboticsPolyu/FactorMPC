#ifndef __INPUT_H
#define __INPUT_H

#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/accel_stamped.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <mavros_msgs/msg/rc_in.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/msg/extended_state.hpp>
#include <factor_mpc_ctrl/msg/position_command.hpp>
#include <factor_mpc_ctrl/msg/takeoff_land.hpp>
#include <iostream>

inline double get_yaw_from_quaternion(const Eigen::Quaterniond &q) {
    const auto r = q.toRotationMatrix();
    return std::atan2(r(1,0), r(0,0));
}

#include "PX4CtrlParam.h"
// #include "PX4CtrlFSM.h"


class RC_Data_t
{
public:
  double mode;
  double gear;
  double reboot_cmd;
  double last_mode;
  double last_gear;
  double last_reboot_cmd;
  bool have_init_last_mode{false};
  bool have_init_last_gear{false};
  bool have_init_last_reboot_cmd{false};
  double ch[4];

  mavros_msgs::msg::RCIn msg;
  rclcpp::Time rcv_stamp;

  bool is_command_mode;
  bool enter_command_mode;
  bool is_hover_mode;
  bool enter_hover_mode;
  bool toggle_reboot;

  static constexpr double GEAR_SHIFT_VALUE = 0.75;
  static constexpr double API_MODE_THRESHOLD_VALUE = 0.75;
  static constexpr double REBOOT_THRESHOLD_VALUE = 0.5;
  static constexpr double DEAD_ZONE = 0.25;

  RC_Data_t();
  void check_validity();
  bool check_centered();
  void feed(mavros_msgs::msg::RCIn::ConstSharedPtr pMsg);
  bool is_received(const rclcpp::Time &now_time);
};

class Acc_Data_t
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Eigen::Vector3d acc;
  rclcpp::Time rcv_stamp;

  geometry_msgs::msg::AccelStamped msg;

  Acc_Data_t() { rcv_stamp = rclcpp::Time(0); }

  void feed(geometry_msgs::msg::AccelStamped::ConstSharedPtr pMsg)
  {
    msg = *pMsg;
    acc[0] = msg.accel.linear.x;
    acc[1] = msg.accel.linear.y;
    acc[2] = msg.accel.linear.z;
    // std::cout << "acc: [ " << acc.x() << ", " << acc.y() << ", " << acc.z() << " ]" << std::endl;
  }
};

class Odom_Data_t
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Eigen::Vector3d p;
  Eigen::Vector3d v;
  Eigen::Quaterniond q;
  Eigen::Vector3d w;

  nav_msgs::msg::Odometry msg;
  rclcpp::Time rcv_stamp;
  bool recv_new_msg;
  bool body_velocity = false;
  double velocity_correction_tau = 0.0;
  Eigen::Vector3d previous_position = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity_correction = Eigen::Vector3d::Zero();
  int64_t previous_stamp = 0;

  // std::mutex odom_mutex;

  Odom_Data_t();
  void feed(nav_msgs::msg::Odometry::ConstSharedPtr pMsg);

  // void feed(nav_msgs::msg::Odometry::ConstSharedPtr pMsg, PX4CtrlFSM* fsm);
};

class Imu_Data_t
{
public:
  Eigen::Quaterniond q;
  Eigen::Vector3d w;
  Eigen::Vector3d a;

  sensor_msgs::msg::Imu msg;
  rclcpp::Time rcv_stamp;

  Imu_Data_t();
  void feed(sensor_msgs::msg::Imu::ConstSharedPtr pMsg);
};

class Imu_Datas_t
{
public:
  std::vector<Eigen::Vector3d> wv;
  std::vector<Eigen::Vector3d> av;

  sensor_msgs::msg::Imu msg;
  std::vector<rclcpp::Time> rcv_stampv;

  Imu_Datas_t();
  void feed(sensor_msgs::msg::Imu::ConstSharedPtr pMsg);
};

class State_Data_t
{
public:
  rclcpp::Time rcv_stamp;
  mavros_msgs::msg::State current_state;
  mavros_msgs::msg::State state_before_offboard;

  State_Data_t();
  void feed(mavros_msgs::msg::State::ConstSharedPtr pMsg);
};

class ExtendedState_Data_t
{
public:
  mavros_msgs::msg::ExtendedState current_extended_state;

  ExtendedState_Data_t();
  void feed(mavros_msgs::msg::ExtendedState::ConstSharedPtr pMsg);
};

class Command_Data_t
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Eigen::Vector3d p;
  Eigen::Vector3d v;
  Eigen::Vector3d a;
  Eigen::Vector3d j;
  Eigen::Vector3d w;
  Eigen::Vector3d r;

  double yaw;
  double yaw_rate;

  factor_mpc_ctrl::msg::PositionCommand msg;
  rclcpp::Time rcv_stamp;

  Command_Data_t();
  void feed(factor_mpc_ctrl::msg::PositionCommand::ConstSharedPtr pMsg);
};

class Battery_Data_t
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  double volt{0.0};
  double percentage{0.0};

  sensor_msgs::msg::BatteryState msg;
  rclcpp::Time rcv_stamp;

  Battery_Data_t();
  void feed(sensor_msgs::msg::BatteryState::ConstSharedPtr pMsg);
};

class Takeoff_Land_Data_t
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  bool triggered{false};
  uint8_t takeoff_land_cmd; // see TakeoffLand.msg for its defination

  factor_mpc_ctrl::msg::TakeoffLand msg;
  rclcpp::Time rcv_stamp;

  Takeoff_Land_Data_t();
  void feed(factor_mpc_ctrl::msg::TakeoffLand::ConstSharedPtr pMsg);
};

#endif
