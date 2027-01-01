/*************************************************************/
/* Acknowledgement: github.com/uzh-rpg/rpg_quadrotor_control */
/*************************************************************/

#ifndef __TYPE_H__
#define __TYPE_H__

#include <Eigen/Dense>
#include <optional>
#include "input.h"

struct Desired_State_t
{
    rclcpp::Time rcv_stamp;
	Eigen::Vector3d p;
	Eigen::Vector3d v;
	Eigen::Vector3d a;
	Eigen::Vector3d j;
	Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
	bool has_orientation = false;
	std::optional<Eigen::Vector4d> reference_control;  // [T/m, wx, wy, wz]
	Eigen::Vector3d w = Eigen::Vector3d::Zero();
	double yaw;
	double yaw_rate;

	Desired_State_t(){};

	Desired_State_t(Odom_Data_t &odom)
		: rcv_stamp(rclcpp::Time(0)),
          p(odom.p),
		  v(Eigen::Vector3d::Zero()),
		  a(Eigen::Vector3d::Zero()),
		  j(Eigen::Vector3d::Zero()),
		  q(odom.q),
		  yaw(get_yaw_from_quaternion(odom.q)),
		  yaw_rate(0){};
};

struct Controller_Output_t
{

	// Orientation of the body frame with respect to the world frame
	Eigen::Quaterniond q;

	// Body rates in body frame
	Eigen::Vector3d bodyrates; // [rad/s]

	// Collective mass normalized thrust
	double thrust;
};
#endif
