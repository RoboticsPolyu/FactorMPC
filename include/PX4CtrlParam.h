#ifndef __PX4CTRLPARAM_H
#define __PX4CTRLPARAM_H

#include "mpc.h"
#include <string>
namespace rclcpp { class Node; }

class Parameter_t
{
public:
	struct Gain
	{
		double PErrMax, VErrMax;
	};

	struct RotorDrag
	{
		double k_thrust_horz;
	};

	struct MsgTimeout
	{
		double state;
		double odom;
		double rc;
		double cmd;
		double imu;
		double bat;
	};

	struct ThrustMapping
	{
		double hover_percentage;
		double thrust_upper_bound;
		double thrust_lower_bound;
	};

	struct RCReverse
	{
		bool roll;
		bool pitch;
		bool yaw;
		bool throttle;
	};

	struct AutoTakeoffLand
	{
		bool enable;
		bool enable_auto_arm;
		double height;
		double speed;
	};
    Gain gain{};
    RotorDrag rt_drag{};
    MsgTimeout msg_timeout{};
    ThrustMapping thr_map{};
    RCReverse rc_reverse{};
    AutoTakeoffLand takeoff_land{};
    MpcConfig mpc;
    Eigen::Vector3d kp, kv, kr, drag;
    std::string mode;
    double ctrl_freq_max, mass, max_manual_vel, max_angle;
    static constexpr double gra = 9.81;
    bool require_rc, use_bodyrate_ctrl, body_velocity;
    explicit Parameter_t(rclcpp::Node &node);
};
#endif
