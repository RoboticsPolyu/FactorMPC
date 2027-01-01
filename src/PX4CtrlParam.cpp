#include "PX4CtrlParam.h"
#include <cmath>
#include <rclcpp/rclcpp.hpp>

Parameter_t::Parameter_t(rclcpp::Node &node)
{
    auto vector3 = [&](const char *key, std::vector<double> defaults) -> Eigen::Vector3d {
        auto v = node.declare_parameter(key, defaults);
        if (v.size() != 3) throw std::invalid_argument(key);
        return Eigen::Map<Eigen::Vector3d>(v.data());
    };
    auto vector4 = [&](const char *key, std::vector<double> defaults) -> Eigen::Vector4d {
        auto v = node.declare_parameter(key, defaults);
        if (v.size() != 4) throw std::invalid_argument(key);
        return Eigen::Map<Eigen::Vector4d>(v.data());
    };
    ctrl_freq_max = node.declare_parameter("control.frequency_hz", 100.0);
    mode = node.declare_parameter("control.mode", std::string("mpc"));
    mass = node.declare_parameter("control.mass_kg", 0.908);
    max_manual_vel = node.declare_parameter("control.max_manual_speed_mps", 1.0);
    max_angle = node.declare_parameter("control.max_tilt_deg", 80.0);
    use_bodyrate_ctrl = node.declare_parameter("control.body_rate_control", true);
    body_velocity = node.declare_parameter("control.body_frame_velocity", false);
    require_rc = node.declare_parameter("rc.required", true);
    rc_reverse.roll = node.declare_parameter("rc.reverse_roll", false);
    rc_reverse.pitch = node.declare_parameter("rc.reverse_pitch", true);
    rc_reverse.yaw = node.declare_parameter("rc.reverse_yaw", true);
    rc_reverse.throttle = node.declare_parameter("rc.reverse_throttle", true);
    takeoff_land.enable = node.declare_parameter("takeoff_land.enabled", true);
    takeoff_land.enable_auto_arm = node.declare_parameter("takeoff_land.auto_arm", false);
    takeoff_land.height = node.declare_parameter("takeoff_land.height_m", 0.5);
    takeoff_land.speed = node.declare_parameter("takeoff_land.speed_mps", 0.05);
    thr_map.hover_percentage = node.declare_parameter("thrust.hover_fraction", 0.23);
    thr_map.thrust_lower_bound = node.declare_parameter("thrust.min_fraction", 0.0);
    thr_map.thrust_upper_bound = node.declare_parameter("thrust.max_fraction", 0.60);
    msg_timeout.state = node.declare_parameter("timeout.state_s", 3.0);
    msg_timeout.odom = node.declare_parameter("timeout.odometry_s", 0.5);
    msg_timeout.cmd = node.declare_parameter("timeout.command_s", 0.1);
    msg_timeout.imu = node.declare_parameter("timeout.imu_s", 0.5);
    msg_timeout.bat = node.declare_parameter("timeout.battery_s", 0.5);
    msg_timeout.rc = node.declare_parameter("timeout.rc_s", 0.5);
    kp = vector3("dfbc.position_gain", {8.0, 8.0, 10.0});
    kv = vector3("dfbc.velocity_gain", {4.0, 4.0, 6.0});
    kr = vector3("dfbc.attitude_gain", {6.0, 6.0, 4.0});
    gain.PErrMax = node.declare_parameter("dfbc.max_position_error_m", 0.5);
    gain.VErrMax = node.declare_parameter("dfbc.max_velocity_error_mps", 1.0);
    drag = vector3("dfbc.rotor_drag", {0.0, 0.0, 0.0});
    rt_drag.k_thrust_horz = node.declare_parameter("dfbc.horizontal_thrust_loss", 0.0);
    mpc.horizon_steps = node.declare_parameter("mpc.horizon_steps", 12);
    mpc.optimizer_iterations = node.declare_parameter("mpc.optimizer_iterations", 3);
    mpc.linear_drag_per_s = node.declare_parameter("mpc.linear_drag_per_s", 0.0);
    if (!std::isfinite(mpc.linear_drag_per_s) || mpc.linear_drag_per_s < 0)
        throw std::invalid_argument("mpc.linear_drag_per_s");
    mpc.control_min = vector4("mpc.control_min", {0.81, -3.0, -3.0, -1.0});
    mpc.control_max = vector4("mpc.control_max", {19.81, 3.0, 3.0, 1.0});
    mpc.initial_pose_sigma = node.declare_parameter("mpc.initial_pose_sigma", 1.0e-3);
    if (!(mpc.initial_pose_sigma > 0)) throw std::invalid_argument("mpc.initial_pose_sigma");
    mpc.initial_velocity_sigma = node.declare_parameter("mpc.initial_velocity_sigma", 1.0e-3);
    if (!(mpc.initial_velocity_sigma > 0)) throw std::invalid_argument("mpc.initial_velocity_sigma");
    auto positive_sigma = [&node](const std::string &name, double fallback) {
        const double value = node.declare_parameter(name, fallback);
        if (!std::isfinite(value) || value <= 0) throw std::invalid_argument(name);
        return value;
    };
    mpc.terminal_position_sigma = positive_sigma("mpc.terminal_position_sigma", 0.018);
    mpc.terminal_rotation_sigma = positive_sigma("mpc.terminal_rotation_sigma", 0.15);
    mpc.terminal_rotation_sigma_z = positive_sigma("mpc.terminal_rotation_sigma_z", mpc.terminal_rotation_sigma);
    mpc.terminal_velocity_sigma = positive_sigma("mpc.terminal_velocity_sigma", 0.16);
    mpc.terminal_position_sigma_end = positive_sigma("mpc.terminal_position_sigma_end", mpc.terminal_position_sigma);
    mpc.terminal_rotation_sigma_end = positive_sigma("mpc.terminal_rotation_sigma_end", mpc.terminal_rotation_sigma);
    mpc.terminal_rotation_sigma_z_end = positive_sigma("mpc.terminal_rotation_sigma_z_end", mpc.terminal_rotation_sigma_z);
    mpc.terminal_velocity_sigma_end = positive_sigma("mpc.terminal_velocity_sigma_end", mpc.terminal_velocity_sigma);
    mpc.specific_force_sigma = node.declare_parameter("mpc.specific_force_sigma", 0.35);
    if (!(mpc.specific_force_sigma > 0)) throw std::invalid_argument("mpc.specific_force_sigma");
    mpc.angular_rate_sigma = node.declare_parameter("mpc.angular_rate_sigma", 0.075);
    if (!(mpc.angular_rate_sigma > 0)) throw std::invalid_argument("mpc.angular_rate_sigma");
    mpc.control_smoothness_sigma = node.declare_parameter("mpc.control_smoothness_sigma", 1.0);
    if (!(mpc.control_smoothness_sigma > 0)) throw std::invalid_argument("mpc.control_smoothness_sigma");

    if ((mode != "mpc" && mode != "dfbc") || (mode == "mpc" && !use_bodyrate_ctrl) ||
        !(msg_timeout.state > 0 && msg_timeout.odom > 0 && msg_timeout.imu > 0 &&
          msg_timeout.cmd > 0 && msg_timeout.rc > 0 && msg_timeout.bat > 0 &&
          mpc.control_min.allFinite() && mpc.control_max.allFinite() &&
          ctrl_freq_max > 0 && mass > 0 && max_angle > 0 && max_angle < 90 &&
          takeoff_land.height > 0 && takeoff_land.speed > 0 &&
          thr_map.thrust_lower_bound >= 0 && thr_map.thrust_upper_bound <= 1 &&
          thr_map.thrust_lower_bound < thr_map.hover_percentage &&
          thr_map.hover_percentage < thr_map.thrust_upper_bound &&
          mpc.horizon_steps >= 1 && mpc.horizon_steps <= 80 && mpc.optimizer_iterations > 0 &&
          (mpc.control_min.array() < mpc.control_max.array()).all()))
        throw std::invalid_argument("Invalid controller configuration");
    max_angle *= M_PI / 180.0;
    mpc.dt = 1.0 / ctrl_freq_max;
}
