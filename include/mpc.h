#pragma once
#include <Eigen/Geometry>
#include <functional>
#include <vector>
struct Desired_State_t;
struct MpcConfig {
    double dt;
    int horizon_steps;
    int optimizer_iterations;
    double linear_drag_per_s;
    Eigen::Vector4d control_min;
    Eigen::Vector4d control_max;
    double initial_pose_sigma;
    double initial_velocity_sigma;
    double terminal_position_sigma;
    double terminal_rotation_sigma;
    double terminal_rotation_sigma_z;
    double terminal_velocity_sigma;
    double terminal_position_sigma_end;
    double terminal_rotation_sigma_end;
    double terminal_rotation_sigma_z_end;
    double terminal_velocity_sigma_end;
    double specific_force_sigma;
    double angular_rate_sigma;
    double control_smoothness_sigma;
};
using Solve = std::function<Eigen::Vector4d(const Eigen::Vector3d &, const Eigen::Quaterniond &,
    const Eigen::Vector3d &, const std::vector<Desired_State_t> &, bool)>;
Solve make_solver(const MpcConfig &config);
