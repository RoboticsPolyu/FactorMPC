#pragma once
#include "type.h"
#include <factor_mpc_ctrl/msg/px4ctrl_debug.hpp>
#include <gtsam/geometry/Rot3.h>
#include <queue>
#include <fstream>

class Controller {
public:
    explicit Controller(Parameter_t &param) : param_(param) {
        resetThrustMapping();
    }
    using Debug = factor_mpc_ctrl::msg::Px4ctrlDebug;
    Debug calculateControl(const Desired_State_t &, const Odom_Data_t &, const Imu_Data_t &, Controller_Output_t &, bool tracking);
    bool estimateThrustModel(const Eigen::Vector3d &, const Parameter_t &);
    void resetThrustMapping();
private:
    Parameter_t param_;
    Solve solve;
    std::vector<Desired_State_t> des_data_v_;
    bool mpc_active_ = false;
    Eigen::Vector4d last_u_ = Eigen::Vector4d::Zero();
    std::ofstream log_;
    Debug debug_msg_;
    std::queue<std::pair<rclcpp::Time, double>> timed_thrust_;
    static constexpr double rho2_ = 0.998;
    double thr2acc_, P_;
    double limit_value(double, double, double);
    Eigen::Vector3d limit_err(Eigen::Vector3d, double);
    double computeDesiredCollectiveThrustSignal(const Eigen::Vector3d &, const Eigen::Vector3d &);
};
