#include "input.h"


RC_Data_t::RC_Data_t()
{
    rcv_stamp = rclcpp::Time(0);

    last_mode = -1.0;
    last_gear = -1.0;

    // Parameter initilation is very important in RC-Free usage!
    is_hover_mode = true;
    enter_hover_mode = false;
    is_command_mode = true;
    enter_command_mode = false;
    toggle_reboot = false;
    for (int i = 0; i < 4; ++i)
    {
        ch[i] = 0.0;
    }
}

void RC_Data_t::feed(mavros_msgs::msg::RCIn::ConstSharedPtr pMsg)
{
    if (pMsg->channels.size() < 9) return;
    msg = *pMsg;
    rcv_stamp = rclcpp::Clock().now();

    for (int i = 0; i < 4; i++)
    {
        ch[i] = ((double)msg.channels[i] - 1500.0) / 500.0;
        if (ch[i] > DEAD_ZONE)
            ch[i] = (ch[i] - DEAD_ZONE) / (1 - DEAD_ZONE);
        else if (ch[i] < -DEAD_ZONE)
            ch[i] = (ch[i] + DEAD_ZONE) / (1 - DEAD_ZONE);
        else
            ch[i] = 0.0;
    }

    mode = ((double)msg.channels[8] - 1000.0) / 1000.0;
    gear = ((double)msg.channels[5] - 1000.0) / 1000.0;
    reboot_cmd = ((double)msg.channels[7] - 1000.0) / 1000.0;

    check_validity();

    if (!have_init_last_mode)
    {
        have_init_last_mode = true;
        last_mode = mode;
    }
    if (!have_init_last_gear)
    {
        have_init_last_gear = true;
        last_gear = gear;
    }
    if (!have_init_last_reboot_cmd)
    {
        have_init_last_reboot_cmd = true;
        last_reboot_cmd = reboot_cmd;
    }

    // 1
    if (last_mode < API_MODE_THRESHOLD_VALUE && mode > API_MODE_THRESHOLD_VALUE)
        enter_hover_mode = true;
    else if (mode <= API_MODE_THRESHOLD_VALUE)
        enter_hover_mode = false; // latch a rising edge until process() consumes it

    if (mode > API_MODE_THRESHOLD_VALUE)
        is_hover_mode = true;
    else
        is_hover_mode = false;

    // 2
    if (is_hover_mode)
    {
        if (last_gear < GEAR_SHIFT_VALUE && gear > GEAR_SHIFT_VALUE)
            enter_command_mode = true;
        else if (gear < GEAR_SHIFT_VALUE)
            enter_command_mode = false;

        if (gear > GEAR_SHIFT_VALUE)
            is_command_mode = true;
        else
            is_command_mode = false;
    }

    // 3
    if (!is_hover_mode && !is_command_mode)
    {
        if (last_reboot_cmd < REBOOT_THRESHOLD_VALUE && reboot_cmd > REBOOT_THRESHOLD_VALUE)
            toggle_reboot = true;
        else
            toggle_reboot = false;
    }
    else
        toggle_reboot = false;


    last_mode = mode;
    last_gear = gear;
    last_reboot_cmd = reboot_cmd;
}

void RC_Data_t::check_validity()
{
    if (mode >= -1.1 && mode <= 1.1 && gear >= -1.1 && gear <= 1.1 && reboot_cmd >= -1.1 && reboot_cmd <= 1.1)
    {
        // pass
    }
    else
    {
        RCLCPP_ERROR(rclcpp::get_logger("factor_mpc"), "RC data validity check fail. mode=%f, gear=%f, reboot_cmd=%f", mode, gear, reboot_cmd);
    }
}

bool RC_Data_t::check_centered()
{
    for (double stick : ch)
        if (std::abs(stick) >= 1e-5) return false;
    return true;
}

Odom_Data_t::Odom_Data_t()
{
    rcv_stamp = rclcpp::Time(0);
    q.setIdentity();
    recv_new_msg = false;
};

void Odom_Data_t::feed(nav_msgs::msg::Odometry::ConstSharedPtr pMsg)
{
    const auto &o = pMsg->pose.pose.orientation;
    const auto &pos = pMsg->pose.pose.position;
    const auto &vel = pMsg->twist.twist.linear;
    if (!Eigen::Vector3d(pos.x,pos.y,pos.z).allFinite() ||
        !Eigen::Vector3d(vel.x,vel.y,vel.z).allFinite() ||
        !(std::abs(Eigen::Quaterniond(o.w,o.x,o.y,o.z).norm()-1) < 0.1)) return;

    rclcpp::Time now = rclcpp::Clock().now();

    msg = *pMsg;
    rcv_stamp = now;
    recv_new_msg = true;

    const auto &pose = msg.pose.pose;
    const auto &twist = msg.twist.twist;
    p << pose.position.x, pose.position.y, pose.position.z;
    q.coeffs() << pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w;
    v << twist.linear.x, twist.linear.y, twist.linear.z;
    w << twist.angular.x, twist.angular.y, twist.angular.z;
    q.normalize();
    if (body_velocity) v = q * v;

    // Estimate slow velocity disagreement while preserving fast twist changes.
    // Use measurement time. Clear the estimate across gaps or position resets.
    if (velocity_correction_tau > 0.0) {
        const auto stamp = rclcpp::Time(msg.header.stamp).nanoseconds();
        const double dt = (stamp - previous_stamp) * 1e-9;
        const Eigen::Vector3d residual = p - previous_position - v * dt;
        if (previous_stamp > 0 && dt > 0 && dt < 0.1 && residual.norm() < 0.12) {
            velocity_correction += (residual - dt * velocity_correction) /
                                   (velocity_correction_tau + dt);
            if (velocity_correction.norm() > 0.8)
                velocity_correction = 0.8 * velocity_correction.normalized();
        } else {
            velocity_correction.setZero();
        }
        previous_position = p;
        previous_stamp = stamp;
        v += velocity_correction;
    }

    static int one_min_count = 9999;
    static rclcpp::Time last_clear_count_time = rclcpp::Time(0.0);
    if ( (now - last_clear_count_time).seconds() > 1.0 )
    {
        if ( one_min_count < 90 )
        {
            RCLCPP_WARN(rclcpp::get_logger("factor_mpc"), "ODOM frequency seems lower than 100Hz, which is too low!");
        }
        one_min_count = 0;
        last_clear_count_time = now;
    }
    one_min_count ++;
}

Imu_Datas_t::Imu_Datas_t()
{
}

void Imu_Datas_t::feed(sensor_msgs::msg::Imu::ConstSharedPtr pMsg)
{
    rclcpp::Time now = rclcpp::Clock().now();

    msg = *pMsg;
    rclcpp::Time rcv_stamp = now;
    rcv_stampv.push_back(rcv_stamp);

    Eigen::Vector3d w, a;
    w(0) = msg.angular_velocity.x;
    w(1) = msg.angular_velocity.y;
    w(2) = msg.angular_velocity.z;

    a(0) = msg.linear_acceleration.x;
    a(1) = msg.linear_acceleration.y;
    a(2) = msg.linear_acceleration.z;

    wv.push_back(w);
    av.push_back(a);

    // check the frequency
    static int one_min_count = 9999;
    static rclcpp::Time last_clear_count_time = rclcpp::Time(0.0);
    if ( (now - last_clear_count_time).seconds() > 1.0 )
    {
        if ( one_min_count < 100 )
        {
            RCLCPP_WARN(rclcpp::get_logger("factor_mpc"), "IMU frequency seems lower than 100Hz, which is too low!");
        }
        one_min_count = 0;
        last_clear_count_time = now;
    }
    one_min_count ++;
}

Imu_Data_t::Imu_Data_t()
{
    rcv_stamp = rclcpp::Time(0);
}

void Imu_Data_t::feed(sensor_msgs::msg::Imu::ConstSharedPtr pMsg)
{
    rclcpp::Time now = rclcpp::Clock().now();

    msg = *pMsg;
    rcv_stamp = now;

    w(0) = msg.angular_velocity.x;
    w(1) = msg.angular_velocity.y;
    w(2) = msg.angular_velocity.z;

    a(0) = msg.linear_acceleration.x;
    a(1) = msg.linear_acceleration.y;
    a(2) = msg.linear_acceleration.z;

    q.x() = msg.orientation.x;
    q.y() = msg.orientation.y;
    q.z() = msg.orientation.z;
    q.w() = msg.orientation.w;

    // check the frequency
    static int one_min_count = 9999;
    static rclcpp::Time last_clear_count_time = rclcpp::Time(0.0);
    if ( (now - last_clear_count_time).seconds() > 1.0 )
    {
        if ( one_min_count < 100 )
        {
            RCLCPP_WARN(rclcpp::get_logger("factor_mpc"), "IMU frequency seems lower than 100Hz, which is too low!");
        }
        one_min_count = 0;
        last_clear_count_time = now;
    }
    one_min_count ++;
}

State_Data_t::State_Data_t()
{
}

void State_Data_t::feed(mavros_msgs::msg::State::ConstSharedPtr pMsg)
{

    rcv_stamp = rclcpp::Clock().now();
    current_state = *pMsg;
}

ExtendedState_Data_t::ExtendedState_Data_t()
{
}

void ExtendedState_Data_t::feed(mavros_msgs::msg::ExtendedState::ConstSharedPtr pMsg)
{
    current_extended_state = *pMsg;
}

Command_Data_t::Command_Data_t()
{
    rcv_stamp = rclcpp::Time(0);
}

void Command_Data_t::feed(factor_mpc_ctrl::msg::PositionCommand::ConstSharedPtr pMsg)
{

    if (pMsg->has_control) {
        const auto &rates = pMsg->body_rates;
        if (!std::isfinite(pMsg->thrust_per_mass) || pMsg->thrust_per_mass < 0 ||
            !std::isfinite(rates.x) || !std::isfinite(rates.y) || !std::isfinite(rates.z)) {
            RCLCPP_WARN(rclcpp::get_logger("factor_mpc"), "Ignoring invalid reference control");
            return;
        }
    }
    if (pMsg->has_orientation) {
        const auto &q = pMsg->orientation;
        const double norm2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
        if (!std::isfinite(norm2) || norm2 < 1e-12) {
            RCLCPP_WARN(rclcpp::get_logger("factor_mpc"), "Ignoring invalid command quaternion");
            return;
        }
    }
    msg = *pMsg;
    rcv_stamp = rclcpp::Clock().now();

    p(0) = msg.position.x;
    p(1) = msg.position.y;
    p(2) = msg.position.z;

    v(0) = msg.velocity.x;
    v(1) = msg.velocity.y;
    v(2) = msg.velocity.z;

    a(0) = msg.acceleration.x;
    a(1) = msg.acceleration.y;
    a(2) = msg.acceleration.z;

    j(0) = msg.jerk.x;
    j(1) = msg.jerk.y;
    j(2) = msg.jerk.z;

    w(0) = msg.kx[0];
    w(1) = msg.kx[1];
    w(2) = msg.kx[2];

    r(0) = msg.kv[0];
    r(1) = msg.kv[1];
    r(2) = msg.kv[2];

    yaw = std::remainder(msg.yaw, 2*M_PI);
    yaw_rate = msg.yaw_dot;
}

Battery_Data_t::Battery_Data_t()
{
    rcv_stamp = rclcpp::Time(0);
}

void Battery_Data_t::feed(sensor_msgs::msg::BatteryState::ConstSharedPtr pMsg)
{

    msg = *pMsg;
    rcv_stamp = rclcpp::Clock().now();

    double voltage = 0;
    for (size_t i = 0; i < pMsg->cell_voltage.size(); ++i)
    {
        voltage += pMsg->cell_voltage[i];
    }
    volt = 0.8 * volt + 0.2 * voltage; // Naive LPF, cell_voltage has a higher frequency

    percentage = pMsg->percentage;

    static rclcpp::Time last_print_t = rclcpp::Time(0);
    if (percentage > 0.05)
    {
        if ((rcv_stamp - last_print_t).seconds() > 10)
        {
            RCLCPP_INFO(rclcpp::get_logger("factor_mpc"), "[FactorMPC] Voltage=%.3f, percentage=%.3f", volt, percentage);
            last_print_t = rcv_stamp;
        }
    }
    else
    {
        if ((rcv_stamp - last_print_t).seconds() > 1)
        {
            last_print_t = rcv_stamp;
        }
    }
}

Takeoff_Land_Data_t::Takeoff_Land_Data_t()
{
    rcv_stamp = rclcpp::Time(0);
}

void Takeoff_Land_Data_t::feed(factor_mpc_ctrl::msg::TakeoffLand::ConstSharedPtr pMsg)
{
    msg = *pMsg;
    rcv_stamp = rclcpp::Clock().now();

    triggered = true;
    takeoff_land_cmd = pMsg->takeoff_land_cmd;
}

