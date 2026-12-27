#include "PX4CtrlFSM.h"

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("factor_mpc");
    Parameter_t param(*node);
    Controller controller(param);
    PX4CtrlFSM fsm(param, controller);
    fsm.node = node;
    fsm.odom_data.body_velocity = param.body_velocity;
    fsm.odom_data.velocity_correction_tau =
        node->declare_parameter("control.velocity_correction_tau_s", 0.0);
    if (!(fsm.odom_data.velocity_correction_tau >= 0.0))
        throw std::invalid_argument("Negative velocity correction time constant");

    std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions;
    auto subscribe = [&](const char *topic, auto &data, auto *message) {
        using T = std::remove_pointer_t<decltype(message)>;
        subscriptions.push_back(node->create_subscription<T>(topic, rclcpp::SensorDataQoS(),
            [&data](typename T::ConstSharedPtr msg) { data.feed(msg); }));
    };
    subscribe("/mavros/state", fsm.state_data, &fsm.state_data.current_state);
    subscribe("/mavros/extended_state", fsm.extended_state_data, &fsm.extended_state_data.current_extended_state);
    subscribe("/vicon/odom", fsm.odom_data, &fsm.odom_data.msg);
    subscribe("/position_cmd", fsm.cmd_data, &fsm.cmd_data.msg);
    subscribe("/mavros/imu/data", fsm.imu_data, &fsm.imu_data.msg);
    if (param.require_rc) subscribe("/mavros/rc/in", fsm.rc_data, &fsm.rc_data.msg);
    subscribe("/mavros/battery", fsm.bat_data, &fsm.bat_data.msg);
    subscribe("/takeoff_land", fsm.takeoff_land_data, &fsm.takeoff_land_data.msg);

    fsm.ctrl_FCU_pub = node->create_publisher<mavros_msgs::msg::AttitudeTarget>("/mavros/setpoint_raw/attitude", 10);
    fsm.traj_start_trig_pub = node->create_publisher<geometry_msgs::msg::PoseStamped>("/traj_start_trigger", 10);
    fsm.debug_pub = node->create_publisher<Controller::Debug>("/debugPx4ctrl", 10);
    fsm.set_FCU_mode_srv = node->create_client<mavros_msgs::srv::SetMode>("/mavros/set_mode");
    fsm.arming_client_srv = node->create_client<mavros_msgs::srv::CommandBool>("/mavros/cmd/arming");
    fsm.reboot_FCU_srv = node->create_client<mavros_msgs::srv::CommandLong>("/mavros/cmd/command");

    rclcpp::WallRate rate(param.ctrl_freq_max);
    RCLCPP_INFO(node->get_logger(), "Waiting for FCU and sensors (%s)", param.mode.c_str());
    while (rclcpp::ok()) {
        rclcpp::spin_some(node);
        if (fsm.odom_data.recv_new_msg && fsm.imu_data.rcv_stamp.nanoseconds())
            fsm.process();
        try {
            rate.sleep();
        } catch (const std::runtime_error &) {
            if (rclcpp::ok()) throw;
            break;  // SIGINT during the last control cycle
        }
    }
    rclcpp::shutdown();
}
