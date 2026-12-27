#include "PX4CtrlFSM.h"

using namespace std;


PX4CtrlFSM::PX4CtrlFSM(Parameter_t &param_, Controller &controller_) : param(param_), controller(controller_) /*, thrust_curve(thrust_curve_)*/
{
	state = MANUAL_CTRL;
	hover_pose.setZero();
}

/*
        Finite State Machine

	      system start
	            |
	            |
	            v
	----- > MANUAL_CTRL <-----------------
	|         ^   |    \                 |
	|         |   |     \                |
	|         |   |      > AUTO_TAKEOFF  |
	|         |   |        /             |
	|         |   |       /              |
	|         |   |      /               |
	|         |   v     /                |
	|       AUTO_HOVER <                 |
	|         ^   |  \  \                |
	|         |   |   \  \               |
	|         |	  |    > AUTO_LAND -------
	|         |   |
	|         |   v
	-------- CMD_CTRL

*/
void PX4CtrlFSM::process()
{
	rclcpp::Time now_time = rclcpp::Clock().now();
	Controller_Output_t thr_bodyrate_u;
	Desired_State_t des(odom_data);


    const auto &_state = odom_data;
    const auto &_imu_data = imu_data;
    bool rotor_low_speed_during_land = false;
    if (!state_data.current_state.connected ||
        (now_time - state_data.rcv_stamp).seconds() >= param.msg_timeout.state ||
        !odom_is_received(now_time, _state) ||
        !imu_is_received(now_time) || (param.require_rc && !rc_is_received(now_time))) {
        if (state != MANUAL_CTRL) toggle_offboard_mode(false);
        state = MANUAL_CTRL;
        rc_data.enter_hover_mode = rc_data.toggle_reboot = takeoff_land_data.triggered = false;
        return;
    }

	// STEP1: state machine runs
	switch (state)
	{
	case MANUAL_CTRL:
	{
		if (rc_data.enter_hover_mode) // Try to jump to AUTO_HOVER
		{
			if (!odom_is_received(now_time, _state))
			{
				RCLCPP_ERROR(rclcpp::get_logger("factor_mpc"), "[FactorMPC] Reject AUTO_HOVER(L2). No odom!");
				break;
			}
			if (cmd_is_received(now_time))
			{
				RCLCPP_ERROR(rclcpp::get_logger("factor_mpc"), "[FactorMPC] Reject AUTO_HOVER(L2). You are sending commands before toggling into AUTO_HOVER, which is not allowed. Stop sending commands now!");
				break;
			}
			if (_state.v.norm() > 3.0)
			{
				RCLCPP_ERROR(rclcpp::get_logger("factor_mpc"), "[FactorMPC] Reject AUTO_HOVER(L2). Odom_Vel=%fm/s, which seems that the locolization module goes wrong!", _state.v.norm());
				break;
			}

			state = AUTO_HOVER;
			controller.resetThrustMapping();
			set_hov_with_odom(_state);
			if (!toggle_offboard_mode(true)) { state = MANUAL_CTRL; break; }

			RCLCPP_INFO(rclcpp::get_logger("factor_mpc"), "\033[32m[FactorMPC] MANUAL_CTRL(L1) --> AUTO_HOVER(L2)\033[32m");
		}
		else if (param.takeoff_land.enable && takeoff_land_data.triggered && takeoff_land_data.takeoff_land_cmd == factor_mpc_ctrl::msg::TakeoffLand::TAKEOFF) // Try to jump to AUTO_TAKEOFF
		{
			if (!odom_is_received(now_time, _state))
			{
				RCLCPP_ERROR(rclcpp::get_logger("factor_mpc"), "[FactorMPC] Reject AUTO_TAKEOFF. No odom!");
				break;
			}
			if (cmd_is_received(now_time))
			{
				RCLCPP_ERROR(rclcpp::get_logger("factor_mpc"), "[FactorMPC] Reject AUTO_TAKEOFF. You are sending commands before toggling into AUTO_TAKEOFF, which is not allowed. Stop sending commands now!");
				break;
			}
			if (_state.v.norm() > 0.1)
			{
				RCLCPP_ERROR(rclcpp::get_logger("factor_mpc"), "[FactorMPC] Reject AUTO_TAKEOFF. Odom_Vel=%fm/s, non-static takeoff is not allowed!", _state.v.norm());
				break;
			}
			if (!get_landed())
			{
				RCLCPP_ERROR(rclcpp::get_logger("factor_mpc"), "[FactorMPC] Reject AUTO_TAKEOFF. land detector says that the drone is not landed now!");
				break;
			}
			if (rc_is_received(now_time)) // Check this only if RC is connected.
			{
				if (!rc_data.is_hover_mode || !rc_data.is_command_mode || !rc_data.check_centered())
				{
					RCLCPP_ERROR(rclcpp::get_logger("factor_mpc"), "[FactorMPC] Reject AUTO_TAKEOFF. If you have your RC connected, keep its switches at \"auto hover\" and \"command control\" states, and all sticks at the center, then takeoff again.");
					break;
				}
			}

			state = AUTO_TAKEOFF;
			controller.resetThrustMapping();
			set_start_pose_for_takeoff_land(_state);
			if (!toggle_offboard_mode(true)) { state = MANUAL_CTRL; break; }				  // toggle on offboard before arm
			for (int i = 0; i < 10 && rclcpp::ok(); ++i) // wait for 0.1 seconds to allow mode change by FMU // mark
			{
				rclcpp::sleep_for(std::chrono::milliseconds(10));
				rclcpp::spin_some(node);
			}
			if (param.takeoff_land.enable_auto_arm)
			{
				if (state_data.current_state.mode != "OFFBOARD" ||
                (param.require_rc && (!rc_is_received(rclcpp::Clock().now()) ||
                    !rc_data.is_hover_mode || !rc_data.is_command_mode || !rc_data.check_centered())) ||
                !toggle_arm_disarm(true)) {
                toggle_offboard_mode(false);
                state = MANUAL_CTRL;
                break;
            }
			}
			takeoff_land.toggle_takeoff_land_time = now_time;

			RCLCPP_INFO(rclcpp::get_logger("factor_mpc"), "\033[32m[FactorMPC] MANUAL_CTRL(L1) --> AUTO_TAKEOFF\033[32m");
		}

		if (rc_data.toggle_reboot) // Try to reboot. EKF2 based PX4 FCU requires reboot when its state estimator goes wrong.
		{
			if (state_data.current_state.armed)
			{
				RCLCPP_ERROR(rclcpp::get_logger("factor_mpc"), "[FactorMPC] Reject reboot! Disarm the drone first!");
				break;
			}
			reboot_FCU();
		}

		break;
	}

	case AUTO_HOVER:
	{
		if (!rc_data.is_hover_mode || !odom_is_received(now_time, _state))
		{
			state = MANUAL_CTRL;
			toggle_offboard_mode(false);

			RCLCPP_WARN(rclcpp::get_logger("factor_mpc"), "[FactorMPC] AUTO_HOVER(L2) --> MANUAL_CTRL(L1)");
		}
		else if (rc_data.is_command_mode && cmd_is_received(now_time))
		{
			if (state_data.current_state.mode == "OFFBOARD")
			{
				state = CMD_CTRL;
				des = get_cmd_des();
				RCLCPP_INFO(rclcpp::get_logger("factor_mpc"), "\033[32m[FactorMPC] AUTO_HOVER(L2) --> CMD_CTRL(L3)\033[32m");
			}
		}
		else if (takeoff_land_data.triggered && takeoff_land_data.takeoff_land_cmd == factor_mpc_ctrl::msg::TakeoffLand::LAND)
		{

			state = AUTO_LAND;
			set_start_pose_for_takeoff_land(_state);

			RCLCPP_INFO(rclcpp::get_logger("factor_mpc"), "\033[32m[FactorMPC] AUTO_HOVER(L2) --> AUTO_LAND\033[32m");
		}
		else
		{
			set_hov_with_rc();
			des = get_hover_des();
			if ((rc_data.enter_command_mode) ||
				(takeoff_land.delay_trigger.first && now_time > takeoff_land.delay_trigger.second))
			{
				takeoff_land.delay_trigger.first = false;
				publish_trigger(_state.msg);
				RCLCPP_INFO(rclcpp::get_logger("factor_mpc"), "\033[32m[FactorMPC] TRIGGER sent, allow user command.\033[32m");
			}

			// cout << "des.p=" << des.p.transpose() << endl;
		}

		break;
	}

	case CMD_CTRL:
	{
		if (!rc_data.is_hover_mode || !odom_is_received(now_time, _state))
		{
			state = MANUAL_CTRL;
			toggle_offboard_mode(false);

			RCLCPP_WARN(rclcpp::get_logger("factor_mpc"), "[FactorMPC] From CMD_CTRL(L3) to MANUAL_CTRL(L1)!");
		}
		else if (!rc_data.is_command_mode || !cmd_is_received(now_time))
		{
			state = AUTO_HOVER;
			set_hov_with_odom(_state);
			des = get_hover_des();
			RCLCPP_INFO(rclcpp::get_logger("factor_mpc"), "[FactorMPC] From CMD_CTRL(L3) to AUTO_HOVER(L2)!");
		}
		else
		{
			des = get_cmd_des();
		}

		if (takeoff_land_data.triggered && takeoff_land_data.takeoff_land_cmd == factor_mpc_ctrl::msg::TakeoffLand::LAND)
		{
			RCLCPP_ERROR(rclcpp::get_logger("factor_mpc"), "[FactorMPC] Reject AUTO_LAND, which must be triggered in AUTO_HOVER. \
					Stop sending control commands for longer than %fs to let JPCM return to AUTO_HOVER first.",
					  param.msg_timeout.cmd);
		}

		break;
	}

	case AUTO_TAKEOFF:
	{
		if ((now_time - takeoff_land.toggle_takeoff_land_time).seconds() < AutoTakeoffLand_t::MOTORS_SPEEDUP_TIME) // Wait for several seconds to warn prople.
		{
			des = get_rotor_speed_up_des(now_time);
		}
		else if (_state.p(2) >= (takeoff_land.start_pose(2) + param.takeoff_land.height)) // reach the desired height
		{
			state = AUTO_HOVER;
			set_hov_with_odom(_state);
			RCLCPP_INFO(rclcpp::get_logger("factor_mpc"), "\033[32m[FactorMPC] AUTO_TAKEOFF --> AUTO_HOVER(L2)\033[32m");

			takeoff_land.delay_trigger.first = true;
			takeoff_land.delay_trigger.second = now_time + rclcpp::Duration::from_seconds(AutoTakeoffLand_t::DELAY_TRIGGER_TIME);
		}
		else
		{
			des = get_takeoff_land_des(param.takeoff_land.speed);
		}

		break;
	}

	case AUTO_LAND:
	{
		if (!rc_data.is_hover_mode || !odom_is_received(now_time, _state))
		{
			state = MANUAL_CTRL;
			toggle_offboard_mode(false);

			RCLCPP_WARN(rclcpp::get_logger("factor_mpc"), "[FactorMPC] From AUTO_LAND to MANUAL_CTRL(L1)!");
		}
		else if (!rc_data.is_command_mode)
		{
			state = AUTO_HOVER;
			set_hov_with_odom(_state);
			des = get_hover_des();
			RCLCPP_INFO(rclcpp::get_logger("factor_mpc"), "[FactorMPC] From AUTO_LAND to AUTO_HOVER(L2)!");
		}
		else if (!get_landed())
		{
			des = get_takeoff_land_des(-param.takeoff_land.speed);
		}
		else
		{
			rotor_low_speed_during_land = true;

			static bool print_once_flag = true;
			if (print_once_flag)
			{
				RCLCPP_INFO(rclcpp::get_logger("factor_mpc"), "\033[32m[FactorMPC] Wait for abount 10s to let the drone arm.\033[32m");
				print_once_flag = false;
			}

			if (extended_state_data.current_extended_state.landed_state == mavros_msgs::msg::ExtendedState::LANDED_STATE_ON_GROUND) // PX4 allows disarm after this
			{
				static double last_trial_time = 0; // Avoid too frequent calls
				if (now_time.seconds() - last_trial_time > 1.0)
				{
					if (toggle_arm_disarm(false)) // disarm
					{
						print_once_flag = true;
						state = MANUAL_CTRL;
						toggle_offboard_mode(false); // toggle off offboard after disarm
						RCLCPP_INFO(rclcpp::get_logger("factor_mpc"), "\033[32m[FactorMPC] AUTO_LAND --> MANUAL_CTRL(L1)\033[32m");
					}

					last_trial_time = now_time.seconds();
				}
			}
		}

		break;
	}

	default:
		break;
	}

	// Eigen::Vector3d linear_acc
	//	= acc_data.acc + _state.q.inverse().toRotationMatrix()* Eigen::Vector3d(0, 0, param.gra);
	// imu_data.a = linear_acc;

	// STEP2: estimate thrust model
	if (state == AUTO_HOVER || state == CMD_CTRL)
	{
		// controller.estimateThrustModel(imu_data.a, bat_data.volt, param);
		controller.estimateThrustModel(_imu_data.a, param);
		// controller.set_hover_thrust(hover_thrust);
	}

	// STEP3: solve and update new control commands
	if (rotor_low_speed_during_land) // used at the start of auto takeoff
	{
		motors_idling(_imu_data, thr_bodyrate_u);
	}
	else
	{
        try {
            debug_msg = controller.calculateControl(des, _state, _imu_data, thr_bodyrate_u, state == CMD_CTRL);
            if (!std::isfinite(thr_bodyrate_u.thrust) || !thr_bodyrate_u.bodyrates.allFinite())
                throw std::runtime_error("Non-finite control");
        } catch (const std::exception &e) {
            RCLCPP_ERROR(node->get_logger(), "Control failed: %s", e.what());
            if (state != MANUAL_CTRL) toggle_offboard_mode(false);
            state = MANUAL_CTRL;
            controller.resetThrustMapping();
            rc_data.enter_hover_mode = takeoff_land_data.triggered = false;
            return;
        }
		debug_msg.header.stamp = now_time;
		debug_pub->publish(debug_msg);
	}

	// STEP4: publish control commands to mavros
	if (param.use_bodyrate_ctrl)
	{
		publish_bodyrate_ctrl(thr_bodyrate_u, now_time);
	}
	else
	{
		publish_attitude_ctrl(thr_bodyrate_u, now_time);
	}

	// STEP5: Detect if the drone has landed
	land_detector(state, des, _state);
	// cout << takeoff_land.landed << " ";
	// fflush(stdout);

	// STEP6: Clear flags beyound their lifetime
	rc_data.enter_hover_mode = false;
	rc_data.enter_command_mode = false;
	rc_data.toggle_reboot = false;
	takeoff_land_data.triggered = false;
}

void PX4CtrlFSM::motors_idling(const Imu_Data_t &imu, Controller_Output_t &thr_bodyrate_u)
{
	thr_bodyrate_u.q = imu.q;
	thr_bodyrate_u.bodyrates = Eigen::Vector3d::Zero();
	thr_bodyrate_u.thrust = 0.04;
}

void PX4CtrlFSM::land_detector(const State_t state, const Desired_State_t &des, const Odom_Data_t &odom)
{
	static State_t last_state = State_t::MANUAL_CTRL;
	if (last_state == State_t::MANUAL_CTRL && (state == State_t::AUTO_HOVER || state == State_t::AUTO_TAKEOFF))
	{
		takeoff_land.landed = false; // Always holds
	}
	last_state = state;

	if (state == State_t::MANUAL_CTRL && !state_data.current_state.armed)
	{
		takeoff_land.landed = true;
		return; // No need of other decisions
	}

	// land_detector parameters
	constexpr double POSITION_DEVIATION_C = -0.5; // Constraint 1: target position below real position for POSITION_DEVIATION_C meters.
	constexpr double VELOCITY_THR_C = 0.1;		  // Constraint 2: velocity below VELOCITY_MIN_C m/s.
	constexpr double TIME_KEEP_C = 3.0;			  // Constraint 3: Time(s) the Constraint 1&2 need to keep.

	static rclcpp::Time time_C12_reached; // time_Constraints12_reached
	static bool is_last_C12_satisfy;
	if (takeoff_land.landed)
	{
		time_C12_reached = rclcpp::Clock().now();
		is_last_C12_satisfy = false;
	}
	else
	{
		bool C12_satisfy = (des.p(2) - odom.p(2)) < POSITION_DEVIATION_C && odom.v.norm() < VELOCITY_THR_C;
		if (C12_satisfy && !is_last_C12_satisfy)
		{
			time_C12_reached = rclcpp::Clock().now();
		}
		else if (C12_satisfy && is_last_C12_satisfy)
		{
			if ((rclcpp::Clock().now() - time_C12_reached).seconds() > TIME_KEEP_C) //Constraint 3 reached
			{
				takeoff_land.landed = true;
			}
		}

		is_last_C12_satisfy = C12_satisfy;
	}
}

Desired_State_t PX4CtrlFSM::get_hover_des()
{
	Desired_State_t des;
	des.p = hover_pose.head<3>();
	des.v = Eigen::Vector3d::Zero();
	des.a = Eigen::Vector3d::Zero();
	des.j = Eigen::Vector3d::Zero();
	des.w = Eigen::Vector3d::Zero();
	des.yaw = hover_pose(3);
	des.yaw_rate = 0.0;
	gtsam::Rot3 rot = gtsam::Rot3::Yaw(des.yaw);
	des.q = rot.toQuaternion();
	des.rcv_stamp = rclcpp::Clock().now();
	return des;
}

Desired_State_t PX4CtrlFSM::get_cmd_des()
{
	Desired_State_t des;
	des.p = cmd_data.p;
	des.v = cmd_data.v;
	des.a = cmd_data.a;
	des.j = cmd_data.j;
	des.w = cmd_data.w;
	des.q = gtsam::Rot3::Expmap(cmd_data.r).toQuaternion();
	des.yaw = cmd_data.yaw;
	des.yaw_rate = cmd_data.yaw_rate;
	des.rcv_stamp = cmd_data.rcv_stamp;
	return des;
}

Desired_State_t PX4CtrlFSM::get_rotor_speed_up_des(const rclcpp::Time now)
{
	double delta_t = (now - takeoff_land.toggle_takeoff_land_time).seconds();
	double des_a_z = exp((delta_t - AutoTakeoffLand_t::MOTORS_SPEEDUP_TIME) * 6.0) * 7.0 - 7.0; // Parameters 6.0 and 7.0 are just heuristic values which result in a saticfactory curve.
	if (des_a_z > 0.1)
	{
		RCLCPP_ERROR(rclcpp::get_logger("factor_mpc"), "des_a_z > 0.1!, des_a_z=%f", des_a_z);
		des_a_z = 0.0;
	}

	Desired_State_t des;
	des.p = takeoff_land.start_pose.head<3>();
	des.v = Eigen::Vector3d::Zero();
	des.a = Eigen::Vector3d(0, 0, des_a_z);
	des.j = Eigen::Vector3d::Zero();
	des.yaw = takeoff_land.start_pose(3);
	des.yaw_rate = 0.0;

	return des;
}

Desired_State_t PX4CtrlFSM::get_takeoff_land_des(const double speed)
{
	rclcpp::Time now = rclcpp::Clock().now();
	double delta_t = (now - takeoff_land.toggle_takeoff_land_time).seconds() - (speed > 0 ? AutoTakeoffLand_t::MOTORS_SPEEDUP_TIME : 0); // speed > 0 means takeoff
	// takeoff_land.last_set_cmd_time = now;

	// takeoff_land.start_pose(2) += speed * delta_t;

	Desired_State_t des;
	des.p = takeoff_land.start_pose.head<3>() + Eigen::Vector3d(0, 0, speed * delta_t);
	des.v = Eigen::Vector3d(0, 0, speed);
	des.a = Eigen::Vector3d::Zero();
	des.j = Eigen::Vector3d::Zero();
	des.yaw = takeoff_land.start_pose(3);
	des.yaw_rate = 0.0;

	return des;
}

void PX4CtrlFSM::set_hov_with_odom(const Odom_Data_t &odom)
{
	hover_pose.head<3>() = odom.p;
	hover_pose(3) = get_yaw_from_quaternion(odom.q);

	last_set_hover_pose_time = rclcpp::Clock().now();
}

void PX4CtrlFSM::set_hov_with_rc()
{
	rclcpp::Time now = rclcpp::Clock().now();
	double delta_t = (now - last_set_hover_pose_time).seconds();
	last_set_hover_pose_time = now;

	hover_pose(0) += rc_data.ch[1] * param.max_manual_vel * delta_t * (param.rc_reverse.pitch ? 1 : -1);
	hover_pose(1) += rc_data.ch[0] * param.max_manual_vel * delta_t * (param.rc_reverse.roll ? 1 : -1);
	hover_pose(2) += rc_data.ch[2] * param.max_manual_vel * delta_t * (param.rc_reverse.throttle ? 1 : -1);
	hover_pose(3) += rc_data.ch[3] * param.max_manual_vel * delta_t * (param.rc_reverse.yaw ? 1 : -1);

	if (hover_pose(2) < -0.3)
		hover_pose(2) = -0.3;

	// if (param.print_dbg)
	// {
	 	static unsigned int count = 0;
	 	if (count++ % 100 == 0)
	 	{
	 		cout << "hover_pose=" << hover_pose.transpose() << endl;
	 		cout << "ch[0~3]=" << rc_data.ch[0] << " " << rc_data.ch[1] << " " << rc_data.ch[2] << " " << rc_data.ch[3] << endl;
	 	}
	// }
}

void PX4CtrlFSM::set_start_pose_for_takeoff_land(const Odom_Data_t &odom)
{
	takeoff_land.start_pose.head<3>() = odom.p;
	takeoff_land.start_pose(3) = get_yaw_from_quaternion(odom.q);

	takeoff_land.toggle_takeoff_land_time = rclcpp::Clock().now();
}

bool PX4CtrlFSM::rc_is_received(const rclcpp::Time &now_time)
{
	return (now_time - rc_data.rcv_stamp).seconds() < param.msg_timeout.rc;
}


bool PX4CtrlFSM::imu_is_received(const rclcpp::Time &now_time)
{
    std::lock_guard<std::mutex> lock(imu_data_mutex);
    return (now_time - imu_data.rcv_stamp).seconds() < param.msg_timeout.imu;
}

bool PX4CtrlFSM::cmd_is_received(const rclcpp::Time &now_time)
{
    std::lock_guard<std::mutex> lock(cmd_data_mutex);
    return (now_time - cmd_data.rcv_stamp).seconds() < param.msg_timeout.cmd;
}

bool PX4CtrlFSM::bat_is_received(const rclcpp::Time &now_time)
{
    std::lock_guard<std::mutex> lock(bat_data_mutex);
    return (now_time - bat_data.rcv_stamp).seconds() < param.msg_timeout.bat;
}

bool PX4CtrlFSM::odom_is_received(const rclcpp::Time &now_time, const Odom_Data_t &odom)
{
    std::lock_guard<std::mutex> lock(odom_data_mutex);
    return (now_time - odom.rcv_stamp).seconds() < param.msg_timeout.odom;
}

bool PX4CtrlFSM::recv_new_odom()
{
    std::lock_guard<std::mutex> lock(odom_data_mutex);
    if (odom_data.recv_new_msg)
    {
        odom_data.recv_new_msg = false;
        return true;
    }
    return false;
}



void PX4CtrlFSM::publish_bodyrate_ctrl(const Controller_Output_t &thr_bodyrate_u, const rclcpp::Time &stamp)
{
	mavros_msgs::msg::AttitudeTarget msg;

	msg.header.stamp = stamp;
	msg.header.frame_id = std::string("FCU");

	msg.type_mask = mavros_msgs::msg::AttitudeTarget::IGNORE_ATTITUDE;

	msg.body_rate.x = thr_bodyrate_u.bodyrates.x();
	msg.body_rate.y = thr_bodyrate_u.bodyrates.y();
	msg.body_rate.z = thr_bodyrate_u.bodyrates.z();

	msg.thrust = thr_bodyrate_u.thrust;

	ctrl_FCU_pub->publish(msg);
}

void PX4CtrlFSM::publish_attitude_ctrl(const Controller_Output_t &thr_bodyrate_u, const rclcpp::Time &stamp)
{
	mavros_msgs::msg::AttitudeTarget msg;

	msg.header.stamp = stamp;
	msg.header.frame_id = std::string("FCU");

	msg.type_mask = mavros_msgs::msg::AttitudeTarget::IGNORE_ROLL_RATE |
					mavros_msgs::msg::AttitudeTarget::IGNORE_PITCH_RATE |
					mavros_msgs::msg::AttitudeTarget::IGNORE_YAW_RATE;

	msg.orientation.x = thr_bodyrate_u.q.x();
	msg.orientation.y = thr_bodyrate_u.q.y();
	msg.orientation.z = thr_bodyrate_u.q.z();
	msg.orientation.w = thr_bodyrate_u.q.w();

	msg.thrust = thr_bodyrate_u.thrust;

	ctrl_FCU_pub->publish(msg);
}

void PX4CtrlFSM::publish_trigger(const nav_msgs::msg::Odometry &odom_msg)
{
	geometry_msgs::msg::PoseStamped msg;
	msg.header.frame_id = "world";
	msg.pose = odom_msg.pose.pose;

	traj_start_trig_pub->publish(msg);
}

// process() runs outside the executor, so service waits can dispatch callbacks.
template<class Service>
static auto request(rclcpp::Node::SharedPtr node, std::shared_ptr<rclcpp::Client<Service>> client,
                    typename Service::Request request)
{
    auto future = client->async_send_request(std::make_shared<typename Service::Request>(request));
    if (rclcpp::spin_until_future_complete(node, future, std::chrono::milliseconds(300))
            == rclcpp::FutureReturnCode::SUCCESS)
        return future.get();
    client->remove_pending_request(future);
    return typename Service::Response::SharedPtr{};
}

bool PX4CtrlFSM::toggle_offboard_mode(bool on_off)
{
    if (on_off) {
        state_data.state_before_offboard = state_data.current_state;
        if (state_data.state_before_offboard.mode == "OFFBOARD")
            state_data.state_before_offboard.mode = "MANUAL";
    }
    mavros_msgs::srv::SetMode::Request mode;
    mode.custom_mode = on_off ? "OFFBOARD" : state_data.state_before_offboard.mode;
    auto result = request(node, set_FCU_mode_srv, mode);
    if (!result || !result->mode_sent)
        RCLCPP_ERROR(node->get_logger(), "Mode request failed: %s", mode.custom_mode.c_str());
    return result && result->mode_sent;
}

bool PX4CtrlFSM::toggle_arm_disarm(bool arm)
{
    mavros_msgs::srv::CommandBool::Request cmd;
    cmd.value = arm;
    auto result = request(node, arming_client_srv, cmd);
    return result && result->success;
}

void PX4CtrlFSM::reboot_FCU()
{
    mavros_msgs::srv::CommandLong::Request cmd;
    cmd.command = 246;
    cmd.param1 = 1;
    cmd.confirmation = 1;
    request(node, reboot_FCU_srv, cmd);
}
