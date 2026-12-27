#include "controller.h"
#include <iomanip>
#include <cstdlib>
#include <chrono>
factor_mpc_ctrl::msg::Px4ctrlDebug Controller::calculateControl(const Desired_State_t &incoming, const Odom_Data_t &odom, const Imu_Data_t &imu,
  Controller_Output_t &thr_bodyrate_u, bool tracking)
{
  const size_t window = param_.mpc.horizon_steps + 1;
  const bool requested = tracking && param_.mode == "mpc";
  if (!requested || (!des_data_v_.empty() && incoming.rcv_stamp < des_data_v_.back().rcv_stamp))
  {
    des_data_v_.clear();
    mpc_active_ = false;
  }
  const bool fresh = requested && (des_data_v_.empty() ||
                                  incoming.rcv_stamp != des_data_v_.back().rcv_stamp);
  if (fresh) des_data_v_.push_back(incoming);
  const bool ready = des_data_v_.size() > window;
  if (ready) des_data_v_.erase(des_data_v_.begin());
  const auto &des = requested ? des_data_v_.front() : incoming;
  Eigen::Vector3d des_acc;
  if (ready || mpc_active_)
  {
    const auto start = std::chrono::steady_clock::now();
    if (ready)
      last_u_ = solve(odom.p, odom.q, odom.v, des_data_v_, !mpc_active_);
    const auto &u = last_u_;
    thr_bodyrate_u.bodyrates = u.tail<3>();
    thr_bodyrate_u.thrust = limit_value(param_.thr_map.thrust_upper_bound,
        u[0] / thr2acc_, param_.thr_map.thrust_lower_bound);
    thr_bodyrate_u.q = odom.q;
    des_acc = odom.q * Eigen::Vector3d(0, 0, u[0]);
    if (ready)
    {
      const double ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - start).count();
      if (!mpc_active_)
        RCLCPP_INFO(rclcpp::get_logger("factor_mpc"), "DFBC -> MPC after %zu commands", window+1);
      mpc_active_ = true;
      if (log_.is_open())
      {
        const auto rpy = gtsam::Rot3(odom.q).rpy();
        log_ << rclcpp::Clock().now().seconds() << ',' << des.rcv_stamp.seconds()
             << ',' << incoming.rcv_stamp.seconds() << ',' << des_data_v_.size();
        for (const auto &vec : {des.p, des.v, des.a, odom.p, odom.v, rpy})
          log_ << ',' << vec.x() << ',' << vec.y() << ',' << vec.z();
        log_ << ',' << des.yaw << ',' << (des.p-odom.p).norm() << ',' << ms
             << ',' << u[0] << ',' << thr_bodyrate_u.thrust << ',' << u[1] << ',' << u[2]
             << ',' << u[3] << std::endl;
      }
    }
  }
  else
  {
    gtsam::Rot3 Rc(odom.q);
    const auto &Kp = param_.kp, &Kv = param_.kv, &KR = param_.kr, &KDrag = param_.drag;
    float mass = param_.mass;
    des_acc = des.a + Kv.asDiagonal() * limit_err(des.v - odom.v, param_.gain.VErrMax) + Kp.asDiagonal() * limit_err(des.p - odom.p, param_.gain.PErrMax);
    des_acc += Eigen::Vector3d(0, 0, param_.gra); // * odom.q * e3
    des_acc += Rc.matrix() * KDrag.asDiagonal() * Rc.inverse().matrix() * odom.v / mass;

    // check thrust
    // if((Rc.inverse().matrix() * des_acc)[2] < 0)
    // {
    //   thr_bodyrate_u.thrust = 0.01f;
    // }
    // else
    // {
    thr_bodyrate_u.thrust = computeDesiredCollectiveThrustSignal(des_acc, odom.v);
    // }

    Eigen::Vector3d force = des_acc * param_.mass;

    // Limit control angle to 80 degree
    double          theta = param_.max_angle;
    double          c     = cos(theta);
    Eigen::Vector3d f;
    f.noalias() = force - param_.mass * param_.gra * Eigen::Vector3d(0, 0, 1);
    if (Eigen::Vector3d(0, 0, 1).dot(force / force.norm()) < c)
    {
      double nf        = f.norm();
      double A         = c * c * nf * nf - f(2) * f(2);
      double B         = 2 * (c * c - 1) * f(2) * param_.mass * param_.gra;
      double C         = (c * c - 1) * param_.mass * param_.mass * param_.gra * param_.gra;
      double s         = (-B + sqrt(B * B - 4 * A * C)) / (2 * A);
      force.noalias() = s * f + param_.mass * param_.gra * Eigen::Vector3d(0, 0, 1);
    }
    // Limit control angle to 80 degree

    Eigen::Vector3d b1c, b2c, b3c;
    Eigen::Vector3d b1d(cos(des.yaw), sin(des.yaw), 0);

    if (force.norm() > 1e-6)
      b3c.noalias() = force.normalized();
    else
      b3c.noalias() = Eigen::Vector3d(0, 0, 1);

    b2c.noalias() = b3c.cross(b1d).normalized();
    b1c.noalias() = b2c.cross(b3c).normalized();

    Eigen::Matrix3d R;
    R << b1c, b2c, b3c;

    thr_bodyrate_u.q = Eigen::Quaterniond(R);
    gtsam::Rot3 Rd(thr_bodyrate_u.q);
    thr_bodyrate_u.bodyrates = KR.asDiagonal()* gtsam::Rot3::Logmap(Rc.inverse() * Rd) + des.w;
  }
  debug_msg_.des_v_x = des.v(0);
  debug_msg_.des_v_y = des.v(1);
  debug_msg_.des_v_z = des.v(2);

  debug_msg_.des_a_x = des_acc(0);
  debug_msg_.des_a_y = des_acc(1);
  debug_msg_.des_a_z = des_acc(2);

  debug_msg_.des_q_x = thr_bodyrate_u.q.x();
  debug_msg_.des_q_y = thr_bodyrate_u.q.y();
  debug_msg_.des_q_z = thr_bodyrate_u.q.z();
  debug_msg_.des_q_w = thr_bodyrate_u.q.w();

  debug_msg_.des_thr = thr_bodyrate_u.thrust;

  // Used for thrust-accel mapping estimation
  timed_thrust_.push(std::pair<rclcpp::Time, double>(rclcpp::Clock().now(), thr_bodyrate_u.thrust));
  while (timed_thrust_.size() > 100)
  {
    timed_thrust_.pop();
  }
  return debug_msg_;
}

/*
  compute throttle percentage
*/
double Controller::computeDesiredCollectiveThrustSignal(const Eigen::Vector3d &des_acc, const Eigen::Vector3d &v)
{
  double throttle_percentage(0.0);

  /* compute throttle, thr2acc has been estimated before */
  throttle_percentage = (des_acc.norm() - param_.rt_drag.k_thrust_horz * (pow(v.x(), 2.0) + pow(v.y(), 2.0)) / param_.mass) / thr2acc_;
  throttle_percentage = limit_value(param_.thr_map.thrust_upper_bound, throttle_percentage, param_.thr_map.thrust_lower_bound);
  return throttle_percentage;
}

bool Controller::estimateThrustModel(const Eigen::Vector3d &est_a, const Parameter_t &param)
{
  rclcpp::Time t_now = rclcpp::Clock().now();
  while (timed_thrust_.size() >= 1)
  {
    // Choose thrust data before 35~45ms ago
    std::pair<rclcpp::Time, double> t_t = timed_thrust_.front();
    double time_passed = (t_now - t_t.first).seconds();
    if (time_passed > 0.045) // 45ms
    {
      // printf("continue, time_passed=%f\n", time_passed);
      timed_thrust_.pop();
      continue;
    }
    if (time_passed < 0.035) // 35ms
    {
      // printf("skip, time_passed=%f\n", time_passed);
      return false;
    }

    /***********************************************************/
    /* Recursive least squares algorithm with vanishing memory */
    /***********************************************************/
    double thr = t_t.second;
    timed_thrust_.pop();

    /***********************************/
    /* Model: est_a(2) = thr2acc_ * thr */
    /***********************************/
    double gamma = 1 / (rho2_ + thr * P_ * thr);
    double K = gamma * P_ * thr;
    const double estimate = thr2acc_ + K * (est_a(2) - thr * thr2acc_);
    if (!std::isfinite(estimate) || estimate <= 0) return false;
    thr2acc_ = estimate;
    P_ = (1 - K * thr) * P_ / rho2_;


    // debug_msg_.thr2acc = thr2acc_;
    return true;
  }
  return false;
}

void Controller::resetThrustMapping(void)
{
  timed_thrust_ = {};
  des_data_v_.clear();
  mpc_active_ = false;
  if (param_.mode == "mpc" && !solve)
  {
    des_data_v_.reserve(param_.mpc.horizon_steps + 2);
    solve = make_solver(param_.mpc);
    const char *file = std::getenv("FACTOR_MPC_LOG");
    const std::string path = file ? file : "mpc_" + std::to_string(rclcpp::Clock().now().nanoseconds()) + ".csv";
    log_.open(path);
    if (!log_) RCLCPP_ERROR(rclcpp::get_logger("factor_mpc"), "Cannot open %s", path.c_str());
    log_ << "unix,first_stamp,last_stamp,points,rx,ry,rz,rvx,rvy,rvz,rax,ray,raz,"
            "x,y,z,vx,vy,vz,roll,pitch,yaw,ref_yaw,error_m,solve_ms,force,thrust,wx,wy,wz\n"
         << std::setprecision(17);
  }
  thr2acc_ = param_.gra / param_.thr_map.hover_percentage;
  P_ = 1e6;
}


double Controller::limit_value(double upper_bound, double input, double lower_bound)
{
  if(upper_bound <= lower_bound)
  {
    std::cerr << "Warning: upper_bound <= lower_bound\n";
  }
  if(input > upper_bound)
  {
    input = upper_bound;
  }
  if(input < lower_bound)
  {
    input = lower_bound;
  }
  return input;
}

Eigen::Vector3d Controller::limit_err(const Eigen::Vector3d err, const double p_err_max)
{
  Eigen::Vector3d r_err(0, 0, 0);
  for(uint i = 0; i < 3; i++)
  {
    r_err[i] = limit_value(std::abs(p_err_max), err[i], -std::abs(p_err_max));
  }
  return r_err;
}
