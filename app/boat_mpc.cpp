#include "boat_mpc.hpp"
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <rclcpp/rclcpp.hpp>
#include <iomanip>
#include <iostream>

using namespace boat;

static TrackingConfig readConfig(rclcpp::Node& node) {
    const auto pose = node.declare_parameter<std::vector<double>>("weights.pose");
    if (pose.size() != 3) {
        throw std::invalid_argument("weights.pose must contain x, y and yaw");
    }
    for (double weight : pose) {
        if (!std::isfinite(weight) || weight < 0) {
            throw std::invalid_argument("weights.pose must be finite and nonnegative");
        }
    }
    auto scalar = [&node](const std::string& name, bool positive = false) {
        const double value = node.declare_parameter<double>(name);
        if (!std::isfinite(value) || (positive ? value <= 0 : value < 0)) {
            throw std::invalid_argument(name + (positive ? " must be finite and positive"
                                                        : " must be finite and nonnegative"));
        }
        return value;
    };
    return {Vector3(pose[0], pose[1], pose[2]), scalar("weights.surge"),
            scalar("weights.control_magnitude"), scalar("weights.control_smoothness"),
            Vector2(scalar("limits.acceleration_x_mps2", true),
                    scalar("limits.yaw_rate_z_radps", true))};
}

static int run(const std::vector<std::string>& args, const TrackingConfig& config) {
    if (args.size() != 4) {
        std::cerr << "Usage: boat_mpc radius_m speed_mps dt_s --ros-args --params-file boat_mpc.yaml\n";
        return 2;
    }
    const double radius = std::stod(args[1]), speed = std::stod(args[2]);
    const double dt = std::stod(args[3]);
    if (!(radius > 0 && speed > 0 && dt > 0 && speed/radius < config.limits.y())) {
        throw std::invalid_argument("Require positive radius, speed and dt with speed/radius below limits.yaw_rate_z_radps");
    }
    constexpr int N = 15;
    Vector warm = Vector::Zero(2*N);
    Vector2 prev = Vector2::Zero();
    gtsam::LevenbergMarquardtParams params;
    params.setMaxIterations(8);
    double t, x, y, yaw, v;
    while (std::cin >> t >> x >> y >> yaw >> v) {
        std::vector<State> targets;
        for (int i = 1; i <= N; ++i) {
            const double angle = speed*(t+i*dt)/radius;
            targets.push_back({Pose2(radius*std::cos(angle), radius*std::sin(angle),
                                     angle + M_PI_2), speed});
        }
        gtsam::NonlinearFactorGraph graph;
        graph.emplace_shared<TrackingFactor>(0, State{Pose2(x,y,yaw), v}, prev, targets, dt, config);
        gtsam::Values initial;
        initial.insert(0, warm);
        const auto result = gtsam::LevenbergMarquardtOptimizer(graph, initial, params).optimize();
        const Vector q = result.at<Vector>(0);
        if (!q.allFinite()) return 1;
        prev = config.command(q.head<2>());
        std::cout << std::setprecision(16) << prev.x() << ' ' << prev.y() << std::endl;
        // Keep the shifted guess away from the flat tails of tanh.
        warm.head(2*N-2) = q.tail(2*N-2).cwiseMax(-2.).cwiseMin(2.);
        warm.tail<2>() = warm.segment<2>(2*N-4);
    }
    return std::cin.eof() ? 0 : 1;
}

int main(int argc, char** argv) {
    try {
        const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
        // Resolve startup parameters once, before entering the stdin/stdout loop.
        auto node = std::make_shared<rclcpp::Node>("boat_mpc");
        const auto config = readConfig(*node);
        node.reset();
        rclcpp::shutdown();
        return run(args, config);
    } catch (const std::exception& error) {
        std::cerr << "boat_mpc: " << error.what() << '\n';
        return 2;
    }
}
