#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <gtsam/inference/Symbol.h>
#include "factor.hpp"
#include <algorithm>
#include <cmath>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <ipn_mpc/control/lqr_terminal_weight.h>
#include <vector>
#include "mpc.h"
#include "type.h"

namespace {
using MeasurementFactor = UAVFactor::TerminalThrustGyroMeasurementFactor;
using Control = gtsam::Vector4;

Control controlSigmas(double acceleration_sigma, double angular_speed_sigma) {
    Control sigmas;
    sigmas(0) = acceleration_sigma;
    sigmas.tail<3>().setConstant(angular_speed_sigma);
    return sigmas;
}

gtsam::Rot3 thrustAlignedRotation(const gtsam::Vector3& force, double yaw) {
    const gtsam::Vector3 body_z = force.normalized();
    const gtsam::Vector3 heading(std::cos(yaw), std::sin(yaw), 0.0);
    gtsam::Vector3 body_y = body_z.cross(heading);
    if (body_y.norm() < 1.0e-8) body_y = gtsam::Vector3::UnitY();
    body_y.normalize();
    const gtsam::Vector3 body_x = body_y.cross(body_z).normalized();
    gtsam::Matrix3 rotation;
    rotation.col(0) = body_x;
    rotation.col(1) = body_y;
    rotation.col(2) = body_z;
    return gtsam::Rot3(rotation);
}

Control trajectoryControl(const UAVFactor::DynamicsState& current,
                          const UAVFactor::DynamicsState& next, double dt, double gravity, double drag) {
    Control control;
    const gtsam::Vector3 force = current.pose.rotation().unrotate(
        (next.velocity - current.velocity) / dt + drag * current.velocity + gravity * gtsam::Vector3::UnitZ());
    control(0) = force.z();
    control.tail<3>() =
        gtsam::Rot3::Logmap(current.pose.rotation().between(next.pose.rotation())) / dt;
    return control;

}
} // namespace

Solve make_solver(const MpcConfig &config) {
    using gtsam::symbol_shorthand::U;
    using gtsam::symbol_shorthand::V;
    using gtsam::symbol_shorthand::X;
    const std::size_t horizon = config.horizon_steps;
    // Optional feedforward for linear drag F/m = -k*v (SIH quad).
    const double drag = config.linear_drag_per_s;
    const double dt = config.dt;
    gtsam::Vector4 control_max = config.control_max;
    gtsam::Vector4 control_min = config.control_min;
    const auto initial_pose_noise = gtsam::noiseModel::Isotropic::Sigma(
        6, config.initial_pose_sigma);
    const auto initial_velocity_noise = gtsam::noiseModel::Isotropic::Sigma(
        3, config.initial_velocity_sigma);
    gtsam::Vector9 tracking_sigmas;
    tracking_sigmas <<
        gtsam::Vector3::Constant(config.terminal_position_sigma),
        gtsam::Vector3::Constant(config.terminal_rotation_sigma),
        gtsam::Vector3::Constant(config.terminal_velocity_sigma);
    const auto tracking_noise = gtsam::noiseModel::Diagonal::Sigmas(tracking_sigmas);
    const gtsam::Vector4 control_sigmas = controlSigmas(
        config.specific_force_sigma,
        config.angular_rate_sigma);
    const auto control_noise = gtsam::noiseModel::Diagonal::Sigmas(control_sigmas);
    const gtsam::Matrix9 tracking_information =
        tracking_sigmas.cwiseInverse().cwiseAbs2().asDiagonal();
    const gtsam::Matrix4 control_information =
        control_sigmas.cwiseInverse().cwiseAbs2().asDiagonal();
    const UAVFactor::LqrTerminalWeight terminal_weight =
        UAVFactor::computeBodyControlTerminalWeight(
            dt, tracking_information, control_information, 9.81);
    const auto terminal_noise =
        gtsam::noiseModel::Gaussian::Information(terminal_weight.information);
    const auto smoothness_noise = gtsam::noiseModel::Isotropic::Sigma(
        4, config.control_smoothness_sigma);

    gtsam::LevenbergMarquardtParams optimizer_params;
    optimizer_params.maxIterations = config.optimizer_iterations;
    optimizer_params.absoluteErrorTol = 1.0e-5;
    optimizer_params.relativeErrorTol = 1.0e-5;
    optimizer_params.verbosity = gtsam::NonlinearOptimizerParams::SILENT;

    gtsam::KeyVector control_keys;
    std::vector<gtsam::Vector4> warm_start(horizon, gtsam::Vector4::Zero());
    for (std::size_t k = 0; k < horizon; ++k) control_keys.push_back(U(k));

    if (!horizon || horizon > 80 || !(dt > 0) ||
        (control_min.array() >= control_max.array()).any())
        throw std::invalid_argument("Invalid horizon, dt or limits");
    return [=](const Vector3 &p, const Eigen::Quaterniond &q, const Vector3 &v,
               const std::vector<Desired_State_t> &window, bool cold_start) mutable -> Vector4 {
        if (window.size() != horizon + 1)
            throw std::invalid_argument("Expected horizon + 1 reference samples");
        const double yaw = window.front().yaw;
        const Rot3 heading = Rot3::Yaw(-yaw);
        UAVFactor::DynamicsState state{Pose3(heading * Rot3(q), heading.rotate(p)),
                                       heading.rotate(v)};
        std::vector<UAVFactor::DynamicsState> refs(horizon + 1);
        for (size_t k = 0; k <= horizon; ++k) {
            const auto &des = window[k];
            const Vector3 velocity = heading.rotate(des.v);
            const Vector3 force = heading.rotate(des.a) + drag * velocity + Vector3(0, 0, 9.81);
            if (!force.allFinite() || force.z() <= 0)
                throw std::invalid_argument("Reference needs positive vertical force");
            refs[k].pose = Pose3(thrustAlignedRotation(force, des.yaw - yaw), heading.rotate(des.p));
            refs[k].velocity = velocity;
        }
        // Freeze drag at each measured reference velocity. The existing factor
        // predicts free flight, so add the integrated losses to its targets.
        std::vector<Vector3> lost_p(horizon+1, Vector3::Zero());
        std::vector<Vector3> lost_v(horizon+1, Vector3::Zero());
        for (size_t k = 0; k < horizon; ++k) {
            const Vector3 dv = drag * refs[k].velocity * dt;
            lost_p[k+1] = lost_p[k] + (lost_v[k] + 0.5 * dv) * dt;
            lost_v[k+1] = lost_v[k] + dv;
        }
        gtsam::NonlinearFactorGraph graph;
        graph.add(gtsam::PriorFactor<gtsam::Pose3>(X(0), state.pose, initial_pose_noise));
        graph.add(gtsam::PriorFactor<gtsam::Vector3>(V(0), state.velocity,
                                                      initial_velocity_noise));

        // Factor j compares the fixed trajectory set point directly with
        // f(x_0, u_0, ..., u_{j-1}); no X(j) or V(j) variables are introduced.
        gtsam::KeyVector control_prefix;
        control_prefix.reserve(horizon);
        for (std::size_t j = 1; j <= horizon; ++j) {
            control_prefix.push_back(control_keys[j - 1]);
            const auto& set_point = refs[j];
            graph.add(MeasurementFactor(
                X(0), V(0), control_prefix,
                Pose3(set_point.pose.rotation(), set_point.pose.translation() + lost_p[j]),
                set_point.velocity + lost_v[j], dt,
                j == horizon ? terminal_noise : tracking_noise));
        }
        for (std::size_t k = 0; k < horizon; ++k) {
            const auto& reference_start = refs[k];
            const auto& reference_end = refs[k+1];
            const gtsam::Vector4 reference_control =
                trajectoryControl(reference_start, reference_end, dt, 9.81, drag);
            graph.add(gtsam::PriorFactor<gtsam::Vector4>(U(k), reference_control,
                control_noise));
            if (cold_start) warm_start[k] = reference_control;
            if (k > 0)
                graph.add(gtsam::BetweenFactor<gtsam::Vector4>(
                    U(k - 1), U(k), gtsam::Vector4::Zero(), smoothness_noise));
        }

        gtsam::Values initial_values;
        initial_values.insert(X(0), state.pose);
        initial_values.insert(V(0), state.velocity);
        for (std::size_t k = 0; k < horizon; ++k)
            initial_values.insert(U(k), warm_start[k]);
        gtsam::Values result =
            gtsam::LevenbergMarquardtOptimizer(graph, initial_values, optimizer_params).optimize();
        // Ubuntu GTSAM lacks gtsam_unstable. Refine infeasible LM results
        // with box-constrained coordinate descent on the linearized graph.
        Ordering order;
        order.push_back(X(0));
        order.push_back(V(0));
        for (auto key : control_keys) order.push_back(key);
        Vector delta = Vector::Zero(9 + 4*horizon);
        Vector base = delta;
        for (size_t k=0; k<horizon; ++k) {
            Vector4 u = result.at<Vector4>(U(k));
            base.segment<4>(9+4*k) = u;
            delta.segment<4>(9+4*k) = u.cwiseMax(control_min).cwiseMin(control_max)-u;
        }
        if (delta.squaredNorm()>0) {
            auto [H,b] = graph.linearize(result)->hessian(order);
            for (int pass=0; pass<40; ++pass) {
                for (int i=0; i<delta.size(); ++i) {
                    double step = delta[i]+(b[i]-H.row(i).dot(delta))/H(i,i);
                    if (i>=9) {
                        int j=(i-9)%4;
                        step=std::clamp(step,control_min[j]-base[i],control_max[j]-base[i]);
                    }
                    delta[i]=step;
                }
            }
        }
        for (size_t k=0;k<horizon;++k)
            warm_start[k]=(base+delta).segment<4>(9+4*k);
        const Vector4 u0 = warm_start.front();
        for (const auto& u : warm_start) {
            if (!u.allFinite() || (u.array() < control_min.array()-1e-8).any() ||
                (u.array() > control_max.array()+1e-8).any())
                throw std::runtime_error("Invalid bounded control");
        }
        // Optional SITL diagnostics. Roll out the bounded sequence before shifting
        // the warm start, anchored at the supplied odometry, in world coordinates.
        static std::ofstream trace = [] {
            std::ofstream file;
            if (const char *path = std::getenv("FACTOR_MPC_TRACE")) {
                file.open(path);
                if (!file) throw std::runtime_error("Cannot open FACTOR_MPC_TRACE");
                file << "unix,step,lead_s,ref_x,ref_y,ref_z,x,y,z,error_m\n"
                     << std::setprecision(16);
            }
            return file;
        }();
        if (trace.is_open()) {
            const double stamp = std::chrono::duration<double>(
                std::chrono::system_clock::now().time_since_epoch()).count();
            auto predicted = state;
            for (size_t j = 0; j <= horizon; ++j) {
                if (j) predicted = MeasurementFactor::propagate(predicted, warm_start[j-1], dt, 9.81);
                const auto ref = heading.unrotate(refs[j].pose.translation());
                const auto xyz = heading.unrotate(predicted.pose.translation() - lost_p[j]);
                trace << stamp << ',' << j << ',' << j*dt << ','
                      << ref.x() << ',' << ref.y() << ',' << ref.z() << ','
                      << xyz.x() << ',' << xyz.y() << ',' << xyz.z() << ','
                      << (xyz-ref).norm() << '\n';
            }
        }
        std::rotate(warm_start.begin(),warm_start.begin()+1,warm_start.end());
        warm_start.back()=warm_start[horizon>1?horizon-2:0];
        return u0;
    };
}
