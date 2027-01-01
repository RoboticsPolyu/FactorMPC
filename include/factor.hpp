#pragma once
#include <cmath>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
using namespace gtsam;
namespace UAVFactor {
#if GTSAM_VERSION_MAJOR > 4 || GTSAM_VERSION_MINOR >= 3
using Jacobians = gtsam::OptionalMatrixVecType;
#else
using Jacobians = boost::optional<std::vector<gtsam::Matrix>&>;
#endif

struct DynamicsState {
    gtsam::Pose3 pose;
    gtsam::Vector3 velocity{gtsam::Vector3::Zero()};
    gtsam::Vector3 body_rate{gtsam::Vector3::Zero()};
};
template <int N>
class GTSAM_EXPORT TerminalBodyControlFactor
    : public gtsam::NoiseModelFactor {
  public:
    static_assert(N == 4 || N == 6);
    using Control = Eigen::Matrix<double, N, 1>;
    using shared_ptr = boost::shared_ptr<TerminalBodyControlFactor>;
    using gtsam::NoiseModelFactor::unwhitenedError;

    TerminalBodyControlFactor() = default;
    TerminalBodyControlFactor(
        Key pose_0, Key velocity_0, const gtsam::KeyVector& control_keys,
        const gtsam::Pose3& measured_pose_j, const gtsam::Vector3& measured_velocity_j,
        double dt, const SharedNoiseModel& model, double gravity = 9.81, double drag = 0.0);

    gtsam::Vector unwhitenedError(const gtsam::Values& values,
                                  Jacobians jacobians = {}) const override;
    DynamicsState predict(const DynamicsState& initial_state,
                          const std::vector<Control>& controls) const;
    std::size_t horizon() const { return control_keys_.size(); }

    static DynamicsState propagate(const DynamicsState& state, const Control& control,
                                   double dt, double gravity, double drag = 0.0);

  private:
    double gravity_{9.81};
    double drag_{0.0};

    gtsam::Key pose_0_, velocity_0_;
    gtsam::KeyVector control_keys_;
    gtsam::Pose3 measured_pose_j_;
    gtsam::Vector3 measured_velocity_j_{gtsam::Vector3::Zero()};
    double dt_{0.0};
};

using TerminalThrustGyroMeasurementFactor = TerminalBodyControlFactor<4>;
namespace {
template <int N>
gtsam::Vector3 bodyForce(const Eigen::Matrix<double, N, 1>& control) {
    if constexpr (N == 4) return {0.0, 0.0, control(0)};
    return control.template head<3>();
}
} // namespace

template <int N>
TerminalBodyControlFactor<N>::TerminalBodyControlFactor(
    Key pose_0, Key velocity_0, const gtsam::KeyVector& control_keys,
    const gtsam::Pose3& measured_pose_j, const gtsam::Vector3& measured_velocity_j, double dt,
    const SharedNoiseModel& model, double gravity, double drag)
    : NoiseModelFactor(model, [&] {
          gtsam::KeyVector keys{pose_0, velocity_0};
          keys.insert(keys.end(), control_keys.begin(), control_keys.end());
          return keys;
      }()),
      gravity_(gravity), drag_(drag), pose_0_(pose_0), velocity_0_(velocity_0), control_keys_(control_keys),
      measured_pose_j_(measured_pose_j), measured_velocity_j_(measured_velocity_j), dt_(dt) {
    if (!model || model->dim() != 9)
        throw std::invalid_argument(
            "TerminalBodyControlFactor requires a 9D Q_j noise model");
    if (control_keys_.empty())
        throw std::invalid_argument(
            "TerminalBodyControlFactor requires at least one control");
    if (!std::isfinite(drag_) || drag_ < 0)
        throw std::invalid_argument("Expected finite nonnegative linear drag");
    if (dt_ <= 0.0)
        throw std::invalid_argument(
            "TerminalBodyControlFactor requires dt > 0");
}

template <int N>
DynamicsState TerminalBodyControlFactor<N>::propagate(
    const DynamicsState& state, const Control& control, double dt, double gravity, double drag) {
    gtsam::Vector3 acceleration = state.pose.rotation().rotate(bodyForce(control));
    acceleration.z() -= gravity;
    acceleration -= drag * state.velocity;
    const gtsam::Vector3 angular_speed = control.template tail<3>();
    DynamicsState next;
    next.pose = gtsam::Pose3(
        state.pose.rotation() * gtsam::Rot3::Expmap(angular_speed * dt),
        state.pose.translation() + state.velocity * dt + 0.5 * acceleration * dt * dt);
    next.velocity = state.velocity + acceleration * dt;
    next.body_rate = angular_speed;
    return next;
}

template <int N>
DynamicsState TerminalBodyControlFactor<N>::predict(
    const DynamicsState& initial_state, const std::vector<Control>& controls) const {
    if (controls.size() != horizon())
        throw std::invalid_argument(
            "Control count must equal TerminalBodyControlFactor horizon");
    DynamicsState predicted = initial_state;
    for (const auto& control : controls) predicted = propagate(predicted, control, dt_, gravity_, drag_);
    return predicted;
}

template <int N>
gtsam::Vector TerminalBodyControlFactor<N>::unwhitenedError(
    const gtsam::Values& values, Jacobians jacobians) const {
    DynamicsState state{values.at<gtsam::Pose3>(pose_0_), values.at<gtsam::Vector3>(velocity_0_),
                        gtsam::Vector3::Zero()};
    std::vector<gtsam::Rot3> rotations;
    if (jacobians) rotations.reserve(horizon());
    for (Key key : control_keys_) {
        if (jacobians) rotations.push_back(state.pose.rotation());
        state = propagate(state, values.at<Control>(key), dt_, gravity_, drag_);
    }

    gtsam::Vector9 error;
    error.head<3>() = measured_pose_j_.translation() - state.pose.translation();
    error.tail<3>() = measured_velocity_j_ - state.velocity;
    gtsam::Matrix3 Dbetween, Dlog;
    const auto relative = state.pose.rotation().between(measured_pose_j_.rotation(), Dbetween);
    error.segment<3>(3) = gtsam::Rot3::Logmap(relative, Dlog);
    if (!jacobians) return error;

    // Sensitivities of final position and velocity to velocity after step k.
    const double decay = 1.0 - drag_ * dt_;
    const double step_pv = dt_ * (1.0 - 0.5 * drag_ * dt_);
    double pv = 0.0, vv = 1.0;
    jacobians->resize(horizon() + 2);
    Eigen::Matrix<double, 9, 3> attitude = Eigen::Matrix<double, 9, 3>::Zero();
    attitude.middleRows<3>(3) = Dlog * Dbetween;
    for (std::size_t k = horizon(); k-- > 0;) {
        const auto& u = values.at<Control>(control_keys_[k]);
        gtsam::Matrix3 Dexp;
        const auto increment = gtsam::Rot3::Expmap(u.template tail<3>() * dt_, Dexp);
        Eigen::Matrix<double, 9, 3> force = Eigen::Matrix<double, 9, 3>::Zero();
        force.bottomRows<3>() = -vv * dt_ * rotations[k].matrix();
        force.topRows<3>() = -dt_ * (pv + 0.5 * dt_) * rotations[k].matrix();
        pv = step_pv + decay * pv;
        vv *= decay;
        auto& H = (*jacobians)[k + 2];
        H.resize(9, N);
        H.leftCols(N - 3) = force.rightCols(N - 3);
        H.rightCols(3) = attitude * Dexp * dt_;
        attitude = attitude * increment.matrix().transpose() -
                   force * gtsam::skewSymmetric(bodyForce(u));
    }
    auto& pose = (*jacobians)[0];
    pose = gtsam::Matrix::Zero(9, 6);
    pose.leftCols(3) = attitude;
    pose.block<3, 3>(0, 3) = -rotations.front().matrix();
    auto& velocity = (*jacobians)[1];
    velocity = gtsam::Matrix::Zero(9, 3);
    velocity.topRows(3) = -pv * gtsam::Matrix3::Identity();
    velocity.bottomRows(3) = -vv * gtsam::Matrix3::Identity();
    return error;
}

template class TerminalBodyControlFactor<4>;

} // namespace UAVFactor
