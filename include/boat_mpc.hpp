#pragma once
#include <gtsam/geometry/Pose2.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace boat {
using gtsam::Matrix;
using gtsam::Pose2;
using gtsam::Vector;
using gtsam::Vector2;
using gtsam::Vector3;

struct State {
    Pose2 pose;
    double surge;
};

struct TrackingConfig {
    Vector3 pose_weights;
    double surge_weight;
    double magnitude_weight;
    double smoothness_weight;
    Vector2 limits;  // body x acceleration, body z yaw rate

    Vector2 command(const Vector2& q, Vector2* derivative = nullptr) const {
        const Vector2 normalized = q.array().tanh();
        if (derivative) {
            *derivative = limits.array() * (1.0 - normalized.array().square());
        }
        return limits.cwiseProduct(normalized);
    }
};

// Single shooting. Each pair of unconstrained variables parametrizes
// bounded [body x acceleration (m/s^2), body z yaw rate (rad/s)].
class TrackingFactor final : public gtsam::NoiseModelFactor1<Vector> {
    State initial_;
    Vector2 previous_;
    std::vector<State> targets_;
    double dt_;

    TrackingConfig config_;

public:
    TrackingFactor(gtsam::Key key, State initial, Vector2 previous,
                   const std::vector<State>& targets, double dt, const TrackingConfig& config)
        : NoiseModelFactorN(gtsam::noiseModel::Unit::Create(8 * targets.size()), key),
          initial_(initial), previous_(previous), targets_(targets), dt_(dt), config_(config) {}

    Vector evaluateError(const Vector& q,
#if GTSAM_VERSION_NUMERIC >= 40300
                         gtsam::OptionalMatrixType H = nullptr
#else
                         boost::optional<Matrix&> H = boost::none
#endif
                         ) const override {
        const int n = targets_.size();
        if (q.size() != 2*n) throw std::invalid_argument("Wrong boat horizon");
        Vector residual(8*n);
        State state = initial_;
        Vector2 prev = previous_;
        // Right-local Pose2 perturbations, followed by surge speed.
        Matrix D = Matrix::Zero(4, 2*n), last = Matrix::Zero(2, 2*n);
        if (H) H->resize(8*n, 2*n);
        for (int i = 0; i < n; ++i) {
            Vector2 derivative;
            const Vector2 u = config_.command(q.segment<2>(2*i), H ? &derivative : nullptr);
            const double dv = dt_ * u.x();
            const Vector3 twist(dt_ * (state.surge + 0.5*dv), 0., dt_*u.y());
            gtsam::Matrix3 E, A, B, L;
            if (H) {
                const Pose2 step = Pose2::Expmap(twist, E);
                state.pose = state.pose.compose(step, A, B);
            } else {
                state.pose = state.pose.compose(Pose2::Expmap(twist));
            }
            state.surge += dv;
            const Pose2 delta = targets_[i].pose.between(state.pose);
            const Vector3 e = H ? Pose2::Logmap(delta, L) : Pose2::Logmap(delta);
            residual.segment<3>(8*i) = config_.pose_weights.asDiagonal()*e;
            residual(8*i+3) = config_.surge_weight*(state.surge-targets_[i].surge);
            residual.segment<2>(8*i+4) = config_.magnitude_weight*u;
            residual.segment<2>(8*i+6) = config_.smoothness_weight*(u-prev);
            if (H) {
                Matrix U = Matrix::Zero(2, 2*n);
                U.block<2,2>(0, 2*i) = derivative.asDiagonal();
                Matrix T = Matrix::Zero(3, 2*n);
                T.row(0) = dt_*(D.row(3) + 0.5*dt_*U.row(0));
                T.row(2) = dt_*U.row(1);
                D.topRows(3) = (A*D.topRows(3) + B*E*T).eval();
                D.row(3) += dt_*U.row(0);
                H->middleRows(8*i,3) = config_.pose_weights.asDiagonal()*L*D.topRows(3);
                H->row(8*i+3) = config_.surge_weight*D.row(3);
                H->middleRows(8*i+4,2) = config_.magnitude_weight*U;
                H->middleRows(8*i+6,2) = config_.smoothness_weight*(U-last);
                last = U;
            }
            prev = u;
        }
        return residual;
    }
};
}  // namespace boat
