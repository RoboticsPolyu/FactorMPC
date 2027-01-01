#include "factor.hpp"
#include <ipn_mpc/control/lqr_terminal_weight.h>
#include <gtsam/linear/VectorValues.h>
#include <iostream>

int main() {
    using Factor = UAVFactor::TerminalThrustGyroMeasurementFactor;
    constexpr double dt = 0.01, eps = 1e-6;
    for (double drag : {0.0, 1.2}) {
        UAVFactor::DynamicsState initial;
        initial.velocity = Vector3(2, -1, 0.3);
        const auto next = Factor::propagate(initial, Vector4(9.81, 0, 0, 0), dt, 9.81, drag);
        if (!next.velocity.isApprox((1 - drag * dt) * initial.velocity) ||
            !next.pose.translation().isApprox(dt * (1 - 0.5 * drag * dt) * initial.velocity))
            return 1;
        Values values;
        values.insert(0, Pose3(Rot3::RzRyRx(0.1, -0.2, 0.3), Point3(1, 2, 3)));
        values.insert(1, initial.velocity);
        KeyVector controls;
        for (int i = 0; i < 20; ++i) {
            controls.push_back(i + 2);
            values.insert(i + 2, Vector4(9.7 + 0.02*i, 0.3, -0.5, 0.2));
        }
        Factor factor(0, 1, controls, Pose3(), Vector3::Zero(), dt,
                      noiseModel::Isotropic::Sigma(9, 1), 9.81, drag);
        std::vector<Matrix> H;
#if GTSAM_VERSION_MAJOR > 4 || GTSAM_VERSION_MINOR >= 3
        factor.unwhitenedError(values, &H);
#else
        factor.unwhitenedError(values, H);
#endif
        double worst = 0;
        for (size_t key = 0; key < values.size(); ++key) {
            for (int j = 0; j < H.at(key).cols(); ++j) {
                VectorValues delta = values.zeroVectors();
                delta.at(key)(j) = eps;
                const Vector plus = factor.unwhitenedError(values.retract(delta));
                delta.at(key)(j) = -eps;
                const Vector minus = factor.unwhitenedError(values.retract(delta));
                const double err = ((plus - minus)/(2*eps) - H[key].col(j)).norm();
                if (!std::isfinite(err)) return 2;
                worst = std::max(worst, err);
            }
        }
        std::cout << "drag=" << drag << " max column error=" << worst << '\n';
        if (worst > 1e-7) return 3;
        const auto terminal = [drag](double sigma) {
            Matrix9 Q = Matrix9::Identity();
            Q.topLeftCorner<3, 3>() /= sigma * sigma;
            return UAVFactor::computeBodyControlTerminalWeight(
                0.01, Q, Matrix4::Identity(), 9.81, 1e-12, 10000, drag);
        };
        const auto weight = terminal(0.02);
        if (!(weight.riccati_residual < 1e-9 && weight.closed_loop_spectral_radius < 1 &&
              terminal(0.01).information(0, 0) > weight.information(0, 0))) return 4;
    }
}
