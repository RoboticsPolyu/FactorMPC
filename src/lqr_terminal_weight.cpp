#include <Eigen/Eigenvalues>
#include <cmath>
#include <ipn_mpc/control/lqr_terminal_weight.h>
#include <stdexcept>

namespace UAVFactor {
namespace {

void validatePositiveDefinite(const gtsam::Matrix& matrix, const char* name) {
    if (!matrix.allFinite() || !matrix.isApprox(matrix.transpose(), 1.0e-12) ||
        Eigen::LLT<gtsam::Matrix>(matrix).info() != Eigen::Success)
        throw std::invalid_argument(std::string(name) + " must be symmetric positive definite");
}

} // namespace

LqrTerminalWeight computeAccelerationGyroTerminalWeight(
    double dt, const gtsam::Matrix9& state_information,
    const gtsam::Matrix6& control_information, double tolerance,
    std::size_t maximum_iterations) {
    return computeBodyControlTerminalWeight(dt, state_information, control_information, 0.0,
                                            tolerance, maximum_iterations);
}

LqrTerminalWeight computeBodyControlTerminalWeight(
    double dt, const gtsam::Matrix9& state_information,
    const gtsam::Matrix& control_information, double gravity,
    double tolerance, std::size_t maximum_iterations, double drag) {
    if (!std::isfinite(drag) || drag < 0) throw std::invalid_argument("Invalid linear drag");
    if (control_information.rows() != 4 && control_information.rows() != 6)
        throw std::invalid_argument("Expected four or six controls");
    if (dt <= 0.0 || tolerance <= 0.0 || maximum_iterations == 0)
        throw std::invalid_argument("dt, tolerance, and maximum_iterations must be positive");
    validatePositiveDefinite(state_information, "state_information");
    validatePositiveDefinite(control_information, "control_information");

    // Level hover: d(R f)/d theta = -[g e_z]x.
    gtsam::Matrix9 A = gtsam::Matrix9::Identity();
    A.block<3, 3>(0, 6) = dt * (1.0 - 0.5 * drag * dt) * gtsam::Matrix3::Identity();
    A.block<3, 3>(6, 6) *= 1.0 - drag * dt;
    gtsam::Matrix3 tilt = gtsam::Matrix3::Zero();
    tilt(0, 1) = gravity;
    tilt(1, 0) = -gravity;
    A.block<3, 3>(0, 3) = 0.5 * dt * dt * tilt;
    A.block<3, 3>(6, 3) = dt * tilt;
    const int n = control_information.rows();
    gtsam::Matrix B = gtsam::Matrix::Zero(9, n);
    B.topLeftCorner(3, n - 3) = 0.5 * dt * dt * gtsam::Matrix3::Identity().rightCols(n - 3);
    B.block(3, n - 3, 3, 3) = dt * gtsam::Matrix3::Identity();
    B.bottomLeftCorner(3, n - 3) = dt * gtsam::Matrix3::Identity().rightCols(n - 3);

    gtsam::Matrix9 P = state_information;
    std::size_t iterations = 0;
    for (; iterations < maximum_iterations; ++iterations) {
        const gtsam::Matrix hessian = control_information + B.transpose() * P * B;
        const gtsam::Matrix gain =
            hessian.ldlt().solve(B.transpose() * P * A);
        gtsam::Matrix9 next = state_information + A.transpose() * P * A -
                              A.transpose() * P * B * gain;
        next = 0.5 * (next + next.transpose());
        const double relative_change =
            (next - P).norm() / std::max(1.0, next.norm());
        P = next;
        if (relative_change < tolerance) {
            ++iterations;
            break;
        }
    }
    if (iterations == maximum_iterations)
        throw std::runtime_error("DARE terminal-weight iteration did not converge");

    const gtsam::Matrix hessian = control_information + B.transpose() * P * B;
    const gtsam::Matrix gain = hessian.ldlt().solve(B.transpose() * P * A);
    const gtsam::Matrix9 riccati_right =
        state_information + A.transpose() * P * A - A.transpose() * P * B * gain;
    const double residual = (P - riccati_right).norm() / std::max(1.0, P.norm());

    const gtsam::Matrix9 closed_loop = A - B * gain;
    const Eigen::EigenSolver<gtsam::Matrix9> eigen_solver(closed_loop, false);
    double spectral_radius = 0.0;
    for (Eigen::Index i = 0; i < eigen_solver.eigenvalues().size(); ++i)
        spectral_radius =
            std::max(spectral_radius, std::abs(eigen_solver.eigenvalues()(i)));
    if (!std::isfinite(spectral_radius) || spectral_radius >= 1.0)
        throw std::runtime_error("Computed DARE feedback is not asymptotically stable");

    return {P, gain, residual, spectral_radius, iterations};
}

} // namespace UAVFactor
