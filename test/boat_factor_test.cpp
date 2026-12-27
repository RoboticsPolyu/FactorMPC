#include "boat_mpc.hpp"
#include <iostream>

int main() {
    using namespace boat;
    // Cross the yaw wrap with nonzero speed, acceleration and yaw rate.
    const State start{Pose2(1., 2., 3.13), 1.1};
    const std::vector<State> targets(6, State{Pose2(.6, 2.1, -3.05), 1.});
    const TrackingConfig config{Vector3(2., 7., 4.), 1.7, .42, .31, Vector2(.8, 1.2)};
    TrackingFactor factor(0, start, Vector2(.1, -.2), targets, .1, config);
    if (!config.command(Vector2(100., -100.)).isApprox(Vector2(.8, -1.2))) return 1;
    Vector q = Vector::LinSpaced(12, -.3, .6);
    q(1) = .5;
    Matrix J;
#if GTSAM_VERSION_NUMERIC >= 40300
    factor.evaluateError(q, &J);
#else
    factor.evaluateError(q, J);
#endif
    constexpr double h = 1e-6;
    Matrix numeric(J.rows(), J.cols());
    for (int k = 0; k < q.size(); ++k) {
        const Vector d = h*Vector::Unit(q.size(), k);
        numeric.col(k) = (factor.evaluateError(q+d)-factor.evaluateError(q-d))/(2*h);
    }
    const double error = (J-numeric).cwiseAbs().maxCoeff();
    std::cout << "Max Jacobian error: " << error << '\n';
    return error < 1e-6 ? 0 : 1;
}
