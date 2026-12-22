// Analytic against numerical (central difference) derivatives of the factors in GTSAMIntegration/.
#include "CBF_factor.h"
#include "factors.h"

#include <gtsam/base/numericalDerivative.h>

#include <algorithm>
#include <iostream>
#include <random>
#include <string>

using gtsam::Matrix;
using gtsam::Pose3;
using gtsam::Rot3;
using gtsam::Vector;
using gtsam::Vector3;
using gtsam::Vector4;

namespace
{
std::mt19937 rng(1);

double uni(double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); }
Vector3 rnd3(double s) { return Vector3(uni(-s, s), uni(-s, s), uni(-s, s)); }

double relErr(const Matrix &a, const Matrix &b)
{
    return (a - b).cwiseAbs().maxCoeff() / std::max(1e-3, b.cwiseAbs().maxCoeff());
}

struct Worst
{
    double pose = 0, vel = 0, input = 0;
    int active = 0;
};

void report(const std::string &name, const Worst &w, bool hasInput)
{
    std::cout << "[jacobian] " << name << ": active samples " << w.active << ", worst relative error pose "
              << w.pose << ", velocity " << w.vel;
    if (hasInput) std::cout << ", input " << w.input;
    std::cout << std::endl;
}

template <class F>
void checkVelocityCbf(const std::string &name, double obstacleSpeed, const F &make)
{
    Worst w;
    for (int i = 0; i < 2000; ++i)
    {
        Vector3 obs(uni(-1, 1), uni(-1, 1), 1.0), obsVel = rnd3(obstacleSpeed);
        obsVel.z() = 0;
        const auto f = make(obs, obsVel);
        const Pose3 p(Rot3::Expmap(rnd3(0.5)), obs + rnd3(0.6));
        const Vector3 v = rnd3(2.0);
        const Vector4 u(uni(5, 20), uni(-1, 1), uni(-1, 1), uni(-1, 1));
        Matrix h1, h2, h3;
        const Vector e = f.evaluateError(p, v, u, h1, h2, h3);
        if (e(0) > -0.05) continue; // stay away from the switching surface
        ++w.active;
        const boost::function<Vector(const Pose3 &, const Vector3 &, const Vector4 &)> g =
            [&f](const Pose3 &a, const Vector3 &b, const Vector4 &c) { return f.evaluateError(a, b, c); };
        w.pose = std::max(w.pose, relErr(h1, gtsam::numericalDerivative31<Vector, Pose3, Vector3, Vector4>(g, p, v, u, 1e-6)));
        w.vel = std::max(w.vel, relErr(h2, gtsam::numericalDerivative32<Vector, Pose3, Vector3, Vector4>(g, p, v, u, 1e-6)));
        w.input = std::max(w.input, relErr(h3, gtsam::numericalDerivative33<Vector, Pose3, Vector3, Vector4>(g, p, v, u, 1e-6)));
    }
    report(name, w, true);
}

template <class F>
void checkDistanceCbf(const std::string &name, const F &make)
{
    Worst w;
    for (int i = 0; i < 2000; ++i)
    {
        Vector3 obs(uni(-1, 1), uni(-1, 1), 1.0);
        const auto f = make(obs);
        const Pose3 p(Rot3::Expmap(rnd3(0.5)), obs + rnd3(0.6));
        const Vector3 v = rnd3(2.0);
        Matrix h1, h2;
        const Vector e = f.evaluateError(p, v, h1, h2);
        if (e(0) > -0.05) continue;
        ++w.active;
        const boost::function<Vector(const Pose3 &, const Vector3 &)> g =
            [&f](const Pose3 &a, const Vector3 &b) { return f.evaluateError(a, b); };
        w.pose = std::max(w.pose, relErr(h1, gtsam::numericalDerivative21<Vector, Pose3, Vector3>(g, p, v, 1e-6)));
        w.vel = std::max(w.vel, relErr(h2, gtsam::numericalDerivative22<Vector, Pose3, Vector3>(g, p, v, 1e-6)));
    }
    report(name, w, false);
}
} // namespace

int main()
{
    const auto noise = gtsam::noiseModel::Isotropic::Sigma(1, 1.0);
    const double safe = 0.25, alpha = 1.4, gamma = 0.3;

    checkVelocityCbf("VeCBFPdFactor1, static obstacle", 0.0, [&](Vector3 o, Vector3 ov) {
        return uavfactor::VeCBFPdFactor1(1, 2, 3, o, ov, safe, alpha, gamma, noise); });
    checkVelocityCbf("VeCBFPdFactor1, moving obstacle", 2.0, [&](Vector3 o, Vector3 ov) {
        return uavfactor::VeCBFPdFactor1(1, 2, 3, o, ov, safe, alpha, gamma, noise); });
    checkVelocityCbf("VeCBFPdFactorCylinder1, static obstacle", 0.0, [&](Vector3 o, Vector3 ov) {
        return uavfactor::VeCBFPdFactorCylinder1(1, 2, 3, o, ov, safe, alpha, gamma, noise); });
    checkVelocityCbf("VeCBFPdFactorCylinder1, moving obstacle", 2.0, [&](Vector3 o, Vector3 ov) {
        return uavfactor::VeCBFPdFactorCylinder1(1, 2, 3, o, ov, safe, alpha, gamma, noise); });
    checkDistanceCbf("CBFPdFactor", [&](Vector3 o) { return uavfactor::CBFPdFactor(1, 2, o, safe, alpha, noise); });
    checkDistanceCbf("CBFPdFactorCylinder", [&](Vector3 o) {
        return uavfactor::CBFPdFactorCylinder(1, 2, o, safe, alpha, noise); });

    // Dynamics factor: all five blocks
    const uavfactor::DynamicsFactorTGyro dyn(1, 2, 3, 4, 5, 0.01f, 1.0, Vector3(-0.3, -0.3, -0.2),
                                             gtsam::noiseModel::Isotropic::Sigma(9, 1.0));
    double worst[5] = {0, 0, 0, 0, 0};
    for (int i = 0; i < 200; ++i)
    {
        const Pose3 p(Rot3::Expmap(rnd3(0.5)), rnd3(2)), q(p.rotation() * Rot3::Expmap(rnd3(0.02)), p.translation() + rnd3(0.02));
        const Vector3 v = rnd3(2), w = v + rnd3(0.1);
        const Vector4 u(uni(5, 20), uni(-2, 2), uni(-2, 2), uni(-2, 2));
        Matrix h[5];
        dyn.evaluateError(p, v, u, q, w, h[0], h[1], h[2], h[3], h[4]);
        const boost::function<Vector(const Pose3 &, const Vector3 &, const Vector4 &, const Pose3 &, const Vector3 &)> g =
            [&dyn](const Pose3 &a, const Vector3 &b, const Vector4 &c, const Pose3 &d, const Vector3 &e) {
                return dyn.evaluateError(a, b, c, d, e); };
        worst[0] = std::max(worst[0], relErr(h[0], gtsam::numericalDerivative51<Vector, Pose3, Vector3, Vector4, Pose3, Vector3>(g, p, v, u, q, w)));
        worst[1] = std::max(worst[1], relErr(h[1], gtsam::numericalDerivative52<Vector, Pose3, Vector3, Vector4, Pose3, Vector3>(g, p, v, u, q, w)));
        worst[2] = std::max(worst[2], relErr(h[2], gtsam::numericalDerivative53<Vector, Pose3, Vector3, Vector4, Pose3, Vector3>(g, p, v, u, q, w)));
        worst[3] = std::max(worst[3], relErr(h[3], gtsam::numericalDerivative54<Vector, Pose3, Vector3, Vector4, Pose3, Vector3>(g, p, v, u, q, w)));
        worst[4] = std::max(worst[4], relErr(h[4], gtsam::numericalDerivative55<Vector, Pose3, Vector3, Vector4, Pose3, Vector3>(g, p, v, u, q, w)));
    }
    std::cout << "[jacobian] DynamicsFactorTGyro: worst relative error per block";
    for (double x : worst) std::cout << " " << x;
    std::cout << std::endl;
    return 0;
}
