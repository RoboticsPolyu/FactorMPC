// Headless stand-in for the Pangolin window of IPN_MPC (include/UI.h). It only removes the drawing:
// the controller and the vehicle model never read anything back from it.
#pragma once

#include "env_sensors_sim/Common.h"
#include "gtsam_wrapper.h"

#include <cstdlib>
#include <random>
#include <vector>

// Optional overrides from the environment; without them the upstream values are used.
inline double refYOffset()
{
    const char *value = std::getenv("REF_Y_OFFSET");
    return value ? std::atof(value) : 0.10;
}

inline unsigned measSeed()
{
    const char *value = std::getenv("MEAS_SEED");
    return value ? static_cast<unsigned>(std::atoi(value)) : std::default_random_engine::default_seed;
}

namespace QuadrotorSim_SO3
{
class UI
{
public:
    UI(float, uint8_t, double) {}

    // Upstream calls this for ever once the simulation is over: end the program there.
    void renderHistoryTrj() { std::exit(0); }

    template <class... Args>
    void renderHistoryOpt(Args &&...) {}

    gtsam::Vector3 getObs1() const { return gtsam::Vector3::Zero(); }
};
} // namespace QuadrotorSim_SO3
