#pragma once

#include "swarmsim/core/types.hpp"

namespace swarmsim {

// Advances physical UAV kinematics with turn-rate, acceleration, and speed limits.
class KinematicsModel {
public:
    static void step(Uav& uav,
                     const Vec2& desired_velocity,
                     const UavConfig& cfg,
                     const WorldConfig& world,
                     double dt_s);
};

} // namespace swarmsim
