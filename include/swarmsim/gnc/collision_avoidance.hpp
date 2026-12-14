#pragma once

#include "swarmsim/core/types.hpp"

#include <vector>

namespace swarmsim {

// Computes a collision-free desired velocity vector combining goal-seeking,
// inter-UAV separation / reciprocal avoidance, and No-Fly Zone repulsion.
class CollisionAvoidance {
public:
    [[nodiscard]] static Vec2 compute_safe_velocity(std::size_t self_idx,
                                                    const Vec2& preferred_vel,
                                                    const std::vector<Uav>& uavs,
                                                    const UavConfig& uav_cfg,
                                                    const std::vector<NoFlyZone>& nfz_list);
};

} // namespace swarmsim
