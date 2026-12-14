#include "swarmsim/gnc/collision_avoidance.hpp"

#include <algorithm>
#include <cmath>

namespace swarmsim {

Vec2 CollisionAvoidance::compute_safe_velocity(std::size_t self_idx,
                                               const Vec2& preferred_vel,
                                               const std::vector<Uav>& uavs,
                                               const UavConfig& uav_cfg,
                                               const std::vector<NoFlyZone>& nfz_list) {
    const Uav& self = uavs[self_idx];
    Vec2 vel = preferred_vel;

    const double safe_sep = uav_cfg.safety_radius_m * 2.2;
    const double sense_range = safe_sep * 2.2;

    Vec2 repulse{0.0, 0.0};

    // 1. Inter-UAV Reciprocal Separation & Tangential Avoidance (prevents deadlocks)
    for (std::size_t j = 0; j < uavs.size(); ++j) {
        if (j == self_idx || uavs[j].state == UavState::Lost) continue;

        const Vec2 diff = self.true_pos - uavs[j].true_pos;
        const double dist = diff.norm();
        if (dist >= sense_range) continue;

        Vec2 dir = (dist > 1e-4) ? (diff / dist) : Vec2{1.0, 0.0};
        // Add small right-hand-rule tangential component so head-on UAVs pass smoothly
        const Vec2 tangent{-dir.y, dir.x};

        const double urgency = (sense_range - dist) / sense_range;
        const double gain = (dist < safe_sep)
                                ? (uav_cfg.max_speed_mps * 2.4 * urgency)
                                : (uav_cfg.max_speed_mps * 0.75 * urgency * urgency);

        repulse += dir * gain + tangent * (gain * 0.35);
    }

    // 2. Hard No-Fly Zone Boundary Repulsion
    for (const auto& nfz : nfz_list) {
        const Vec2 diff = self.true_pos - nfz.center;
        const double dist = diff.norm();
        const double buffer = nfz.radius + uav_cfg.safety_radius_m * 1.4;
        if (dist < buffer) {
            const Vec2 dir = (dist > 1e-4) ? (diff / dist) : Vec2{1.0, 0.0};
            const double pen = (buffer - dist) / std::max(uav_cfg.safety_radius_m, 1.0);
            repulse += dir * (uav_cfg.max_speed_mps * 2.2 * pen);
        }
    }

    vel += repulse;
    const double speed = vel.norm();
    if (speed > uav_cfg.max_speed_mps) {
        vel = (vel / speed) * uav_cfg.max_speed_mps;
    }
    return vel;
}

} // namespace swarmsim
