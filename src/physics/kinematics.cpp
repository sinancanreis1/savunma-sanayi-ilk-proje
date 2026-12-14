#include "swarmsim/physics/kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace swarmsim {

void KinematicsModel::step(Uav& uav,
                           const Vec2& desired_velocity,
                           const UavConfig& cfg,
                           const WorldConfig& world,
                           double dt_s) {
    if (uav.state == UavState::Lost) {
        uav.true_vel = {0.0, 0.0};
        return;
    }

    const double desired_speed = std::clamp(desired_velocity.norm(), 0.0, cfg.max_speed_mps);
    double desired_heading = uav.true_heading_rad;
    if (desired_speed > 0.25) {
        desired_heading = std::atan2(desired_velocity.y, desired_velocity.x);
    }

    // Apply angular turn-rate constraint
    const double heading_err = wrap_angle(desired_heading - uav.true_heading_rad);
    const double max_turn = cfg.max_turn_rate_rps * dt_s;
    const double applied_turn = std::clamp(heading_err, -max_turn, max_turn);
    uav.true_heading_rad = wrap_angle(uav.true_heading_rad + applied_turn);

    // Apply longitudinal acceleration constraint
    const double current_speed = uav.true_vel.norm();
    const double target_speed = (uav.state == UavState::Idle && desired_speed < 0.25)
                                    ? 0.0
                                    : std::max(desired_speed, cfg.min_speed_mps * 0.5);
    const double max_dv = cfg.max_accel_mps2 * dt_s;
    const double next_speed = current_speed + std::clamp(target_speed - current_speed, -max_dv, max_dv);

    uav.true_vel = {
        std::cos(uav.true_heading_rad) * next_speed,
        std::sin(uav.true_heading_rad) * next_speed
    };

    uav.true_pos += uav.true_vel * dt_s;

    // Keep UAV inside tactical boundary with gentle clamping
    const double margin = 12.0;
    uav.true_pos.x = std::clamp(uav.true_pos.x, margin, world.width_m - margin);
    uav.true_pos.y = std::clamp(uav.true_pos.y, margin, world.height_m - margin);

    // Battery depletion proportional to throttle + base avionics draw
    const double load_factor = 0.6 + 0.4 * (next_speed / std::max(cfg.max_speed_mps, 1.0));
    uav.battery = std::max(0.0, uav.battery - cfg.battery_drain_per_s * load_factor * dt_s);
    if (uav.battery <= 0.001) {
        uav.state = UavState::Lost;
        uav.true_vel = {0.0, 0.0};
    }
}

} // namespace swarmsim
