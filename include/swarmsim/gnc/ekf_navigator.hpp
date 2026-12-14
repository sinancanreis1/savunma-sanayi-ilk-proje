#pragma once

#include "swarmsim/core/rng.hpp"
#include "swarmsim/core/types.hpp"
#include "swarmsim/ew/ew_environment.hpp"

#include <array>

namespace swarmsim {

// 4-state [x, y, vx, vy] Kalman Filter with INS dead-reckoning fallback
// and Mahalanobis chi-squared innovation gating for GPS spoofing detection.
class EkfNavigator {
public:
    void init(const Vec2& pos, const Vec2& vel);

    void update(const Uav& uav,
                const GpsMeasurement& gps,
                double dt_s,
                DeterministicRng& rng,
                Vec2& out_est_pos,
                Vec2& out_est_vel,
                double& out_cov_trace,
                bool& out_gps_denied,
                bool& out_spoof_detected);

private:
    // State vector x = [px, py, vx, vy]
    std::array<double, 4> x_{};
    // 4x4 covariance matrix P (row-major)
    std::array<double, 16> p_{};
    // Simulated persistent IMU accelerometer/gyro drift bias
    Vec2 imu_bias_{};
    bool initialized_{false};
};

} // namespace swarmsim
