#include "swarmsim/gnc/ekf_navigator.hpp"

#include <algorithm>
#include <cmath>

namespace swarmsim {

namespace {

inline double& mat4(std::array<double, 16>& m, int r, int c) {
    return m[static_cast<std::size_t>(r * 4 + c)];
}

inline double mat4(const std::array<double, 16>& m, int r, int c) {
    return m[static_cast<std::size_t>(r * 4 + c)];
}

} // namespace

void EkfNavigator::init(const Vec2& pos, const Vec2& vel) {
    x_ = {pos.x, pos.y, vel.x, vel.y};
    p_.fill(0.0);
    mat4(p_, 0, 0) = 4.0;
    mat4(p_, 1, 1) = 4.0;
    mat4(p_, 2, 2) = 1.0;
    mat4(p_, 3, 3) = 1.0;
    imu_bias_ = {0.0, 0.0};
    initialized_ = true;
}

void EkfNavigator::update(const Uav& uav,
                          const GpsMeasurement& gps,
                          double dt_s,
                          DeterministicRng& rng,
                          Vec2& out_est_pos,
                          Vec2& out_est_vel,
                          double& out_cov_trace,
                          bool& out_gps_denied,
                          bool& out_spoof_detected) {
    if (!initialized_) {
        init(uav.true_pos, uav.true_vel);
    }

    // 1. INS / Airspeed Dead-Reckoning Prediction
    // Slowly random-walking IMU bias simulates real MEMS inertial drift in GPS-denied flight
    imu_bias_.x = std::clamp(imu_bias_.x + rng.gaussian(0.0, 0.08 * dt_s), -2.4, 2.4);
    imu_bias_.y = std::clamp(imu_bias_.y + rng.gaussian(0.0, 0.08 * dt_s), -2.4, 2.4);

    const Vec2 meas_vel{
        uav.true_vel.x + imu_bias_.x + rng.gaussian(0.0, 0.35),
        uav.true_vel.y + imu_bias_.y + rng.gaussian(0.0, 0.35)
    };

    // Predict state: integrate noisy INS velocity
    x_[0] += meas_vel.x * dt_s;
    x_[1] += meas_vel.y * dt_s;
    x_[2] = 0.65 * x_[2] + 0.35 * meas_vel.x;
    x_[3] = 0.65 * x_[3] + 0.35 * meas_vel.y;

    // Covariance propagation P = F * P * F^T + Q
    std::array<double, 16> fp{};
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            double val = mat4(p_, i, j);
            if (i == 0) val += dt_s * mat4(p_, 2, j);
            if (i == 1) val += dt_s * mat4(p_, 3, j);
            mat4(fp, i, j) = val;
        }
    }
    std::array<double, 16> next_p{};
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            double val = mat4(fp, i, j);
            if (j == 0) val += dt_s * mat4(fp, i, 2);
            if (j == 1) val += dt_s * mat4(fp, i, 3);
            mat4(next_p, i, j) = val;
        }
    }

    // Process noise Q (position grows steadily without GPS aiding)
    const double q_pos = 1.8 * dt_s;
    const double q_vel = 0.9 * dt_s;
    mat4(next_p, 0, 0) += q_pos;
    mat4(next_p, 1, 1) += q_pos;
    mat4(next_p, 2, 2) += q_vel;
    mat4(next_p, 3, 3) += q_vel;
    p_ = next_p;

    out_gps_denied = !gps.valid;
    out_spoof_detected = false;

    // 2. GPS Measurement Fusion with Chi-Squared Mahalanobis Spoofing Gate
    if (gps.valid) {
        const double r_var = gps.noise_std_m * gps.noise_std_m;
        const double y0 = gps.measured_pos.x - x_[0];
        const double y1 = gps.measured_pos.y - x_[1];

        // Innovation covariance S = H P H^T + R (2x2)
        const double s00 = mat4(p_, 0, 0) + r_var;
        const double s01 = mat4(p_, 0, 1);
        const double s10 = mat4(p_, 1, 0);
        const double s11 = mat4(p_, 1, 1) + r_var;

        const double det = s00 * s11 - s01 * s10;
        if (det > 1e-9) {
            const double inv_s00 = s11 / det;
            const double inv_s01 = -s01 / det;
            const double inv_s10 = -s10 / det;
            const double inv_s11 = s00 / det;

            // Mahalanobis squared distance d^2 = y^T S^-1 y
            const double d2 = y0 * (inv_s00 * y0 + inv_s01 * y1) +
                              y1 * (inv_s10 * y0 + inv_s11 * y1);

            // Reject sudden deceptive GPS jump (Chi-squared gate for 2 DoF)
            constexpr double kSpoofGateChi2 = 24.0;
            if (d2 > kSpoofGateChi2) {
                out_spoof_detected = true;
                out_gps_denied = true;
            } else {
                // Kalman Gain K = P H^T S^-1 (4x2)
                double k[4][2]{};
                for (int i = 0; i < 4; ++i) {
                    const double p_i0 = mat4(p_, i, 0);
                    const double p_i1 = mat4(p_, i, 1);
                    k[i][0] = p_i0 * inv_s00 + p_i1 * inv_s10;
                    k[i][1] = p_i0 * inv_s01 + p_i1 * inv_s11;
                }

                // State update x = x + K * y
                for (int i = 0; i < 4; ++i) {
                    x_[static_cast<std::size_t>(i)] += k[i][0] * y0 + k[i][1] * y1;
                }

                // Covariance update P = (I - K H) P
                std::array<double, 16> upd_p = p_;
                for (int i = 0; i < 4; ++i) {
                    for (int j = 0; j < 4; ++j) {
                        mat4(upd_p, i, j) =
                            mat4(p_, i, j) - (k[i][0] * mat4(p_, 0, j) + k[i][1] * mat4(p_, 1, j));
                    }
                }
                p_ = upd_p;
                // Slowly wash out IMU bias while clean GPS lock is available
                imu_bias_ = imu_bias_ * 0.92;
            }
        }
    }

    // Clamp covariance trace to realistic upper bound
    mat4(p_, 0, 0) = std::clamp(mat4(p_, 0, 0), 0.25, 2500.0);
    mat4(p_, 1, 1) = std::clamp(mat4(p_, 1, 1), 0.25, 2500.0);

    out_est_pos = {x_[0], x_[1]};
    out_est_vel = {x_[2], x_[3]};
    out_cov_trace = mat4(p_, 0, 0) + mat4(p_, 1, 1);
}

} // namespace swarmsim
