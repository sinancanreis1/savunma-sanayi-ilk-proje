#include "swarmsim/ew/ew_environment.hpp"

#include <algorithm>
#include <cmath>

namespace swarmsim {

namespace {

constexpr double kThermalNoiseDbm = -95.0;
constexpr double kTxPowerDbm = 24.0;
constexpr double kPathLossExp = 2.4;

double dbm_to_mw(double dbm) {
    return std::pow(10.0, dbm / 10.0);
}

double received_power_dbm(double tx_dbm, double dist_m) {
    const double d = std::max(dist_m, 1.0);
    // Simplified free-space + tactical clutter log-distance model at 2.4 GHz
    const double pl_db = 40.0 + 10.0 * kPathLossExp * std::log10(d);
    return tx_dbm - pl_db;
}

} // namespace

double EwEnvironment::compute_rf_sinr_db(const Vec2& tx_pos,
                                         const Vec2& rx_pos,
                                         double max_range_m,
                                         const std::vector<Jammer>& jammers) {
    const double dist = tx_pos.distance_to(rx_pos);
    if (dist > max_range_m) {
        return -40.0;
    }

    const double rx_sig_mw = dbm_to_mw(received_power_dbm(kTxPowerDbm, dist));
    double interference_mw = dbm_to_mw(kThermalNoiseDbm);

    for (const auto& j : jammers) {
        if (!j.active || j.type != JammerType::RfJammer) {
            continue;
        }
        const double dj = rx_pos.distance_to(j.position);
        // Scale effective jamming strength smoothly relative to jammer nominal radius
        if (dj <= j.radius_m * 1.8) {
            const double scaled_dist = std::max(dj * (140.0 / std::max(j.radius_m, 1.0)), 1.0);
            interference_mw += dbm_to_mw(received_power_dbm(j.power_dbm, scaled_dist));
        }
    }

    const double sinr_linear = rx_sig_mw / std::max(interference_mw, 1e-18);
    return 10.0 * std::log10(sinr_linear);
}

double EwEnvironment::packet_loss_from_sinr(double sinr_db) {
    // Sigmoid transition around 4 dB SINR threshold
    if (sinr_db >= 16.0) return 0.0;
    if (sinr_db <= -8.0) return 1.0;
    const double x = (sinr_db - 4.0) * 0.45;
    return 1.0 / (1.0 + std::exp(x));
}

GpsMeasurement EwEnvironment::sample_gps(const Vec2& true_pos,
                                         const std::vector<Jammer>& jammers,
                                         DeterministicRng& rng) {
    GpsMeasurement meas;
    meas.valid = true;
    meas.noise_std_m = 2.0;
    meas.spoofed = false;

    Vec2 offset{0.0, 0.0};

    for (const auto& j : jammers) {
        if (!j.active) continue;
        const double d = true_pos.distance_to(j.position);
        if (j.type == JammerType::GpsJammer && d <= j.radius_m) {
            // Complete GPS lock loss inside jammer envelope
            meas.valid = false;
            return meas;
        }
        if (j.type == JammerType::GpsSpoofer && d <= j.radius_m) {
            // Injects coherent deceptive position offset
            const double factor = std::clamp(1.2 - (d / std::max(j.radius_m, 1.0)), 0.35, 1.0);
            offset += j.spoof_offset * factor;
            meas.spoofed = true;
        }
    }

    meas.measured_pos = {
        true_pos.x + offset.x + rng.gaussian(0.0, meas.noise_std_m),
        true_pos.y + offset.y + rng.gaussian(0.0, meas.noise_std_m)
    };
    return meas;
}

double EwEnvironment::local_rf_quality_db(const Vec2& pos,
                                          const std::vector<Jammer>& jammers) {
    // Evaluate reference link quality at 120m nominal peer distance
    const Vec2 ref_peer{pos.x + 120.0, pos.y};
    return compute_rf_sinr_db(ref_peer, pos, 500.0, jammers);
}

} // namespace swarmsim
