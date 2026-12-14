#pragma once

#include "swarmsim/core/rng.hpp"
#include "swarmsim/core/types.hpp"

#include <vector>

namespace swarmsim {

struct GpsMeasurement {
    bool valid{false};
    Vec2 measured_pos{};
    double noise_std_m{2.5};
    bool spoofed{false};
};

// Models RF path-loss, electronic warfare jamming interference, and GPS denial/spoofing.
class EwEnvironment {
public:
    // Computes received RF Signal-to-Noise-plus-Interference Ratio (SINR) in dB
    // between two positions given active RF jammers.
    [[nodiscard]] static double compute_rf_sinr_db(const Vec2& tx_pos,
                                                   const Vec2& rx_pos,
                                                   double max_range_m,
                                                   const std::vector<Jammer>& jammers);

    // Computes packet loss probability [0, 1] from SINR in dB.
    [[nodiscard]] static double packet_loss_from_sinr(double sinr_db);

    // Generates a noisy GPS measurement at true_pos, accounting for GPS jammers & spoofers.
    [[nodiscard]] static GpsMeasurement sample_gps(const Vec2& true_pos,
                                                   const std::vector<Jammer>& jammers,
                                                   DeterministicRng& rng);

    // Evaluates local RF interference power at a single point (for HUD SNR indicator).
    [[nodiscard]] static double local_rf_quality_db(const Vec2& pos,
                                                    const std::vector<Jammer>& jammers);
};

} // namespace swarmsim
