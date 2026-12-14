#pragma once

#include <cmath>
#include <cstdint>

namespace swarmsim {

// Deterministic Xoshiro256++ PRNG seeded via SplitMix64.
// Guarantees identical trajectories across platforms/compilers for V&V replay.
class DeterministicRng {
public:
    explicit DeterministicRng(std::uint64_t seed = 42) { reseed(seed); }

    void reseed(std::uint64_t seed) {
        std::uint64_t z = seed;
        for (auto& s : state_) {
            z += 0x9e3779b97f4a7c15ULL;
            std::uint64_t x = z;
            x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
            x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
            s = x ^ (x >> 31);
        }
        has_spare_gaussian_ = false;
    }

    std::uint64_t next_u64() {
        const std::uint64_t result = rotl(state_[0] + state_[3], 23) + state_[0];
        const std::uint64_t t = state_[1] << 17;
        state_[2] ^= state_[0];
        state_[3] ^= state_[1];
        state_[1] ^= state_[2];
        state_[0] ^= state_[3];
        state_[2] ^= t;
        state_[3] = rotl(state_[3], 45);
        return result;
    }

    // Uniform in [0, 1)
    double uniform01() {
        return static_cast<double>(next_u64() >> 11) * (1.0 / 9007199254740992.0);
    }

    double uniform(double lo, double hi) {
        return lo + (hi - lo) * uniform01();
    }

    // Standard normal N(0, 1) via Box-Muller transform
    double gaussian(double mean = 0.0, double stddev = 1.0) {
        if (has_spare_gaussian_) {
            has_spare_gaussian_ = false;
            return mean + stddev * spare_gaussian_;
        }
        double u1 = uniform01();
        if (u1 < 1e-12) u1 = 1e-12;
        const double u2 = uniform01();
        const double r = std::sqrt(-2.0 * std::log(u1));
        const double theta = 2.0 * 3.14159265358979323846 * u2;
        spare_gaussian_ = r * std::sin(theta);
        has_spare_gaussian_ = true;
        return mean + stddev * (r * std::cos(theta));
    }

private:
    static constexpr std::uint64_t rotl(std::uint64_t x, int k) {
        return (x << k) | (x >> (64 - k));
    }

    std::uint64_t state_[4]{};
    bool has_spare_gaussian_{false};
    double spare_gaussian_{0.0};
};

} // namespace swarmsim
