#pragma once

#include "swarmsim/core/rng.hpp"
#include "swarmsim/core/types.hpp"

#include <vector>

namespace swarmsim {

// Builds the dynamic tactical RF mesh topology under jamming conditions
// and partitions UAVs into connected communication clusters.
class CommNetwork {
public:
    void update(const std::vector<Uav>& uavs,
                const UavConfig& uav_cfg,
                const std::vector<Jammer>& jammers,
                DeterministicRng& rng);

    [[nodiscard]] const std::vector<CommLink>& links() const { return links_; }
    [[nodiscard]] const std::vector<std::vector<std::size_t>>& clusters() const { return clusters_; }
    [[nodiscard]] bool can_communicate(std::size_t idx_a, std::size_t idx_b) const;

private:
    std::vector<CommLink> links_;
    std::vector<std::vector<std::size_t>> clusters_;
    std::vector<int> cluster_id_of_;
};

} // namespace swarmsim
