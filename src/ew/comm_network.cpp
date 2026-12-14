#include "swarmsim/ew/comm_network.hpp"
#include "swarmsim/ew/ew_environment.hpp"

#include <algorithm>
#include <queue>

namespace swarmsim {

void CommNetwork::update(const std::vector<Uav>& uavs,
                         const UavConfig& uav_cfg,
                         const std::vector<Jammer>& jammers,
                         DeterministicRng& rng) {
    const std::size_t n = uavs.size();
    links_.clear();
    clusters_.clear();
    cluster_id_of_.assign(n, -1);

    std::vector<std::vector<std::size_t>> adj(n);

    for (std::size_t i = 0; i < n; ++i) {
        if (uavs[i].state == UavState::Lost) continue;
        for (std::size_t j = i + 1; j < n; ++j) {
            if (uavs[j].state == UavState::Lost) continue;

            const double dist = uavs[i].true_pos.distance_to(uavs[j].true_pos);
            if (dist > uav_cfg.comm_range_m) continue;

            // Bidirectional worst-case SINR
            const double sinr_ij = EwEnvironment::compute_rf_sinr_db(
                uavs[i].true_pos, uavs[j].true_pos, uav_cfg.comm_range_m, jammers);
            const double sinr_ji = EwEnvironment::compute_rf_sinr_db(
                uavs[j].true_pos, uavs[i].true_pos, uav_cfg.comm_range_m, jammers);
            const double sinr = std::min(sinr_ij, sinr_ji);
            const double loss = EwEnvironment::packet_loss_from_sinr(sinr);

            // Probabilistic packet delivery under jamming
            const bool link_up = (sinr > 0.5) && (rng.uniform01() >= loss * 0.65);
            if (link_up) {
                links_.push_back(CommLink{
                    uavs[i].id, uavs[j].id, sinr, loss, true
                });
                adj[i].push_back(j);
                adj[j].push_back(i);
            }
        }
    }

    // BFS connected components to form tactical mesh clusters
    int cid = 0;
    for (std::size_t i = 0; i < n; ++i) {
        if (uavs[i].state == UavState::Lost || cluster_id_of_[i] != -1) continue;

        std::vector<std::size_t> comp;
        std::queue<std::size_t> q;
        q.push(i);
        cluster_id_of_[i] = cid;

        while (!q.empty()) {
            const std::size_t cur = q.front();
            q.pop();
            comp.push_back(cur);
            for (std::size_t nb : adj[cur]) {
                if (cluster_id_of_[nb] == -1) {
                    cluster_id_of_[nb] = cid;
                    q.push(nb);
                }
            }
        }

        clusters_.push_back(std::move(comp));
        ++cid;
    }
}

bool CommNetwork::can_communicate(std::size_t idx_a, std::size_t idx_b) const {
    if (idx_a >= cluster_id_of_.size() || idx_b >= cluster_id_of_.size()) {
        return false;
    }
    const int ca = cluster_id_of_[idx_a];
    return ca != -1 && ca == cluster_id_of_[idx_b];
}

} // namespace swarmsim
