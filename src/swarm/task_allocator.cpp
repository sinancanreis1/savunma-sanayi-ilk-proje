#include "swarmsim/swarm/task_allocator.hpp"

#include <algorithm>
#include <limits>
#include <unordered_map>

namespace swarmsim {

void TaskAllocator::allocate(std::vector<Uav>& uavs,
                             std::vector<Task>& tasks,
                             const CommNetwork& network,
                             std::uint64_t current_tick) {
    // Build fast lookup from UavId -> index
    std::unordered_map<UavId, std::size_t> id_to_idx;
    id_to_idx.reserve(uavs.size());
    for (std::size_t i = 0; i < uavs.size(); ++i) {
        id_to_idx[uavs[i].id] = i;
    }

    // 1. Failover Reclamation: release tasks assigned to LOST or RTB UAVs
    for (auto& task : tasks) {
        if (task.status == TaskStatus::Completed) continue;
        if (task.assigned_uav != kNoTask) {
            const auto it = id_to_idx.find(task.assigned_uav);
            const bool uav_invalid = (it == id_to_idx.end()) ||
                                     (uavs[it->second].state == UavState::Lost) ||
                                     (uavs[it->second].state == UavState::ReturnToBase);
            if (uav_invalid) {
                task.assigned_uav = kNoTask;
                task.status = TaskStatus::Unassigned;
            }
        }
    }

    // Clear stale task links on UAVs whose task was completed or reassigned
    for (auto& uav : uavs) {
        if (uav.state == UavState::Lost) {
            uav.assigned_task = kNoTask;
            continue;
        }
        if (uav.assigned_task != kNoTask) {
            bool valid = false;
            for (const auto& t : tasks) {
                if (t.id == uav.assigned_task &&
                    t.status != TaskStatus::Completed &&
                    t.assigned_uav == uav.id) {
                    valid = true;
                    break;
                }
            }
            if (!valid) {
                uav.assigned_task = kNoTask;
                if (uav.state == UavState::Transit || uav.state == UavState::Loiter) {
                    uav.state = UavState::Idle;
                }
            }
        }
    }

    // 2. Decentralized Cluster-Scoped Consensus Auction (CBBA-lite)
    // Each connected RF mesh cluster independently bids on unassigned tasks.
    for (const auto& cluster : network.clusters()) {
        // Collect idle/available UAVs in this cluster
        std::vector<std::size_t> free_uavs;
        for (std::size_t idx : cluster) {
            Uav& u = uavs[idx];
            if (u.state != UavState::Lost &&
                u.state != UavState::ReturnToBase &&
                u.battery > 0.18 &&
                u.assigned_task == kNoTask) {
                free_uavs.push_back(idx);
            }
        }
        if (free_uavs.empty()) continue;

        // Sort unassigned tasks by priority descending
        std::vector<std::size_t> open_tasks;
        for (std::size_t t = 0; t < tasks.size(); ++t) {
            if (tasks[t].status == TaskStatus::Unassigned) {
                open_tasks.push_back(t);
            }
        }
        std::sort(open_tasks.begin(), open_tasks.end(), [&](std::size_t a, std::size_t b) {
            return tasks[a].priority > tasks[b].priority;
        });

        for (std::size_t tidx : open_tasks) {
            if (free_uavs.empty()) break;

            Task& task = tasks[tidx];
            double best_bid = -std::numeric_limits<double>::infinity();
            std::size_t best_pos = 0;

            for (std::size_t k = 0; k < free_uavs.size(); ++k) {
                const Uav& u = uavs[free_uavs[k]];
                const double dist = u.est_pos.distance_to(task.position);
                // Bid rewards high priority, proximity, healthy battery, and good nav certainty
                const double nav_penalty = u.gps_denied ? 120.0 : 0.0;
                const double bid = (task.priority * 450.0) - dist + (u.battery * 220.0) - nav_penalty;
                if (bid > best_bid) {
                    best_bid = bid;
                    best_pos = k;
                }
            }

            const std::size_t winner_idx = free_uavs[best_pos];
            Uav& winner = uavs[winner_idx];
            winner.assigned_task = task.id;
            winner.state = UavState::Transit;
            winner.last_bid_score = best_bid;
            winner.last_heartbeat_tick = current_tick;
            winner.planned_path.clear();
            winner.path_index = 0;

            task.assigned_uav = winner.id;
            task.status = TaskStatus::Assigned;

            free_uavs.erase(free_uavs.begin() + static_cast<std::ptrdiff_t>(best_pos));
        }
    }
}

} // namespace swarmsim
