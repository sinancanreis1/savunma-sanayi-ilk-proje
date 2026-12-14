#pragma once

#include "swarmsim/core/types.hpp"
#include "swarmsim/ew/comm_network.hpp"

#include <vector>

namespace swarmsim {

// Decentralized cluster-scoped auction allocator (CBBA-lite).
// Each connected RF cluster runs local bidding over open tasks and automatically
// reclaims tasks whose assigned UAV is LOST or out of battery/RTB.
class TaskAllocator {
public:
    static void allocate(std::vector<Uav>& uavs,
                         std::vector<Task>& tasks,
                         const CommNetwork& network,
                         std::uint64_t current_tick);
};

} // namespace swarmsim
