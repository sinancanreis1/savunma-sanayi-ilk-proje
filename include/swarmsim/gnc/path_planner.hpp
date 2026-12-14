#pragma once

#include "swarmsim/core/types.hpp"

#include <vector>

namespace swarmsim {

// Grid-based A* path planner that avoids No-Fly Zones and penalizes known EW jammer cores,
// followed by line-of-sight waypoint smoothing.
class PathPlanner {
public:
    explicit PathPlanner(double cell_size_m = 25.0) : cell_size_m_(cell_size_m) {}

    [[nodiscard]] std::vector<Vec2> plan(const Vec2& start,
                                         const Vec2& goal,
                                         const WorldConfig& world,
                                         const std::vector<NoFlyZone>& nfz_list,
                                         const std::vector<Jammer>& jammers) const;

private:
    double cell_size_m_{25.0};

    [[nodiscard]] bool is_blocked(const Vec2& pt,
                                  const std::vector<NoFlyZone>& nfz_list,
                                  double margin_m) const;

    [[nodiscard]] double threat_cost(const Vec2& pt,
                                     const std::vector<Jammer>& jammers) const;

    [[nodiscard]] bool has_line_of_sight(const Vec2& a,
                                         const Vec2& b,
                                         const std::vector<NoFlyZone>& nfz_list) const;
};

} // namespace swarmsim
