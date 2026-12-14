#include "swarmsim/gnc/path_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace swarmsim {

namespace {

struct Node {
    int idx{0};
    double f{0.0};
    bool operator>(const Node& o) const { return f > o.f; }
};

} // namespace

bool PathPlanner::is_blocked(const Vec2& pt,
                             const std::vector<NoFlyZone>& nfz_list,
                             double margin_m) const {
    for (const auto& nfz : nfz_list) {
        if (pt.distance_to(nfz.center) <= (nfz.radius + margin_m)) {
            return true;
        }
    }
    return false;
}

double PathPlanner::threat_cost(const Vec2& pt,
                                const std::vector<Jammer>& jammers) const {
    double penalty = 0.0;
    for (const auto& j : jammers) {
        if (!j.active) continue;
        const double d = pt.distance_to(j.position);
        if (d < j.radius_m) {
            const double ratio = 1.0 - (d / std::max(j.radius_m, 1.0));
            // Encourage routing around intense EW jammer cores without making targets unreachable
            penalty += ratio * ratio * 45.0;
        }
    }
    return penalty;
}

bool PathPlanner::has_line_of_sight(const Vec2& a,
                                    const Vec2& b,
                                    const std::vector<NoFlyZone>& nfz_list) const {
    const double dist = a.distance_to(b);
    const int steps = std::max(2, static_cast<int>(std::ceil(dist / (cell_size_m_ * 0.4))));
    for (int i = 1; i < steps; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(steps);
        const Vec2 pt = a + (b - a) * t;
        if (is_blocked(pt, nfz_list, 14.0)) {
            return false;
        }
    }
    return true;
}

std::vector<Vec2> PathPlanner::plan(const Vec2& start,
                                    const Vec2& goal,
                                    const WorldConfig& world,
                                    const std::vector<NoFlyZone>& nfz_list,
                                    const std::vector<Jammer>& jammers) const {
    const int cols = std::max(4, static_cast<int>(std::ceil(world.width_m / cell_size_m_)));
    const int rows = std::max(4, static_cast<int>(std::ceil(world.height_m / cell_size_m_)));

    auto to_grid = [&](const Vec2& p) -> std::pair<int, int> {
        const int gx = std::clamp(static_cast<int>(p.x / cell_size_m_), 0, cols - 1);
        const int gy = std::clamp(static_cast<int>(p.y / cell_size_m_), 0, rows - 1);
        return {gx, gy};
    };

    auto to_world = [&](int gx, int gy) -> Vec2 {
        return {(gx + 0.5) * cell_size_m_, (gy + 0.5) * cell_size_m_};
    };

    const auto [sx, sy] = to_grid(start);
    const auto [tx, ty] = to_grid(goal);

    const int start_idx = sy * cols + sx;
    const int goal_idx = ty * cols + tx;

    if (start_idx == goal_idx) {
        return {goal};
    }

    const int total = cols * rows;
    std::vector<double> g_score(static_cast<std::size_t>(total), std::numeric_limits<double>::infinity());
    std::vector<int> came_from(static_cast<std::size_t>(total), -1);
    std::vector<std::uint8_t> closed(static_cast<std::size_t>(total), 0);

    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;
    g_score[static_cast<std::size_t>(start_idx)] = 0.0;
    open.push({start_idx, start.distance_to(goal)});

    constexpr int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    constexpr int dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    constexpr double step_scale[8] = {1.0, 1.0, 1.0, 1.0, 1.41421356, 1.41421356, 1.41421356, 1.41421356};

    bool found = false;
    while (!open.empty()) {
        const Node cur = open.top();
        open.pop();

        if (closed[static_cast<std::size_t>(cur.idx)]) continue;
        closed[static_cast<std::size_t>(cur.idx)] = 1;

        if (cur.idx == goal_idx) {
            found = true;
            break;
        }

        const int cx = cur.idx % cols;
        const int cy = cur.idx / cols;

        for (int k = 0; k < 8; ++k) {
            const int nx = cx + dx[k];
            const int ny = cy + dy[k];
            if (nx < 0 || nx >= cols || ny < 0 || ny >= rows) continue;

            const int nidx = ny * cols + nx;
            if (closed[static_cast<std::size_t>(nidx)]) continue;

            const Vec2 wpt = to_world(nx, ny);
            if (nidx != goal_idx && is_blocked(wpt, nfz_list, 14.0)) {
                continue;
            }

            const double move_cost = step_scale[k] * cell_size_m_ + threat_cost(wpt, jammers);
            const double tentative_g = g_score[static_cast<std::size_t>(cur.idx)] + move_cost;
            if (tentative_g < g_score[static_cast<std::size_t>(nidx)]) {
                came_from[static_cast<std::size_t>(nidx)] = cur.idx;
                g_score[static_cast<std::size_t>(nidx)] = tentative_g;
                const double h = wpt.distance_to(goal);
                open.push({nidx, tentative_g + h});
            }
        }
    }

    if (!found) {
        return {goal};
    }

    std::vector<Vec2> raw_path;
    int cur = goal_idx;
    while (cur != -1 && cur != start_idx) {
        raw_path.push_back(to_world(cur % cols, cur / cols));
        cur = came_from[static_cast<std::size_t>(cur)];
    }
    std::reverse(raw_path.begin(), raw_path.end());
    if (!raw_path.empty()) {
        raw_path.back() = goal;
    } else {
        raw_path.push_back(goal);
    }

    // Line-of-sight smoothing (only collapse segments that stay outside NFZ and don't cut into jammer core)
    std::vector<Vec2> smoothed;
    Vec2 anchor = start;
    std::size_t idx = 0;
    while (idx < raw_path.size()) {
        std::size_t best = idx;
        for (std::size_t probe = raw_path.size() - 1; probe > idx; --probe) {
            const Vec2 mid = (anchor + raw_path[probe]) * 0.5;
            if (has_line_of_sight(anchor, raw_path[probe], nfz_list) &&
                threat_cost(mid, jammers) < 8.0) {
                best = probe;
                break;
            }
        }
        smoothed.push_back(raw_path[best]);
        anchor = raw_path[best];
        idx = best + 1;
    }

    return smoothed;
}

} // namespace swarmsim
