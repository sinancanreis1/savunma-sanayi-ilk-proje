#pragma once

#include "swarmsim/core/json_writer.hpp"
#include "swarmsim/core/rng.hpp"
#include "swarmsim/core/types.hpp"
#include "swarmsim/engine/blackbox.hpp"
#include "swarmsim/ew/comm_network.hpp"
#include "swarmsim/gnc/ekf_navigator.hpp"
#include "swarmsim/gnc/path_planner.hpp"

#include <string>
#include <vector>

namespace swarmsim {

enum class ScenarioPreset : std::uint8_t {
    DefaultEwMission = 0,
    GpsSpoofGauntlet,
    Stress100Uav
};

class SimulationEngine {
public:
    explicit SimulationEngine(const WorldConfig& world_cfg = {},
                              const UavConfig& uav_cfg = {});

    void load_preset(ScenarioPreset preset, std::uint64_t seed = 42);
    void reset();

    // Advances deterministic simulation by exactly one fixed dt_s tick.
    void step();

    // Runtime C2 commands (used by live UI bridge and V&V tests)
    JammerId add_jammer(JammerType type, Vec2 pos, double radius_m, double power_dbm = 48.0);
    bool remove_jammer(JammerId id);
    bool toggle_jammer(JammerId id);
    bool disable_uav(UavId id);
    TaskId add_task(Vec2 pos, double priority = 2.0, double loiter_s = 4.0);
    bool enable_blackbox(const std::string& filepath);

    // Accessors
    [[nodiscard]] const WorldConfig& world_config() const { return world_cfg_; }
    [[nodiscard]] const UavConfig& uav_config() const { return uav_cfg_; }
    [[nodiscard]] const std::vector<Uav>& uavs() const { return uavs_; }
    [[nodiscard]] const std::vector<Task>& tasks() const { return tasks_; }
    [[nodiscard]] const std::vector<Jammer>& jammers() const { return jammers_; }
    [[nodiscard]] const std::vector<NoFlyZone>& no_fly_zones() const { return nfz_list_; }
    [[nodiscard]] const CommNetwork& comm_network() const { return comm_network_; }
    [[nodiscard]] const SimMetrics& metrics() const { return metrics_; }

    // Serializes full state snapshot as compact JSON (reuses internal buffer).
    [[nodiscard]] const std::string& serialize_state_json();

private:
    void replan_uav_path(Uav& uav, const Vec2& goal);
    void update_metrics(double step_ms);

    WorldConfig world_cfg_{};
    UavConfig uav_cfg_{};
    ScenarioPreset active_preset_{ScenarioPreset::DefaultEwMission};

    DeterministicRng rng_{42};
    CommNetwork comm_network_{};
    PathPlanner path_planner_{25.0};
    BlackboxRecorder blackbox_{};
    JsonWriter json_{32768};

    std::vector<Uav> uavs_;
    std::vector<EkfNavigator> navigators_;
    std::vector<Task> tasks_;
    std::vector<Jammer> jammers_;
    std::vector<NoFlyZone> nfz_list_;
    SimMetrics metrics_{};

    JammerId next_jammer_id_{1};
    TaskId next_task_id_{1};
};

} // namespace swarmsim
