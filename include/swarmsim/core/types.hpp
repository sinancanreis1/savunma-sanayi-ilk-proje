#pragma once

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace swarmsim {

using UavId = std::uint32_t;
using TaskId = std::uint32_t;
using JammerId = std::uint32_t;

inline constexpr TaskId kNoTask = std::numeric_limits<TaskId>::max();
inline constexpr double kPi = 3.14159265358979323846;

struct Vec2 {
    double x{0.0};
    double y{0.0};

    constexpr Vec2() = default;
    constexpr Vec2(double x_, double y_) : x(x_), y(y_) {}

    constexpr Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
    constexpr Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
    constexpr Vec2 operator*(double s) const { return {x * s, y * s}; }
    constexpr Vec2 operator/(double s) const { return {x / s, y / s}; }

    Vec2& operator+=(const Vec2& o) {
        x += o.x;
        y += o.y;
        return *this;
    }
    Vec2& operator-=(const Vec2& o) {
        x -= o.x;
        y -= o.y;
        return *this;
    }

    [[nodiscard]] double norm_sq() const { return x * x + y * y; }
    [[nodiscard]] double norm() const { return std::sqrt(norm_sq()); }

    [[nodiscard]] Vec2 normalized() const {
        const double n = norm();
        if (n < 1e-9) {
            return {0.0, 0.0};
        }
        return {x / n, y / n};
    }

    [[nodiscard]] double dot(const Vec2& o) const { return x * o.x + y * o.y; }
    [[nodiscard]] double distance_to(const Vec2& o) const { return (*this - o).norm(); }
};

inline double wrap_angle(double rad) {
    while (rad > kPi) rad -= 2.0 * kPi;
    while (rad < -kPi) rad += 2.0 * kPi;
    return rad;
}

enum class UavState : std::uint8_t {
    Idle = 0,
    Transit,
    Loiter,
    ReturnToBase,
    Lost
};

inline const char* to_string(UavState s) {
    switch (s) {
        case UavState::Idle: return "IDLE";
        case UavState::Transit: return "TRANSIT";
        case UavState::Loiter: return "LOITER";
        case UavState::ReturnToBase: return "RTB";
        case UavState::Lost: return "LOST";
    }
    return "UNKNOWN";
}

enum class TaskStatus : std::uint8_t {
    Unassigned = 0,
    Assigned,
    InProgress,
    Completed
};

inline const char* to_string(TaskStatus s) {
    switch (s) {
        case TaskStatus::Unassigned: return "UNASSIGNED";
        case TaskStatus::Assigned: return "ASSIGNED";
        case TaskStatus::InProgress: return "IN_PROGRESS";
        case TaskStatus::Completed: return "COMPLETED";
    }
    return "UNKNOWN";
}

enum class JammerType : std::uint8_t {
    RfJammer = 0,
    GpsJammer,
    GpsSpoofer
};

inline const char* to_string(JammerType t) {
    switch (t) {
        case JammerType::RfJammer: return "RF_JAMMER";
        case JammerType::GpsJammer: return "GPS_JAMMER";
        case JammerType::GpsSpoofer: return "GPS_SPOOFER";
    }
    return "UNKNOWN";
}

struct Task {
    TaskId id{0};
    std::string label;
    Vec2 position{};
    double priority{1.0};        // 1.0 - 5.0
    double required_loiter_s{4.0};
    double progress_s{0.0};
    TaskStatus status{TaskStatus::Unassigned};
    UavId assigned_uav{kNoTask};
};

struct NoFlyZone {
    std::uint32_t id{0};
    std::string label;
    Vec2 center{};
    double radius{60.0};
};

struct Jammer {
    JammerId id{0};
    std::string label;
    JammerType type{JammerType::RfJammer};
    Vec2 position{};
    double power_dbm{45.0};      // Effective radiated power in dBm
    double radius_m{220.0};      // Visual/nominal effective radius
    Vec2 spoof_offset{75.0, -55.0}; // Used when type == GpsSpoofer
    bool active{true};
};

struct CommLink {
    UavId from{0};
    UavId to{0};
    double snr_db{0.0};
    double packet_loss{0.0};
    bool connected{false};
};

struct UavConfig {
    double max_speed_mps{28.0};
    double min_speed_mps{6.0};
    double max_turn_rate_rps{1.45};   // rad/s
    double max_accel_mps2{12.0};
    double safety_radius_m{22.0};
    double comm_range_m{360.0};
    double battery_drain_per_s{0.0008};
};

struct Uav {
    UavId id{0};
    std::string callsign;
    UavState state{UavState::Idle};

    // Ground truth (physical world state)
    Vec2 true_pos{};
    Vec2 true_vel{};
    double true_heading_rad{0.0};

    // Estimated state (onboard GNC / EKF output)
    Vec2 est_pos{};
    Vec2 est_vel{};
    double est_cov_trace{1.0};

    // Navigation & EW status
    bool gps_denied{false};
    bool gps_spoof_detected{false};
    double rf_snr_db{30.0};
    double battery{1.0}; // 0.0 - 1.0

    // Mission & Guidance
    Vec2 home_pos{};
    TaskId assigned_task{kNoTask};
    std::vector<Vec2> planned_path;
    std::size_t path_index{0};

    // Distributed consensus tracking
    std::uint64_t last_heartbeat_tick{0};
    double last_bid_score{0.0};
};

struct WorldConfig {
    double width_m{1200.0};
    double height_m{800.0};
    double dt_s{0.05}; // 20 Hz fixed-step deterministic simulation
    std::uint64_t seed{42};
};

struct SimMetrics {
    std::uint64_t tick{0};
    double sim_time_s{0.0};
    double last_step_ms{0.0};
    std::uint32_t active_uavs{0};
    std::uint32_t lost_uavs{0};
    std::uint32_t gps_denied_uavs{0};
    std::uint32_t spoof_alerts{0};
    std::uint32_t completed_tasks{0};
    std::uint32_t total_tasks{0};
    std::uint32_t collision_events{0};
    std::uint32_t active_comm_links{0};
    double avg_nav_error_m{0.0};
    double max_nav_error_m{0.0};
};

} // namespace swarmsim
