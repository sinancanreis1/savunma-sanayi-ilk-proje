#pragma once

#include "vetronics/can_frame.h"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

namespace vetronics {

// Simulates a deterministic 500 kbps CAN 2.0B bus with true lowest-ID-wins arbitration,
// bus-load telemetry, and ring-buffered frame sniffing for live Vetronics inspection.
class VirtualCanBus {
public:
    explicit VirtualCanBus(std::uint32_t bitrate_bps = 500000U, std::size_t sniffer_cap = 40U)
        : bitrate_bps_(bitrate_bps), sniffer_cap_(sniffer_cap) {}

    // Enqueues a frame for arbitration in the current tick.
    void transmit(const VetCanFrame& frame);

    // Arbitrates all queued frames (lowest 29-bit CAN ID wins priority),
    // updates bus load percentage, and returns ordered delivered frames.
    std::vector<VetCanFrame> arbitrate_and_deliver(double dt_s);

    void clear();

    [[nodiscard]] const std::deque<VetCanFrame>& sniffer_ring() const { return sniffer_; }
    [[nodiscard]] double bus_load_pct() const { return bus_load_pct_; }
    [[nodiscard]] std::uint64_t total_frames() const { return total_frames_; }
    [[nodiscard]] std::uint32_t frames_this_tick() const { return frames_this_tick_; }

private:
    std::uint32_t bitrate_bps_{500000U};
    std::size_t sniffer_cap_{40U};
    std::vector<VetCanFrame> tx_queue_;
    std::deque<VetCanFrame> sniffer_;
    double bus_load_pct_{0.0};
    std::uint64_t total_frames_{0};
    std::uint32_t frames_this_tick_{0};
};

} // namespace vetronics
