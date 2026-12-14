#include "vetronics/virtual_can_bus.hpp"

#include <algorithm>

namespace vetronics {

void VirtualCanBus::transmit(const VetCanFrame& frame) {
    tx_queue_.push_back(frame);
}

std::vector<VetCanFrame> VirtualCanBus::arbitrate_and_deliver(double dt_s) {
    // True CAN 2.0B non-destructive bitwise arbitration: lowest 29-bit CAN ID wins bus access first
    std::stable_sort(tx_queue_.begin(), tx_queue_.end(),
                     [](const VetCanFrame& a, const VetCanFrame& b) {
                         return a.id < b.id;
                     });

    frames_this_tick_ = static_cast<std::uint32_t>(tx_queue_.size());
    total_frames_ += frames_this_tick_;

    // Approximate extended 29-bit CAN frame size with bit-stuffing (~138 bits for DLC=8)
    double bits_sent = 0.0;
    for (const auto& f : tx_queue_) {
        bits_sent += 67.0 + static_cast<double>(f.dlc) * 9.0;
        sniffer_.push_back(f);
        if (sniffer_.size() > sniffer_cap_) {
            sniffer_.pop_front();
        }
    }

    const double capacity_bits = static_cast<double>(bitrate_bps_) * std::max(dt_s, 0.001);
    const double instant_load = (bits_sent / capacity_bits) * 100.0;
    bus_load_pct_ = 0.75 * bus_load_pct_ + 0.25 * instant_load;

    std::vector<VetCanFrame> delivered;
    delivered.swap(tx_queue_);
    return delivered;
}

void VirtualCanBus::clear() {
    tx_queue_.clear();
    sniffer_.clear();
    bus_load_pct_ = 0.0;
    total_frames_ = 0;
    frames_this_tick_ = 0;
}

} // namespace vetronics
