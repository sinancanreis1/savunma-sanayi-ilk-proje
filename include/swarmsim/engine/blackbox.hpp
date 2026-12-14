#pragma once

#include "swarmsim/core/types.hpp"

#include <fstream>
#include <string>

namespace swarmsim {

// Records deterministic NDJSON telemetry frames to disk for post-mission V&V analysis.
class BlackboxRecorder {
public:
    bool open(const std::string& path);
    void write_frame(const std::string& json_line);
    void close();
    [[nodiscard]] bool is_open() const { return file_.is_open(); }
    [[nodiscard]] std::uint64_t frames_written() const { return frames_written_; }

private:
    std::ofstream file_;
    std::uint64_t frames_written_{0};
};

} // namespace swarmsim
