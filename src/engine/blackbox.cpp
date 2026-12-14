#include "swarmsim/engine/blackbox.hpp"

namespace swarmsim {

bool BlackboxRecorder::open(const std::string& path) {
    close();
    file_.open(path, std::ios::out | std::ios::trunc);
    frames_written_ = 0;
    return file_.is_open();
}

void BlackboxRecorder::write_frame(const std::string& json_line) {
    if (!file_.is_open()) return;
    file_ << json_line << '\n';
    ++frames_written_;
}

void BlackboxRecorder::close() {
    if (file_.is_open()) {
        file_.flush();
        file_.close();
    }
}

} // namespace swarmsim
