#pragma once

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <string_view>

namespace swarmsim {

// Lightweight zero-dependency JSON builder optimized for high-frequency telemetry frames.
class JsonWriter {
public:
    explicit JsonWriter(std::size_t reserve_bytes = 4096) {
        buf_.reserve(reserve_bytes);
    }

    void reset() { buf_.clear(); }
    [[nodiscard]] const std::string& str() const { return buf_; }

    void begin_object() { buf_.push_back('{'); }
    void end_object() { buf_.push_back('}'); }
    void begin_array() { buf_.push_back('['); }
    void end_array() { buf_.push_back(']'); }
    void comma() { buf_.push_back(','); }

    void key(std::string_view k) {
        string_val(k);
        buf_.push_back(':');
    }

    void string_val(std::string_view s) {
        buf_.push_back('"');
        for (char c : s) {
            if (c == '"' || c == '\\') {
                buf_.push_back('\\');
                buf_.push_back(c);
            } else if (c == '\n') {
                buf_.append("\\n");
            } else {
                buf_.push_back(c);
            }
        }
        buf_.push_back('"');
    }

    void bool_val(bool b) { buf_.append(b ? "true" : "false"); }

    void uint_val(std::uint64_t v) {
        char tmp[32];
        const int n = std::snprintf(tmp, sizeof(tmp), "%llu", static_cast<unsigned long long>(v));
        if (n > 0) buf_.append(tmp, static_cast<std::size_t>(n));
    }

    void int_val(std::int64_t v) {
        char tmp[32];
        const int n = std::snprintf(tmp, sizeof(tmp), "%lld", static_cast<long long>(v));
        if (n > 0) buf_.append(tmp, static_cast<std::size_t>(n));
    }

    void double_val(double v, int precision = 2) {
        if (!std::isfinite(v)) {
            buf_.append("0");
            return;
        }
        char fmt[8];
        std::snprintf(fmt, sizeof(fmt), "%%.%df", precision);
        char tmp[64];
        const int n = std::snprintf(tmp, sizeof(tmp), fmt, v);
        if (n > 0) buf_.append(tmp, static_cast<std::size_t>(n));
    }

private:
    std::string buf_;
};

} // namespace swarmsim
