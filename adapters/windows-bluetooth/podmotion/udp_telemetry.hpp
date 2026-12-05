#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>

#include "battery.hpp"
#include "motion.hpp"

namespace telemetry {
enum class OutputMode : std::uint8_t {
    opentrack_binary = 0,
    json_stream = 1,
    dual_stream = 2,
};

inline constexpr std::uint16_t default_opentrack_port = 4242;
inline constexpr std::uint16_t default_json_port = 4243;

struct UdpConfig {
    OutputMode mode = OutputMode::opentrack_binary;
    std::uint16_t opentrack_port = default_opentrack_port;
    std::uint16_t json_port = default_json_port;
    constexpr bool operator==(const UdpConfig&) const = default;
};

inline constexpr bool valid_port(std::uint32_t port) {
    return port >= 1024 && port <= 65535;
}

inline constexpr bool valid_udp_config(const UdpConfig& cfg) {
    if (!valid_port(cfg.opentrack_port) || !valid_port(cfg.json_port)) return false;
    if (cfg.mode == OutputMode::dual_stream && cfg.opentrack_port == cfg.json_port) return false;
    return cfg.mode == OutputMode::opentrack_binary ||
           cfg.mode == OutputMode::json_stream ||
           cfg.mode == OutputMode::dual_stream;
}

inline constexpr UdpConfig udp_config_from_profile(std::uint32_t mode, std::uint32_t opentrack_port,
                                                   std::uint32_t json_port) {
    if (mode > static_cast<std::uint32_t>(OutputMode::dual_stream) ||
        !valid_port(opentrack_port) || !valid_port(json_port)) return {};
    const UdpConfig candidate{static_cast<OutputMode>(mode), static_cast<std::uint16_t>(opentrack_port),
                              static_cast<std::uint16_t>(json_port)};
    return valid_udp_config(candidate) ? candidate : UdpConfig{};
}

inline constexpr std::uint64_t pack_udp_config(const UdpConfig& cfg) noexcept {
    return static_cast<std::uint64_t>(cfg.mode) |
           (static_cast<std::uint64_t>(cfg.opentrack_port) << 8) |
           (static_cast<std::uint64_t>(cfg.json_port) << 24);
}

inline constexpr UdpConfig unpack_udp_config(std::uint64_t packed) noexcept {
    return {static_cast<OutputMode>(static_cast<std::uint8_t>(packed)),
            static_cast<std::uint16_t>(packed >> 8),
            static_cast<std::uint16_t>(packed >> 24)};
}

inline constexpr bool sends_opentrack_binary(OutputMode mode) {
    return mode == OutputMode::opentrack_binary || mode == OutputMode::dual_stream;
}

inline constexpr bool sends_json_stream(OutputMode mode) {
    return mode == OutputMode::json_stream || mode == OutputMode::dual_stream;
}

inline std::wstring format_endpoint_summary(const UdpConfig& cfg) {
    switch (cfg.mode) {
        case OutputMode::opentrack_binary:
            return L"UDP 127.0.0.1:" + std::to_wstring(cfg.opentrack_port) + L" · OpenTrack 二进制";
        case OutputMode::json_stream:
            return L"UDP 127.0.0.1:" + std::to_wstring(cfg.json_port) + L" · JSON 传感器流";
        case OutputMode::dual_stream:
            return L"双路 UDP :" + std::to_wstring(cfg.opentrack_port) + L" (二进制) + :" +
                   std::to_wstring(cfg.json_port) + L" (JSON)";
    }
    return L"UDP 127.0.0.1:4242";
}

struct FramePacket {
    std::uint64_t seq = 0;
    std::uint64_t elapsed_ms = 0;
    std::uint8_t service = 16;
    std::array<double, 6> opentrack_pose{};
    motion::Rotation relative_quat{};
    motion::Rotation raw_quat{};
    airpods::BatteryLevels battery{};
};

namespace detail {
struct JsonWriter {
    std::span<char> buf;
    std::size_t pos = 0;
    bool overflow = false;

    void put_char(char ch) noexcept {
        if (pos < buf.size()) buf[pos++] = ch;
        else overflow = true;
    }

    void put_str(std::string_view sv) noexcept {
        if (pos + sv.size() <= buf.size()) {
            for (char ch : sv) buf[pos++] = ch;
        } else {
            overflow = true;
        }
    }

    void put_uint(std::uint64_t v) noexcept {
        char tmp[24];
        std::size_t n = 0;
        do {
            tmp[n++] = static_cast<char>('0' + (v % 10));
            v /= 10;
        } while (v > 0);
        while (n > 0) put_char(tmp[--n]);
    }

    // Locale-independent fixed-point formatter (2..5 fractional digits).
    void put_fixed(double value, unsigned decimals) noexcept {
        std::uint64_t scale = 1;
        for (unsigned i = 0; i < decimals; ++i) scale *= 10;
        const double scaled = std::round(std::abs(value) * static_cast<double>(scale));
        if (!std::isfinite(scaled) || scaled >= 0x1p64) {
            put_str("0.0");
            return;
        }
        const auto mag = static_cast<std::uint64_t>(scaled);
        if (value < 0.0 && mag != 0) put_char('-');
        put_uint(mag / scale);
        put_char('.');
        auto frac = mag % scale;
        char digits[8];
        for (unsigned i = 0; i < decimals; ++i) {
            digits[decimals - 1 - i] = static_cast<char>('0' + (frac % 10));
            frac /= 10;
        }
        put_str(std::string_view(digits, decimals));
    }

    void put_opt_uint(std::optional<unsigned> v) noexcept {
        if (v) put_uint(*v);
        else put_str("null");
    }

    void put_quat(const motion::Rotation& q) noexcept {
        put_char('[');
        put_fixed(q.x, 5);
        put_char(',');
        put_fixed(q.y, 5);
        put_char(',');
        put_fixed(q.z, 5);
        put_char(',');
        put_fixed(q.w, 5);
        put_char(']');
    }
};
}  // namespace detail

inline std::size_t format_json_packet(const FramePacket& frame, std::span<char> out) noexcept {
    if (out.empty()) return 0;
    detail::JsonWriter w{out};
    w.put_str("{\"app\":\"PodMotion\",\"seq\":");
    w.put_uint(frame.seq);
    w.put_str(",\"t_ms\":");
    w.put_uint(frame.elapsed_ms);
    w.put_str(",\"service\":");
    w.put_uint(frame.service);
    w.put_str(",\"euler_deg\":{\"yaw\":");
    w.put_fixed(frame.opentrack_pose[3], 2);
    w.put_str(",\"pitch\":");
    w.put_fixed(frame.opentrack_pose[4], 2);
    w.put_str(",\"roll\":");
    w.put_fixed(frame.opentrack_pose[5], 2);
    w.put_str("},\"quat_rel\":");
    w.put_quat(frame.relative_quat);
    w.put_str(",\"quat_raw\":");
    w.put_quat(frame.raw_quat);
    w.put_str(",\"battery\":{\"left\":");
    w.put_opt_uint(frame.battery.left);
    w.put_str(",\"right\":");
    w.put_opt_uint(frame.battery.right);
    w.put_str(",\"case\":");
    w.put_opt_uint(frame.battery.charging_case);
    w.put_str("}}\n");
    return w.overflow ? 0 : w.pos;
}
}  // namespace telemetry
