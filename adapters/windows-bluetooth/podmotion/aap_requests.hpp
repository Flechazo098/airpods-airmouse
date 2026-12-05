#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <span>

#include "motion.hpp"

namespace aap {
inline constexpr std::array<std::uint8_t, 16> hello{0, 0, 4, 0, 1, 0, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0};
inline constexpr std::array<std::uint8_t, 14> features{4, 0, 4, 0, 0x4d, 0, 0xd7, 0, 0, 0, 0, 0, 0, 0};
inline constexpr std::array<std::uint8_t, 10> notifications{4, 0, 4, 0, 0x0f, 0, 255, 255, 255, 255};
inline constexpr std::array<std::uint8_t, 11> stem_clicks_on{4, 0, 4, 0, 9, 0, 0x39, 3, 0, 0, 0};
inline constexpr std::array<std::uint8_t, 11> stem_clicks_off{4, 0, 4, 0, 9, 0, 0x39, 0, 0, 0, 0};

inline bool valid_service_request(motion::Bytes packet, bool* active_stream = nullptr) {
    if (packet.size() != 27) return false;
    if (!std::equal(std::begin(motion::sensor_header), std::end(motion::sensor_header), packet.begin()))
        return false;
    const std::uint8_t service = packet[17];
    if (!motion::valid_sensor_service(service)) return false;
    const std::uint8_t expected_prefix[] = {15, 0, 8};
    if (!std::equal(std::begin(expected_prefix), std::end(expected_prefix), packet.begin() + 10)) return false;
    // packet[13] is the 1-byte sequence number.
    const std::uint8_t expected_middle[] = {0x42, 11, 8};
    if (!std::equal(std::begin(expected_middle), std::end(expected_middle), packet.begin() + 14)) return false;
    const std::uint8_t expected_tail[] = {0x10, 2, 0x1a, 5, 1};
    if (!std::equal(std::begin(expected_tail), std::end(expected_tail), packet.begin() + 18)) return false;

    const std::uint32_t interval = std::uint32_t(packet[23]) |
                                   (std::uint32_t(packet[24]) << 8) |
                                   (std::uint32_t(packet[25]) << 16) |
                                   (std::uint32_t(packet[26]) << 24);
    if (interval != 0 && (interval < 10'000 || interval > 100'000)) return false;
    if (active_stream) *active_stream = interval != 0;
    return true;
}

inline bool allowed_request(motion::Bytes packet, bool* starts_stream = nullptr) {
    if (starts_stream) *starts_stream = false;
    if (std::ranges::equal(packet, hello) ||
        std::ranges::equal(packet, features) ||
        std::ranges::equal(packet, notifications)) {
        return true;
    }
    return valid_service_request(packet, starts_stream);
}
}  // namespace aap
