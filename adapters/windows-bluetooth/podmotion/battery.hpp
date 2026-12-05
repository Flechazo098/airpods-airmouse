#pragma once

#include "motion.hpp"

namespace airpods {
struct BatteryLevels {
    std::optional<unsigned> left, right, charging_case;
    bool operator==(const BatteryLevels&) const = default;
};

// AAP notification 0x04 carries a count followed by five bytes per component.
inline bool update_battery(motion::Bytes packet, BatteryLevels& levels) {
    constexpr std::uint8_t header[] = {4, 0, 4, 0, 4, 0};
    if (packet.size() < 7 || !std::equal(std::begin(header), std::end(header), packet.begin())) return false;
    const auto count = packet[6];
    packet = packet.subspan(7);
    if (count > packet.size() / 5) return false;

    auto next = levels;
    for (std::size_t i = 0; i < count; ++i) {
        const auto part = packet.subspan(i * 5, 5);
        std::optional<unsigned> level;
        if (part[2] <= 100 && part[3] != 4) level = part[2];
        switch (part[0]) {
            case 4: next.left = level; break;
            case 2: next.right = level; break;
            case 8: next.charging_case = level; break;
            default: break;
        }
    }
    if (levels == next) return false;
    levels = next;
    return true;
}
}  // namespace airpods
