#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>

namespace motion {
inline constexpr bool valid_sensor_service(std::uint64_t service) {
    return service == 6 || service == 14 || service == 15 || service == 16;
}

inline constexpr std::array<std::uint8_t, 4> service_probe_order(std::uint8_t preferred = 16) {
    if (preferred == 14) return {14, 16, 6, 15};
    if (preferred == 6) return {6, 16, 14, 15};
    if (preferred == 15) return {15, 16, 14, 6};
    return {16, 14, 6, 15};
}

class ServiceProbe {
public:
    using Clock = std::chrono::steady_clock;
    enum class FallbackAction { none, switch_service, exhausted };

    explicit ServiceProbe(std::uint8_t preferred = 16, Clock::time_point started = Clock::now())
        : candidates_(service_probe_order(preferred)), active_(candidates_[0]), started_at_(started) {}

    std::uint8_t current() const { return active_; }
    bool locked() const { return locked_; }
    std::size_t attempt_index() const { return index_; }

    bool accept_frame(std::uint8_t frame_service) {
        if (!valid_sensor_service(frame_service)) return false;
        if (!locked_) {
            active_ = frame_service;
            locked_ = true;
            return true;
        }
        return frame_service == active_;
    }

    FallbackAction poll_fallback(Clock::time_point now,
                                 std::chrono::milliseconds window = std::chrono::seconds(4)) {
        if (locked_ || now - started_at_ < window) return FallbackAction::none;
        if (index_ + 1 < candidates_.size()) {
            ++index_;
            active_ = candidates_[index_];
            started_at_ = now;
            return FallbackAction::switch_service;
        }
        return FallbackAction::exhausted;
    }

private:
    std::array<std::uint8_t, 4> candidates_;
    std::size_t index_ = 0;
    std::uint8_t active_ = 16;
    bool locked_ = false;
    Clock::time_point started_at_;
};
}  // namespace motion
