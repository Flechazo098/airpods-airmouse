#pragma once

#include <windows.h>

#include <chrono>
#include <cstdint>
#include <span>
#include <string>
#include <vector>


#include "motion.hpp"

namespace tracker {
inline constexpr std::uint32_t default_sample_interval_us = 20'000;
inline constexpr std::uint32_t high_refresh_sample_interval_us = 10'000;

struct Cancelled {};

struct Device {
    std::uint64_t address;
    std::wstring name;
    bool connected;
};

std::vector<Device> devices();

class Stream {
public:
    Stream(std::uint64_t address, std::uint8_t service, HANDLE stop,
           std::uint32_t interval_us = default_sample_interval_us);
    ~Stream();
    Stream(const Stream&) = delete;
    Stream& operator=(const Stream&) = delete;
    void select_service(std::uint8_t service);
    void nudge_service();
    void enable_stem_clicks();
    motion::Bytes receive(std::span<std::uint8_t> buffer, DWORD timeout_ms,
                          std::uint8_t* swipe = nullptr);
private:
    void send_packet(motion::Bytes bytes, HANDLE cancel);

    HANDLE channel_ = INVALID_HANDLE_VALUE;
    HANDLE io_event_ = nullptr;
    HANDLE stop_;
    std::uint8_t service_;
    std::uint32_t interval_us_ = default_sample_interval_us;
    std::uint8_t sequence_ = 1;
    bool stem_clicks_ = false;
};

}  // namespace tracker
