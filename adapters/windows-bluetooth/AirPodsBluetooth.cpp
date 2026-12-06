#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include "podmotion/tracker.hpp"
#include "podmotion/radio_pipe.hpp"

#include <algorithm>
#include <array>
#include <stdexcept>
#include <cstdio>
#include <cwctype>
#include <memory>
#include <string_view>

namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

struct Orientation {
    double x, y, z, w;
};

struct BluetoothReport {
    Orientation orientation;
    std::uint64_t sensor_us;
    std::uint32_t sequence;
    std::uint32_t stem;
    std::array<std::int16_t, 3> gyro_counts;
    std::array<std::int16_t, 3> linear_acceleration_counts;
    std::array<std::int16_t, 3> gravity_counts;
    std::uint16_t reserved;
};
static_assert(sizeof(BluetoothReport) == 72);

std::uint64_t find_airpods() {
    std::vector<tracker::Device> matching;
    for (auto device : tracker::devices()) {
        std::wstring name = device.name;
        std::transform(name.begin(), name.end(), name.begin(), [](wchar_t c) { return std::towlower(c); });
        if (name.find(L"airpods") != name.npos) matching.push_back(std::move(device));
    }
    if (matching.size() == 1) return matching.front().address;
    const auto connected = std::find_if(matching.begin(), matching.end(), [](const auto& device) { return device.connected; });
    if (connected != matching.end() && std::none_of(connected + 1, matching.end(), [](const auto& device) { return device.connected; }))
        return connected->address;
    throw std::runtime_error(matching.empty() ? "No paired AirPods. Pair them in Windows Bluetooth settings, or specify -BluetoothAddress."
                                              : "Several AirPods are paired. Connect only one pair or specify -BluetoothAddress.");
}

struct Session {
    explicit Session(std::uint64_t address, HANDLE stop, bool capture_stem)
        : probe(15), stream(address, probe.current(), stop), last_frame(Clock::now()) {
        probe = motion::ServiceProbe(15, last_frame);
        if (capture_stem) stream.enable_stem_clicks();
    }

    motion::ServiceProbe probe;
    tracker::Stream stream;
    Clock::time_point last_frame;
    bool nudged = false;
};

void report_error(char* buffer, std::size_t capacity, const char* message) {
    if (capacity != 0) std::snprintf(buffer, capacity, "%s", message);
}
}  // namespace

extern "C" __declspec(dllexport) void* airmouse_bluetooth_open_v2(std::uint64_t address, HANDLE stop,
                                                                  std::uint32_t capture_stem,
                                                                  char* error, std::size_t capacity) noexcept {
    try {
        if (!WaitNamedPipeW(podmotion_radio_pipe, 0)) {
            const auto code = GetLastError();
            if (code == ERROR_FILE_NOT_FOUND || code == ERROR_PATH_NOT_FOUND)
                throw std::runtime_error("PodMotion radio service is unavailable. Complete Windows Bluetooth backend setup first.");
        }
        return new Session(address != 0 ? address : find_airpods(), stop, capture_stem != 0);
    } catch (const tracker::Cancelled&) {
        return nullptr;
    } catch (const std::exception& e) {
        report_error(error, capacity, e.what());
        return nullptr;
    }
}

extern "C" __declspec(dllexport) int airmouse_bluetooth_read_v4(void* handle, BluetoothReport* output,
                                                               char* error, std::size_t capacity) noexcept {
    try {
        auto& session = *static_cast<Session*>(handle);
        std::array<std::uint8_t, 8192> buffer{};
        std::uint8_t swipe = 0;
        const auto packet = session.stream.receive(buffer, 150, &swipe);
        if (swipe) {
            output->stem = swipe;
            return 2;
        }
        const auto now = Clock::now();
        constexpr std::array<std::uint8_t, 6> stem_header{4, 0, 4, 0, 0x19, 0};
        if (packet.size() == 8 && std::ranges::equal(packet.first(6), stem_header) &&
            (packet[7] == 1 || packet[7] == 2) && (packet[6] == 5 || packet[6] == 6)) {
            output->stem = packet[6];
            return 2;
        }
        const auto latest = motion::decode_latest(packet, [&](const auto& frame) {
            return session.probe.accept_frame(static_cast<std::uint8_t>(frame.service));
        });
        if (latest) {
            session.last_frame = now;
            output->orientation = {latest->x, latest->y, latest->z, latest->w};
            output->sensor_us = latest->sensor_us;
            output->sequence = latest->sequence;
            output->gyro_counts = latest->gyro_counts;
            output->linear_acceleration_counts = latest->linear_acceleration_counts;
            output->gravity_counts = latest->gravity_counts;
            return 1;
        }
        if (!session.probe.locked()) {
            switch (session.probe.poll_fallback(now)) {
                case motion::ServiceProbe::FallbackAction::switch_service:
                    session.stream.select_service(session.probe.current());
                    session.last_frame = now;
                    session.nudged = false;
                    break;
                case motion::ServiceProbe::FallbackAction::exhausted:
                    throw std::runtime_error("AirPods connected, but no motion frames arrived from services 15, 16, 14 or 6. Wear both earbuds and retry.");
                case motion::ServiceProbe::FallbackAction::none:
                    if (!session.nudged && now - session.last_frame >= 1200ms) {
                        session.stream.nudge_service();
                        session.nudged = true;
                    }
                    break;
            }
        } else if (now - session.last_frame >= 4s) {
            throw std::runtime_error("AirPods motion stopped. Check their Windows Bluetooth connection and retry.");
        }
        return 0;
    } catch (const tracker::Cancelled&) {
        return -2;
    } catch (const std::exception& e) {
        report_error(error, capacity, e.what());
        return -1;
    }
}

extern "C" __declspec(dllexport) void airmouse_bluetooth_close(void* handle) noexcept {
    delete static_cast<Session*>(handle);
}
