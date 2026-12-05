#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <winsock2.h>
#include <windows.h>
#include <aclapi.h>
#include <bluetoothapis.h>

#include <bit>
#include <chrono>
#include <cmath>
#include <fstream>
#include <limits>

#include "aap_requests.hpp"
#include "radio_pipe.hpp"
#include "sensor_service.hpp"
#include "tracker.hpp"
#include "yaw_drift.hpp"

namespace tracker {
namespace {
using Clock = std::chrono::steady_clock;

std::uint32_t sanitize_interval_us(std::uint32_t interval_us) noexcept {
    if (interval_us < high_refresh_sample_interval_us || interval_us > 100'000u) {
        return default_sample_interval_us;
    }
    return interval_us;
}

[[noreturn]] void system_error(const char* operation, DWORD code) {
    throw std::system_error(static_cast<int>(code), std::system_category(), operation);
}

void verify_pipe_owner(HANDLE pipe) {
    PSID owner = nullptr;
    PSECURITY_DESCRIPTOR descriptor = nullptr;
    const DWORD status = GetSecurityInfo(pipe, SE_KERNEL_OBJECT, OWNER_SECURITY_INFORMATION,
                                         &owner, nullptr, nullptr, nullptr, &descriptor);
    if (status != ERROR_SUCCESS) system_error("Cannot verify the PodMotion relay pipe owner", status);
    const bool trusted = owner && (IsWellKnownSid(owner, WinLocalSystemSid) ||
                                   IsWellKnownSid(owner, WinBuiltinAdministratorsSid));
    LocalFree(descriptor);
    if (!trusted) system_error("The PodMotion relay pipe is not owned by the system service", ERROR_ACCESS_DENIED);
}

template <class Issue>
DWORD wait_io(HANDLE channel, HANDLE io_event, const char* operation, DWORD timeout_ms, HANDLE cancel, Issue issue) {
    ResetEvent(io_event);
    OVERLAPPED overlapped{};
    overlapped.hEvent = io_event;
    DWORD received = 0;
    const BOOL complete = issue(&received, &overlapped);
    if (complete) return received;
    const DWORD error = GetLastError();
    if (error != ERROR_IO_PENDING) system_error(operation, error);

    HANDLE events[] = {io_event, cancel};
    const DWORD result = WaitForMultipleObjects(cancel ? 2 : 1, events, FALSE, timeout_ms);
    if (result == WAIT_OBJECT_0) {
        if (!GetOverlappedResult(channel, &overlapped, &received, FALSE)) system_error(operation, GetLastError());
        return received;
    }
    const DWORD wait_error = GetLastError();
    CancelIoEx(channel, &overlapped);
    const BOOL finished = GetOverlappedResult(channel, &overlapped, &received, TRUE);
    if (result == WAIT_OBJECT_0 + 1) throw Cancelled{};
    if (result == WAIT_TIMEOUT && finished) return received;
    if (result == WAIT_TIMEOUT) return 0;
    system_error("Waiting for AAP I/O failed", wait_error);
}

DWORD exchange(HANDLE pipe, HANDLE io_event, void* buffer, DWORD size, bool write, DWORD timeout_ms, HANDLE cancel) {
    return wait_io(pipe, io_event, write ? "Pipe write failed" : "Pipe read failed", timeout_ms, cancel,
        [&](DWORD* bytes, OVERLAPPED* overlapped) {
            return write ? WriteFile(pipe, buffer, size, bytes, overlapped) : ReadFile(pipe, buffer, size, bytes, overlapped);
        });
}

void send(HANDLE pipe, HANDLE io_event, motion::Bytes bytes, HANDLE cancel) {
    const auto size = static_cast<DWORD>(bytes.size());
    if (exchange(pipe, io_event, const_cast<std::uint8_t*>(bytes.data()), size, true, 1500, cancel) != size)
        system_error("Timed out writing an AAP request", ERROR_SEM_TIMEOUT);
}

std::uint32_t little32(motion::Bytes data) {
    return data[0] | (std::uint32_t(data[1]) << 8) | (std::uint32_t(data[2]) << 16) |
           (std::uint32_t(data[3]) << 24);
}

void wait_or_cancel(HANDLE stop, DWORD milliseconds) {
    if (WaitForSingleObject(stop, milliseconds) == WAIT_OBJECT_0) throw Cancelled{};
}

void open_channel(HANDLE pipe, HANDLE io_event, std::uint64_t address, HANDLE stop) {
    std::array<std::uint8_t, 10> handshake{'A', 'P'};
    for (unsigned i = 0; i < 8; ++i) handshake[i + 2] = static_cast<std::uint8_t>(address >> (8 * i));
    send(pipe, io_event, handshake, stop);

    std::array<std::uint8_t, 32> reply{};
    const auto received = exchange(pipe, io_event, reply.data(), static_cast<DWORD>(reply.size()), false, 7500, stop);
    if (!received) system_error("Timed out opening the WinUSB AAP channel", ERROR_SEM_TIMEOUT);
    if (received != 5 || reply[0] != 2)
        throw std::runtime_error("No valid AAP open reply from the WinUSB relay.");
    const auto error = little32(motion::Bytes(reply).subspan(1, 4));
    if (error != 0) system_error("WinUSB relay could not open the AAP channel", error);
}

class UdpOutput {
public:
    UdpOutput() {
        WSADATA data{};
        const int startup_error = WSAStartup(MAKEWORD(2, 2), &data);
        if (startup_error) system_error("Cannot initialize UDP", startup_error);
        socket_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (socket_ == INVALID_SOCKET) {
            const int error = WSAGetLastError();
            WSACleanup();
            system_error("Cannot create the UDP telemetry socket", error);
        }
        loopback_ = htonl(INADDR_LOOPBACK);
    }
    ~UdpOutput() { closesocket(socket_); WSACleanup(); }
    UdpOutput(const UdpOutput&) = delete;
    UdpOutput& operator=(const UdpOutput&) = delete;

    void emit(const telemetry::UdpConfig& cfg, const telemetry::FramePacket& frame) const {
        if (telemetry::sends_opentrack_binary(cfg.mode)) {
            send_datagram(cfg.opentrack_port,
                          reinterpret_cast<const char*>(frame.opentrack_pose.data()),
                          6 * sizeof(double));
        }
        if (telemetry::sends_json_stream(cfg.mode)) {
            std::array<char, 512> json_buf{};
            const std::size_t n = telemetry::format_json_packet(frame, json_buf);
            if (n > 0) {
                send_datagram(cfg.json_port, json_buf.data(), static_cast<int>(n));
            }
        }
    }

private:
    void send_datagram(std::uint16_t port, const char* bytes, int length) const {
        static_assert(std::endian::native == std::endian::little);
        static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559);
        sockaddr_in target{};
        target.sin_family = AF_INET;
        target.sin_port = htons(port);
        target.sin_addr.s_addr = loopback_;
        if (sendto(socket_, bytes, length, 0,
                   reinterpret_cast<const sockaddr*>(&target), sizeof(target)) == SOCKET_ERROR)
            system_error("Cannot send UDP telemetry packet", WSAGetLastError());
    }

    SOCKET socket_;
    ULONG loopback_ = 0;
};

}  // namespace

std::vector<Device> devices() {
    BLUETOOTH_DEVICE_SEARCH_PARAMS parameters{};
    parameters.dwSize = sizeof(parameters);
    parameters.fReturnAuthenticated = TRUE;
    parameters.fReturnRemembered = TRUE;
    parameters.fReturnConnected = TRUE;
    BLUETOOTH_DEVICE_INFO info{};
    info.dwSize = sizeof(info);
    const auto found = BluetoothFindFirstDevice(&parameters, &info);
    if (!found) {
        const DWORD error = GetLastError();
        if (error == ERROR_NO_MORE_ITEMS) return {};
        system_error("Unable to enumerate Bluetooth Classic devices", error);
    }
    struct Search {
        HBLUETOOTH_DEVICE_FIND handle;
        ~Search() { BluetoothFindDeviceClose(handle); }
    } search{found};

    std::vector<Device> result;
    do {
        result.push_back({info.Address.ullLong, info.szName, info.fConnected != FALSE});
    } while (BluetoothFindNextDevice(search.handle, &info));
    return result;
}

Stream::Stream(std::uint64_t address, std::uint8_t service, HANDLE stop, std::uint32_t interval_us)
    : stop_(stop), service_(service), interval_us_(sanitize_interval_us(interval_us)) {
    io_event_ = CreateEventW(nullptr, TRUE, FALSE, nullptr);
    if (!io_event_) system_error("Creating an AAP completion event failed", GetLastError());

    channel_ = CreateFileW(podmotion_radio_pipe, GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING,
                           FILE_FLAG_OVERLAPPED | SECURITY_SQOS_PRESENT | SECURITY_IDENTIFICATION, nullptr);
    if (channel_ == INVALID_HANDLE_VALUE) {
        const auto error = GetLastError();
        CloseHandle(io_event_);
        system_error("Cannot open the PodMotion radio relay", error == ERROR_PIPE_BUSY ? ERROR_BUSY : error);
    }
    try {
        verify_pipe_owner(channel_);
        DWORD mode = PIPE_READMODE_MESSAGE;
        if (!SetNamedPipeHandleState(channel_, &mode, nullptr, nullptr)) system_error("Cannot select message mode", GetLastError());
        open_channel(channel_, io_event_, address, stop_);

        send_packet(aap::hello, stop_);
        wait_or_cancel(stop_, 300);
        send_packet(aap::features, stop_);
        wait_or_cancel(stop_, 150);
        send_packet(aap::notifications, stop_);
        wait_or_cancel(stop_, 150);
        send_packet(motion::service_request(service_, interval_us_, sequence_), stop_);
    } catch (...) {
        CloseHandle(channel_);
        CloseHandle(io_event_);
        throw;
    }
}

Stream::~Stream() {
    if (stem_clicks_) {
        try { send_packet(aap::stem_clicks_off, nullptr); }
        catch (const std::exception&) { /* The radio also restores the setting on client disconnect. */ }
    }
    try { send_packet(motion::service_request(service_, 0, ++sequence_), nullptr); }
    catch (const std::exception&) { /* Closing the endpoint also releases the AAP channel. */ }
    CloseHandle(channel_);
    CloseHandle(io_event_);
}

void Stream::select_service(std::uint8_t next_service) {
    if (next_service == service_) return;
    send_packet(motion::service_request(service_, 0, ++sequence_), stop_);
    service_ = next_service;
    send_packet(motion::service_request(service_, interval_us_, ++sequence_), stop_);
}

void Stream::set_interval(std::uint32_t next_interval_us) {
    const auto clamped = sanitize_interval_us(next_interval_us);
    if (clamped == interval_us_) return;
    interval_us_ = clamped;
    send_packet(motion::service_request(service_, interval_us_, ++sequence_), stop_);
}

void Stream::nudge_service() {
    send_packet(motion::service_request(service_, interval_us_, ++sequence_), stop_);
}

void Stream::enable_stem_clicks() {
    send_packet(aap::stem_clicks_on, stop_);
    stem_clicks_ = true;
}

void Stream::send_packet(motion::Bytes bytes, HANDLE cancel) {
    send(channel_, io_event_, bytes, cancel);
}

motion::Bytes Stream::receive(std::span<std::uint8_t> buffer, DWORD timeout_ms,
                              std::uint8_t* swipe) {
    wait_or_cancel(stop_, 0);
    const DWORD n = exchange(channel_, io_event_, buffer.data(), static_cast<DWORD>(buffer.size()), false, timeout_ms, stop_);
    const auto packet = motion::Bytes(buffer).first(n);
    if (swipe) *swipe = packet.size() == 1 && (packet[0] == 3 || packet[0] == 4) ? packet[0] : 0;
    if (!packet.empty() && packet.front() == 1) {
        const auto* message = "WinUSB relay ended the AAP channel";
        if (packet.size() == 5) system_error(message, little32(packet.subspan(1, 4)));
        throw std::runtime_error(message);
    }
    return packet.size() > 1 && packet.front() == 0 ? packet.subspan(1) : motion::Bytes{};
}

head_pose::Axes load_axes(const std::filesystem::path& path) {
    std::ifstream file(path);
    return head_pose::parse_axes(file);
}

std::size_t bridge(std::uint64_t address, const head_pose::Axes& axes, int seconds, HANDLE stop,
                   const std::function<void(const Update&)>& report, Controls* controls,
                   const SampleHandler& sample, const PoseHandler& on_pose,
                   std::uint8_t preferred_service, bool reopen_silent_channel) {
    using namespace std::chrono_literals;
    const UdpOutput udp;
    auto now = Clock::now();
    motion::ServiceProbe probe(preferred_service, now);
    const auto initial_interval = controls
        ? controls->sample_interval_us.load(std::memory_order_relaxed)
        : default_sample_interval_us;
    Stream stream(address, probe.current(), stop, initial_interval);
    now = Clock::now();
    const auto session_origin = now;
    probe = motion::ServiceProbe(preferred_service, now);
    const auto until = seconds ? now + std::chrono::seconds(seconds) : Clock::time_point::max();
    head_pose::PoseContinuity continuity;
    head_pose::NeutralHold neutral_hold;
    std::optional<head_pose::Reference> center;
    head_pose::YawDriftCompensator yaw_drift;
    auto previous_at = now;
    auto service_attempt_at = now;
    bool nudged_service = false;
    auto last_report = now;
    std::size_t last_packets = 0;
    bool was_holding_center = false;
    Update update{State::centering};
    update.service = probe.current();
    report(update);

    std::array<std::uint8_t, 8192> buffer{};
    while (Clock::now() < until) {
        if (controls) {
            stream.set_interval(controls->sample_interval_us.load(std::memory_order_relaxed));
        }
        const auto packet = stream.receive(buffer, 200);
        if (airpods::update_battery(packet, update.battery)) report(update);
        for (const auto& q : motion::decode(packet)) {
            if (!probe.accept_frame(static_cast<std::uint8_t>(q.service))) continue;
            update.service = probe.current();
            now = Clock::now();
            if (!continuity.accept(q, now)) continue;
            if (!update.first_frame) update.first_frame = now;
            if (update.last_frame) update.longest_gap = std::max(update.longest_gap,
                std::chrono::duration_cast<std::chrono::milliseconds>(now - previous_at));
            update.last_frame = now;
            previous_at = now;
            const bool neutral_output = sample && sample(q, now);
            if (neutral_output) {
                center.reset();
                was_holding_center = false;
                neutral_hold.reset();
            }
            const bool hold_center = controls && controls->hold_center.load(std::memory_order_relaxed) && center.has_value();
            const bool recenter_tap = controls && controls->recenter.exchange(false, std::memory_order_relaxed) && center.has_value();
            const bool recentering = recenter_tap || hold_center;
            const bool recenter_event = recenter_tap || (hold_center && !was_holding_center);
            was_holding_center = hold_center;
            if (!neutral_output && !center && !neutral_hold.settled(q, now)) {
                if (update.state != State::centering) {
                    update.state = State::centering;
                    update.rate = 0;
                    report(update);
                }
                continue;
            }
            if (!neutral_output && (!center || recentering)) {
                center = head_pose::recenter(axes, q);
                yaw_drift.on_recenter();
            }
            const bool invert_roll = controls && controls->invert_roll.load(std::memory_order_relaxed);
            update.pose = neutral_output || recentering ? std::array<double, 6>{} : head_pose::opentrack(*center, q);
            if (!neutral_output && !recentering && (!controls || controls->compensate_yaw_drift.load(std::memory_order_relaxed))) {
                update.pose[3] = yaw_drift.apply(q, update.pose[3], update.pose[4], update.pose[5], now);
                update.yaw_drift_rate = yaw_drift.bias_rate_deg_s();
            } else if (neutral_output) {
                yaw_drift.on_recenter();
            }
            if (invert_roll) update.pose[5] = -update.pose[5];

            ++update.packets;
            const auto elapsed_ms = static_cast<std::uint64_t>(
                std::max<long long>(0, std::chrono::duration_cast<std::chrono::milliseconds>(now - session_origin).count()));
            const telemetry::UdpConfig udp_cfg = controls ? controls->current_udp() : telemetry::UdpConfig{};
            const auto relative_quat = telemetry::sends_json_stream(udp_cfg.mode)
                ? head_pose::rotation_from_opentrack(update.pose, q.service)
                : motion::Rotation{q.service, 0, 0, 0, 1};
            const telemetry::FramePacket frame{
                update.packets,
                elapsed_ms,
                update.service,
                update.pose,
                relative_quat,
                q,
                update.battery,
            };
            udp.emit(udp_cfg, frame);

            if (on_pose) {
                if (!neutral_output) {
                    on_pose(update.pose);
                } else if (center) {
                    auto live_pose = head_pose::opentrack(*center, q);
                    if (invert_roll) live_pose[5] = -live_pose[5];
                    on_pose(live_pose);
                }
            }
            if (recenter_event) {
                ++update.recenters;
                report(update);
            }
            if (update.state != State::tracking) {
                update.state = State::tracking;
                report(update);
                last_report = now;
                last_packets = update.packets;
            }
        }

        now = Clock::now();
        if (!probe.locked()) {
            const bool saw_battery = update.battery.left.has_value() || update.battery.right.has_value() ||
                                     update.battery.charging_case.has_value();
            if (!nudged_service && now - service_attempt_at >= 1200ms) {
                stream.nudge_service();
                nudged_service = true;
            }
            const auto action = probe.poll_fallback(now, 4s);
            if (reopen_silent_channel && action != motion::ServiceProbe::FallbackAction::none)
                throw PoseUnavailable(PoseUnavailable::Reason::reopen_channel, saw_battery);
            if (action == motion::ServiceProbe::FallbackAction::switch_service) {
                stream.select_service(probe.current());
                update.service = probe.current();
                previous_at = now;
                service_attempt_at = now;
                nudged_service = false;
                report(update);
            } else if (action == motion::ServiceProbe::FallbackAction::exhausted) {
                throw PoseUnavailable(PoseUnavailable::Reason::services_exhausted, saw_battery);
            }
        } else if (now - previous_at >= 8s) {
            system_error("No WinUSB pose frames for eight seconds", ERROR_TIMEOUT);
        }
        if (now - previous_at > 1s && update.state != State::waiting) {
            update.state = State::waiting;
            update.rate = 0;
            report(update);
        } else if (update.state == State::tracking && now - last_report >= 250ms) {
            update.rate = (update.packets - last_packets) / std::chrono::duration<double>(now - last_report).count();
            report(update);
            last_report = now;
            last_packets = update.packets;
        }
    }
    return update.packets;
}
}  // namespace tracker
