#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <aclapi.h>
#include <bluetoothapis.h>

#include <chrono>
#include <array>
#include <stdexcept>
#include <system_error>

#include "aap_requests.hpp"
#include "radio_pipe.hpp"
#include "sensor_service.hpp"
#include "tracker.hpp"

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

}  // namespace tracker
