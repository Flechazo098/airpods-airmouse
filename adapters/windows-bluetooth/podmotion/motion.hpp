#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <optional>
#include <span>
#include <vector>

#include "sensor_service.hpp"

namespace motion {
using Bytes = std::span<const std::uint8_t>;

struct Rotation {
    std::uint64_t service;
    double x, y, z, w;
    std::uint64_t sensor_us = 0;
    std::uint32_t sequence = 0;
    std::array<std::int16_t, 3> gyro_counts{};
    std::array<std::int16_t, 3> linear_acceleration_counts{};
    std::array<std::int16_t, 3> gravity_counts{};
};

inline constexpr std::uint8_t sensor_header[] = {4, 0, 4, 0, 0x17, 0, 0, 0, 0x10, 0};

// The documented SensorDataWX service setting uses microseconds. An interval of zero stops it.
inline std::vector<std::uint8_t> service_request(std::uint8_t service, std::uint32_t interval,
                                                 std::uint8_t sequence) {
    std::vector<std::uint8_t> packet(std::begin(sensor_header), std::end(sensor_header));
    const std::uint8_t setting[] = {15, 0, 8, sequence, 0x42, 11, 8, service, 0x10, 2, 0x1a, 5, 1};
    packet.insert(packet.end(), std::begin(setting), std::end(setting));
    for (unsigned shift = 0; shift < 32; shift += 8)
        packet.push_back(static_cast<std::uint8_t>(interval >> shift));
    return packet;
}

struct Field {
    std::uint64_t number;
    unsigned wire;
    std::uint64_t value = 0;
    Bytes bytes{};
};

inline bool varint(Bytes& data, std::uint64_t& value) {
    value = 0;
    for (unsigned shift = 0; shift < 64 && !data.empty(); shift += 7) {
        const auto byte = data.front();
        data = data.subspan(1);
        if (shift == 63 && byte > 1) return false;
        value |= std::uint64_t(byte & 127) << shift;
        if (byte < 128) return true;
    }
    return false;
}

inline std::optional<Field> read_field(Bytes& data) {
    std::uint64_t key;
    if (!varint(data, key) || key < 8 || (key >> 3) > 0x1fffffff) return std::nullopt;
    Field field{key >> 3, static_cast<unsigned>(key & 7)};
    if (field.wire == 0)
        return varint(data, field.value) ? std::optional{field} : std::nullopt;

    std::uint64_t size;
    switch (field.wire) {
        case 1: size = 8; break;
        case 2: if (!varint(data, size)) return std::nullopt; break;
        case 5: size = 4; break;
        default: return std::nullopt;
    }
    if (size > data.size()) return std::nullopt;
    field.bytes = data.first(static_cast<std::size_t>(size));
    data = data.subspan(field.bytes.size());
    return field;
}

inline int s16(Bytes data) {
    int value = data[0] | (int(data[1]) << 8);
    if (value >= 32768) value -= 65536;
    return value;
}

inline std::uint64_t little_unsigned(Bytes data) {
    std::uint64_t value = 0;
    for (std::size_t i = 0; i < data.size(); ++i)
        value |= std::uint64_t(data[i]) << (i * 8);
    return value;
}

inline std::optional<Rotation> decode_report(Bytes data) {
    std::uint64_t service = 0;
    Bytes block;
    while (!data.empty()) {
        const auto field = read_field(data);
        if (!field) return std::nullopt;
        if (field->number == 1 && field->wire == 0) service = field->value;
        if (field->number == 3 && field->wire == 2) block = field->bytes;
    }
    if (!valid_sensor_service(service) || block.size() != 58 ||
        block[0] != 1 || block[9] != 3) return std::nullopt;

    const int x_i = s16(block.subspan(20, 2));
    const int y_i = s16(block.subspan(22, 2));
    const int z_i = s16(block.subspan(24, 2));
    if (x_i == 0 && y_i == 0 && z_i == 0) {
        // Right after starting SensorDataWX, AirPods can emit several frames where
        // the quaternion fields are still zero while gravity (bytes 44..49, milli-g)
        // is already non-vertical. Reject uninitialized zero-quaternion frames.
        const double gx = s16(block.subspan(44, 2));
        const double gy = s16(block.subspan(46, 2));
        const double gz = s16(block.subspan(48, 2));
        const double g_sq = gx * gx + gy * gy + gz * gz;
        if (g_sq >= 250000.0 && gz > -0.75 * std::sqrt(g_sq)) return std::nullopt;
    }

    const double x = x_i / 32768.0;
    const double y = y_i / 32768.0;
    const double z = z_i / 32768.0;
    const double squared = x*x + y*y + z*z;
    if (squared > 1.0002) return std::nullopt;
    const double w = std::sqrt(std::max(0.0, 1.0 - squared));
    const double magnitude = std::sqrt(squared + w*w);
    Rotation rotation{service, x/magnitude, y/magnitude, z/magnitude, w/magnitude};
    // 58-byte service 15 format observed in the AirPods 5 capture. The
    // 64-bit clock advances in nanoseconds and is quantized to 1 us.
    if (service == 15) {
        const auto sensor_ns = little_unsigned(block.subspan(1, 8));
        if (sensor_ns != 0 && sensor_ns % 1000 == 0) {
            rotation.sensor_us = sensor_ns / 1000;
            rotation.sequence = static_cast<std::uint32_t>(little_unsigned(block.subspan(54, 4)));
            for (std::size_t i = 0; i < 3; ++i) {
                rotation.gyro_counts[i] = static_cast<std::int16_t>(s16(block.subspan(26 + i * 2, 2)));
                rotation.linear_acceleration_counts[i] = static_cast<std::int16_t>(s16(block.subspan(38 + i * 2, 2)));
                rotation.gravity_counts[i] = static_cast<std::int16_t>(s16(block.subspan(44 + i * 2, 2)));
            }
        }
    }
    return rotation;
}

template<typename Accept>
inline std::optional<Rotation> decode_latest(Bytes data, Accept accept) {
    if (data.size() < 12 || !std::equal(std::begin(sensor_header), std::end(sensor_header), data.begin()))
        return std::nullopt;
    const auto size = std::size_t(data[10] | (unsigned(data[11]) << 8));
    if (size > data.size() - 12) return std::nullopt;
    // Keep the last accepted frame in the packet. Old frames in a USB batch
    // should not create multiple cursor moves after the newest one is available.
    std::optional<Rotation> latest;
    data = data.subspan(12, size);
    while (!data.empty()) {
        const auto field = read_field(data);
        if (!field) return std::nullopt;
        if (field->number != 7 || field->wire != 2) continue;
        if (const auto sample = decode_report(field->bytes); sample && accept(*sample))
            latest = sample;
    }
    return latest;
}
}  // namespace motion
