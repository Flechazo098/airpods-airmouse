#pragma once

#include <array>
#include <chrono>
#include <istream>
#include <numbers>
#include <stdexcept>

#include "motion.hpp"

namespace head_pose {
using Vector = std::array<double, 3>;

inline double dot(const Vector& a, const Vector& b) {
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
}

inline Vector cross(const Vector& a, const Vector& b) {
    return {a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]};
}

inline Vector unit(const Vector& axis) {
    const double length = std::sqrt(dot(axis, axis));
    if (!std::isfinite(length) || length < 0.1) throw std::runtime_error("Invalid calibration axis.");
    return {axis[0] / length, axis[1] / length, axis[2] / length};
}

struct PitchYaw {
    static constexpr double maximum_gain = 0.2;
    double up = 0, down = 0;

    double offset(double pitch) const {
        return std::clamp((pitch >= 0 ? up : down) * pitch, -3.0, 3.0);
    }
};

struct Axes {
    Vector forward, left, up;
    PitchYaw pitch_yaw{};
};

inline Axes calibrate(const Vector& turn_right, const Vector& look_up) {
    // Rightward yaw and upward pitch are negative about the up and left axes.
    const auto up = unit({-turn_right[0], -turn_right[1], -turn_right[2]});
    const auto pitch = unit(look_up);
    if (std::abs(dot(up, pitch)) > 0.5) throw std::runtime_error("Calibration axes are too close together.");
    const auto forward = unit(cross(up, pitch));
    return {forward, cross(up, forward), up};
}

struct Reference {
    motion::Rotation center;
    Axes axes;
};

// A short burst of inconsistent attitude should neither reach the game nor move the reference.
class PoseContinuity {
public:
    using Clock = std::chrono::steady_clock;

    bool accept(const motion::Rotation& pose, Clock::time_point now) {
        using namespace std::chrono_literals;
        if (accepted_ && motion::separation_deg(*accepted_, pose) > 45.0) {
            if (!candidate_ || now - candidate_seen_ > 100ms ||
                motion::separation_deg(*candidate_, pose) > 20.0) {
                candidate_ = pose;
                candidate_at_ = now;
            }
            candidate_seen_ = now;
            if (now - candidate_at_ < 160ms) return false;
        }
        accepted_ = pose;
        candidate_.reset();
        return true;
    }

private:
    std::optional<motion::Rotation> accepted_, candidate_;
    Clock::time_point candidate_at_{}, candidate_seen_{};
};

class NeutralHold {
public:
    using Clock = std::chrono::steady_clock;

    bool settled(const motion::Rotation& pose, Clock::time_point now) {
        using namespace std::chrono_literals;
        if (!anchor_ || now - last_frame_ > 150ms || motion::separation_deg(*anchor_, pose) > 3.0) {
            anchor_ = pose;
            since_ = now;
        }
        last_frame_ = now;
        return now - since_ >= 1s;
    }

    void reset() { anchor_.reset(); }

private:
    std::optional<motion::Rotation> anchor_;
    Clock::time_point since_{}, last_frame_{};
};

inline Vector world_up(const motion::Rotation& center) {
    // SensorDataWX reports bud-to-world attitude with a vertical world Z.
    // Express world up in the new neutral bud frame each time we recenter.
    return {
        2*(center.x*center.z - center.w*center.y),
        2*(center.y*center.z + center.w*center.x),
        1 - 2*(center.x*center.x + center.y*center.y),
    };
}

inline Reference recenter(const Axes& calibration, const motion::Rotation& center) {
    const auto up = world_up(center);
    const auto heading = cross(calibration.left, up);
    const auto forward = unit(dot(heading, heading) >= 0.01 ? heading : cross(up, cross(calibration.forward, up)));
    return {center, {forward, cross(up, forward), up, calibration.pitch_yaw}};
}

inline motion::Rotation relative_rotation(const motion::Rotation& center, const motion::Rotation& q) {
    // conj(center) * q expresses the change in the neutral earbud frame.
    return {q.service,
        center.w*q.x - center.x*q.w - center.y*q.z + center.z*q.y,
        center.w*q.y + center.x*q.z - center.y*q.w - center.z*q.x,
        center.w*q.z - center.x*q.y + center.y*q.x - center.z*q.w,
        center.w*q.w + center.x*q.x + center.y*q.y + center.z*q.z,
    };
}

inline std::array<double, 6> opentrack(const Reference& reference, const motion::Rotation& q) {
    const auto& [center, axes] = reference;
    const auto change = relative_rotation(center, q);
    const Vector v{change.x, change.y, change.z};
    const double w = change.w;
    const double x = dot(v, axes.forward), y = dot(v, axes.left), z = dot(v, axes.up);
    const double yaw = std::atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z));
    const double pitch = std::asin(std::clamp(2*(w*y - z*x), -1.0, 1.0));
    const double roll = std::atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y));
    constexpr double degrees = 180.0 / std::numbers::pi;
    const double pitch_deg = -pitch*degrees;
    double yaw_deg = -yaw*degrees - axes.pitch_yaw.offset(pitch_deg);
    if (yaw_deg < -180 || yaw_deg > 180) yaw_deg = std::remainder(yaw_deg, 360);
    return {0, 0, 0, yaw_deg, pitch_deg, roll*degrees};
}

inline motion::Rotation rotation_from_opentrack(const std::array<double, 6>& pose,
                                                std::uint64_t service) noexcept {
    // In the forward/left/up frame, compose Z(-yaw) * Y(-pitch) * X(roll).
    constexpr double half_angle = std::numbers::pi / 360.0;
    const double yaw = -pose[3] * half_angle;
    const double pitch = -pose[4] * half_angle;
    const double roll = pose[5] * half_angle;
    const double sy = std::sin(yaw), cy = std::cos(yaw);
    const double sp = std::sin(pitch), cp = std::cos(pitch);
    const double sr = std::sin(roll), cr = std::cos(roll);
    return {service,
        sr*cp*cy - cr*sp*sy,
        cr*sp*cy + sr*cp*sy,
        cr*cp*sy - sr*sp*cy,
        cr*cp*cy + sr*sp*sy,
    };
}

inline Axes parse_axes(std::istream& input) {
    Vector turn{}, pitch{};
    for (auto* axis : {&turn, &pitch})
        for (double& component : *axis)
            if (!(input >> component)) throw std::runtime_error("Expected right-turn and up-tilt vectors in the calibration file.");
    auto axes = calibrate(turn, pitch);
    if (!(input >> std::ws).eof()) {
        auto& [up, down] = axes.pitch_yaw;
        if (!(input >> up >> down) || !std::isfinite(up) || !std::isfinite(down) ||
            std::abs(up) > PitchYaw::maximum_gain || std::abs(down) > PitchYaw::maximum_gain ||
            !(input >> std::ws).eof())
            throw std::runtime_error("Invalid pitch-to-yaw correction in the calibration file.");
    }
    return axes;
}
}  // namespace head_pose
