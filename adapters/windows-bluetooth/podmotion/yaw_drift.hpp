#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>

#include "motion.hpp"

namespace head_pose {
// Estimates MEMS gyroscope yaw bias (deg/s) during naturally stationary windows
// using 0.25 s net-displacement checks (immune to 50 Hz rectified derivative noise)
// and subtracts integrated drift from Yaw. Also applies an ultra-gentle residual
// bleed ONLY inside the narrow straight-ahead HUD cone after 3 s of stillness,
// without ever pulling MFD glances or off-center holds.
class YawDriftCompensator {
public:
    using Clock = std::chrono::steady_clock;

    static constexpr double max_frame_jump_deg = 0.35;
    static constexpr double stride_seconds = 0.25;
    static constexpr double max_stride_speed_deg_s = 1.8;
    static constexpr double max_stationary_tilt_span_deg = 0.8;
    static constexpr double max_bias_rate_deg_s = 1.0;
    static constexpr double initial_window_seconds = 1.5;
    static constexpr double steady_window_seconds = 2.0;

    static constexpr double hud_bleed_delay_seconds = 3.0;
    static constexpr double hud_bleed_max_yaw_deg = 4.0;
    static constexpr double hud_bleed_max_pitch_deg = 8.0;
    static constexpr double hud_bleed_max_roll_deg = 8.0;
    static constexpr double hud_bleed_rate_deg_s = 0.15;

    void on_recenter() {
        accumulated_offset_ = 0.0;
        has_prev_ = false;
        window_active_ = false;
        steady_seconds_ = 0.0;
    }

    void reset_all() {
        on_recenter();
        bias_rate_deg_s_ = 0.0;
        has_estimate_ = false;
    }

    double bias_rate_deg_s() const { return bias_rate_deg_s_; }
    bool has_estimate() const { return has_estimate_; }

    double apply(const motion::Rotation& q, double raw_yaw_deg, double pitch_deg, double roll_deg,
                 Clock::time_point now) {
        if (!has_prev_) {
            has_prev_ = true;
            prev_q_ = q;
            prev_raw_yaw_ = raw_yaw_deg;
            unwrapped_yaw_ = raw_yaw_deg;
            prev_at_ = now;
            steady_seconds_ = 0.0;
            start_window(now, q, pitch_deg, roll_deg);
            return raw_yaw_deg;
        }

        const double dt = std::chrono::duration<double>(now - prev_at_).count();
        const double delta_yaw = std::remainder(raw_yaw_deg - prev_raw_yaw_, 360.0);
        unwrapped_yaw_ += delta_yaw;

        if (dt > 0.0 && dt <= 0.25) {
            accumulated_offset_ += bias_rate_deg_s_ * dt;

            const double frame_step = motion::separation_deg(prev_q_, q);
            if (frame_step > max_frame_jump_deg || !window_active_) {
                steady_seconds_ = 0.0;
                start_window(now, q, pitch_deg, roll_deg);
            } else {
                min_pitch_ = std::min(min_pitch_, pitch_deg);
                max_pitch_ = std::max(max_pitch_, pitch_deg);
                min_roll_ = std::min(min_roll_, roll_deg);
                max_roll_ = std::max(max_roll_, roll_deg);

                bool moved = (max_pitch_ - min_pitch_ > max_stationary_tilt_span_deg) ||
                             (max_roll_ - min_roll_ > max_stationary_tilt_span_deg);

                const double stride_dt = std::chrono::duration<double>(now - stride_at_).count();
                if (!moved && stride_dt >= stride_seconds) {
                    const double stride_speed = motion::separation_deg(stride_q_, q) / stride_dt;
                    if (stride_speed > max_stride_speed_deg_s) {
                        moved = true;
                    } else {
                        stride_q_ = q;
                        stride_at_ = now;
                    }
                }

                if (moved) {
                    steady_seconds_ = 0.0;
                    start_window(now, q, pitch_deg, roll_deg);
                } else {
                    steady_seconds_ += dt;
                    const double window_s = std::chrono::duration<double>(now - window_start_).count();
                    const double target_window = has_estimate_ ? steady_window_seconds : initial_window_seconds;
                    if (window_s >= 0.7) {
                        const double rate = (unwrapped_yaw_ - window_start_yaw_) / window_s;
                        if (std::abs(rate) > max_bias_rate_deg_s) {
                            steady_seconds_ = 0.0;
                            start_window(now, q, pitch_deg, roll_deg);
                        } else if (window_s >= target_window) {
                            const double alpha = has_estimate_ ? 0.30 : 0.70;
                            bias_rate_deg_s_ += alpha * (rate - bias_rate_deg_s_);
                            bias_rate_deg_s_ = std::clamp(bias_rate_deg_s_, -max_bias_rate_deg_s, max_bias_rate_deg_s);
                            has_estimate_ = true;
                            start_window(now, q, pitch_deg, roll_deg);
                        }
                    }
                }
            }
        } else {
            steady_seconds_ = 0.0;
            start_window(now, q, pitch_deg, roll_deg);
        }

        double corrected = std::remainder(raw_yaw_deg - accumulated_offset_, 360.0);
        if (dt > 0.0 && dt <= 0.25 &&
            steady_seconds_ >= hud_bleed_delay_seconds &&
            std::abs(corrected) <= hud_bleed_max_yaw_deg &&
            std::abs(pitch_deg) <= hud_bleed_max_pitch_deg &&
            std::abs(roll_deg) <= hud_bleed_max_roll_deg) {
            const double step = std::min(std::abs(corrected), hud_bleed_rate_deg_s * dt);
            accumulated_offset_ += (corrected >= 0.0 ? step : -step);
            corrected = std::remainder(raw_yaw_deg - accumulated_offset_, 360.0);
        }

        prev_q_ = q;
        prev_raw_yaw_ = raw_yaw_deg;
        prev_at_ = now;
        return corrected;
    }

private:
    void start_window(Clock::time_point now, const motion::Rotation& q, double pitch_deg, double roll_deg) {
        window_active_ = true;
        window_start_ = now;
        window_start_yaw_ = unwrapped_yaw_;
        stride_q_ = q;
        stride_at_ = now;
        min_pitch_ = max_pitch_ = pitch_deg;
        min_roll_ = max_roll_ = roll_deg;
    }

    bool has_prev_ = false;
    bool window_active_ = false;
    bool has_estimate_ = false;
    motion::Rotation prev_q_{};
    motion::Rotation stride_q_{};
    double prev_raw_yaw_ = 0.0;
    double unwrapped_yaw_ = 0.0;
    Clock::time_point prev_at_{};
    Clock::time_point window_start_{};
    Clock::time_point stride_at_{};
    double window_start_yaw_ = 0.0;
    double min_pitch_ = 0.0, max_pitch_ = 0.0;
    double min_roll_ = 0.0, max_roll_ = 0.0;
    double steady_seconds_ = 0.0;
    double bias_rate_deg_s_ = 0.0;
    double accumulated_offset_ = 0.0;
};
}  // namespace head_pose
