use std::{collections::VecDeque, time::Duration};

use glam::{DQuat, DVec2};

use crate::pose::{Direction, separation};

#[derive(Clone, Copy)]
pub struct Screen {
    pub width: i32,
    pub height: i32,
    pub edge_slopes: DVec2,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Point {
    pub x: i32,
    pub y: i32,
}

impl Screen {
    fn project(self, angles: DVec2) -> DVec2 {
        let radius = DVec2::new((self.width - 1) as f64, (self.height - 1) as f64) * 0.5;
        let yaw = angles.x.clamp(-89.0, 89.0).to_radians();
        let down = angles.y.clamp(-89.0, 89.0).to_radians();
        // Intersect the head ray with the plane through the monitor center.
        let normalized = DVec2::new(yaw.tan(), down.tan() / yaw.cos()) / self.edge_slopes;
        radius + radius * normalized.clamp(DVec2::NEG_ONE, DVec2::ONE)
    }
}

pub struct Pointer {
    screen: Screen,
    motion: Option<FilteredMotion>,
    gain: f64,
    gain_offset: DVec2,
    stop_profiles: [StopProfile; 2],
    stem_resume: Option<(Point, u64)>,
}

const SETTLE_BIN_US: u64 = 100_000;
const SETTLE_BINS: usize = 6;
const SETTLE_TRIALS: usize = 7;

#[derive(Default)]
struct StopProfile {
    trials: [[f64; SETTLE_BINS]; SETTLE_TRIALS],
    count: usize,
    next: usize,
}

impl StopProfile {
    fn record(&mut self, bins: [Option<(f64, f64)>; SETTLE_BINS]) {
        let Some((tail_min, tail_max)) = bins[SETTLE_BINS - 1] else {
            return;
        };
        if tail_max - tail_min > 0.38 || bins.iter().any(Option::is_none) {
            return;
        }
        let center = (tail_min + tail_max) * 0.5;
        let row = bins.map(|bin| {
            let (low, high) = bin.unwrap();
            (high - center).abs().max((low - center).abs())
        });
        // Exclude grossly non-settling gestures and accidental large updates.
        if row[0] > 5.0 || row[SETTLE_BINS - 2] > 1.25 {
            return;
        }
        self.trials[self.next] = row;
        self.next = (self.next + 1) % SETTLE_TRIALS;
        self.count = (self.count + 1).min(SETTLE_TRIALS);
    }

    // Robust envelope across earlier stops, aligned at the braking onset.
    fn envelope(&self, elapsed_us: u64) -> f64 {
        if self.count < 3 || elapsed_us >= SETTLE_BIN_US * SETTLE_BINS as u64 {
            return 0.0;
        }
        let bin = (elapsed_us / SETTLE_BIN_US) as usize;
        let mut values = self.trials.map(|trial| trial[bin]);
        let values = &mut values[..self.count];
        values.sort_unstable_by(f64::total_cmp);
        let median = (values[(self.count - 1) / 2] + values[self.count / 2]) * 0.5;
        let mut residuals = self.trials.map(|trial| (trial[bin] - median).abs());
        let residuals = &mut residuals[..self.count];
        residuals.sort_unstable_by(f64::total_cmp);
        let mad = (residuals[(self.count - 1) / 2] + residuals[self.count / 2]) * 0.5;
        (median + 1.5 * mad).clamp(0.0, 2.2)
    }
}

#[derive(Clone, Copy, Default)]
struct AxisMovement {
    direction: f64,
    peak_speed: f64,
    landing: Option<Landing>,
}

#[derive(Clone, Copy)]
struct Landing {
    started: u64,
    center: f64,
    activity: f64,
    oscillation: f64,
    previous_rate: f64,
    correction: Correction,
    bins: [Option<(f64, f64)>; SETTLE_BINS],
    recorded: bool,
}

#[derive(Clone, Copy, Default)]
struct Correction {
    direction: f64,
    duration: f64,
    travel: f64,
    peak_speed: f64,
}

impl Correction {
    fn observe(&mut self, delta: f64, dt: f64) {
        if delta.abs() < 0.012 {
            self.duration *= 0.8;
            self.travel *= 0.8;
            return;
        }
        if delta * self.direction < 0.0 || self.direction == 0.0 {
            *self = Self {
                direction: delta.signum(),
                ..Self::default()
            };
        }
        self.duration += dt;
        self.travel += delta.abs();
        self.peak_speed = self.peak_speed.max(delta.abs() / dt);
    }
}

impl AxisMovement {
    fn track(&mut self, delta: f64, speed: f64, dt: f64) {
        if speed >= 24.0 {
            let direction = delta.signum();
            self.peak_speed = if self.direction == direction {
                (self.peak_speed * (1.0 - 2.0 * dt)).max(speed)
            } else {
                speed
            };
            self.direction = direction;
        }
    }

    fn aim(
        &mut self,
        observed: f64,
        previous: f64,
        velocity: f64,
        timing: (f64, u64),
        activity: f64,
        profile: &mut StopProfile,
    ) -> (f64, bool) {
        let (dt, now) = timing;
        let directed_rate = velocity * self.direction;
        if self.landing.is_none()
            && self.peak_speed >= 28.0
            && directed_rate <= (self.peak_speed * (0.28 + 0.045 * activity)).max(10.0)
        {
            self.landing = Some(Landing {
                started: now,
                center: previous,
                activity: velocity.abs(),
                oscillation: 0.0,
                previous_rate: velocity,
                correction: Correction::default(),
                bins: [None; SETTLE_BINS],
                recorded: false,
            });
        }
        let Some(landing) = self.landing.as_mut() else {
            return (observed, false);
        };

        // A bounded-innovation estimate follows the center of the wobble
        // without letting its peaks become cursor destinations.
        landing.oscillation *= (-dt / 0.19).exp();
        if velocity * landing.previous_rate < 0.0 {
            landing.oscillation = landing.oscillation.max((landing.activity * 0.085).min(1.8));
        }
        landing.previous_rate = velocity;
        landing.activity += (velocity.abs() - landing.activity) * low_pass_alpha(4.0, dt);
        landing.center += (observed - landing.center).clamp(-0.9, 0.9) * low_pass_alpha(2.2, dt);
        landing.correction.observe(observed - previous, dt);
        let elapsed_us = now - landing.started;
        let elapsed = elapsed_us as f64 / 1e6;
        let bin = (elapsed_us / SETTLE_BIN_US) as usize;
        if let Some(bounds) = landing.bins.get_mut(bin) {
            let (low, high) = bounds.get_or_insert((observed, observed));
            *low = low.min(observed);
            *high = high.max(observed);
        } else if !landing.recorded {
            if landing.activity < 7.0 && activity < 0.9 {
                profile.record(landing.bins);
            }
            landing.recorded = true;
        }
        let correction = landing.correction;
        // During active settling, require a sustained new excursion. As
        // oscillation energy falls, small intentional adjustments get through.
        let transient = (self.peak_speed / 55.0).clamp(0.4, 2.0) * (-elapsed / 0.21).exp();
        let activity_margin = (landing.activity * 0.023).min(0.65);
        let measured_envelope = profile.envelope(elapsed_us) * 0.8;
        let imu_margin = activity.min(2.5) * 0.13 * (-elapsed / 0.20).exp();
        let distance = 0.14
            + transient
                .max(activity_margin)
                .max(landing.oscillation)
                .max(measured_envelope)
            + imu_margin;
        let duration = if elapsed < 0.34 {
            0.18
        } else {
            0.085 + (landing.oscillation * 0.075).min(0.075)
        };
        let consistent = correction.duration >= duration
            && correction.travel >= distance
            && (observed - landing.center).abs() >= distance * 0.42
            && (velocity.abs() >= correction.peak_speed * 0.60 || elapsed >= 0.50);
        // Strong re-acceleration after braking makes a large correction usable
        // without waiting for a full settling interval.
        let fast = correction.duration >= 0.045
            && correction.travel >= (distance * 2.6).max(2.8)
            && velocity.abs() >= 31.0
            && velocity.abs() >= correction.peak_speed * 0.83;
        if consistent || fast {
            self.landing = None;
            self.direction = correction.direction;
            self.peak_speed = 0.0;
            return (observed, true);
        }
        (landing.center, false)
    }
}

struct FilteredMotion {
    raw: DVec2,
    value: DVec2,
    derivative: DVec2,
    speed_envelope: DVec2,
    held: DVec2,
    time_us: u64,
    movement: [AxisMovement; 2],
}

impl FilteredMotion {
    fn update(
        &mut self,
        angles: DVec2,
        gyro: Option<DVec2>,
        acceleration: Option<f64>,
        time_us: u64,
        profiles: &mut [StopProfile; 2],
    ) {
        let dt = time_us.saturating_sub(self.time_us).clamp(1_000, 100_000) as f64 / 1e6;
        let rate = (angles - self.raw) / dt;
        let rate_alpha = low_pass_alpha(2.0, dt);
        self.derivative = self.derivative.lerp(rate, rate_alpha);
        self.speed_envelope = self.speed_envelope.lerp(rate.abs(), rate_alpha);

        // One Euro cutoff, gated by directional consistency on each axis.
        // Alternating velocity can be large even when the user's aim is steady.
        let signed_speed = self.derivative.abs();
        let coherence = ((signed_speed / (self.speed_envelope + DVec2::splat(0.5))
            - DVec2::splat(0.35))
            / 0.65)
            .clamp(DVec2::ZERO, DVec2::ONE);
        let mut speed = signed_speed * coherence;
        if let Some(gyro) = gyro {
            let agreement = gyro.cmpgt(DVec2::ZERO) & rate.cmpgt(DVec2::ZERO)
                | gyro.cmplt(DVec2::ZERO) & rate.cmplt(DVec2::ZERO);
            let assistance = ((coherence - DVec2::splat(0.6)) / 0.4).clamp(DVec2::ZERO, DVec2::ONE);
            let gyro_speed = gyro.abs().min(rate.abs() * 1.5);
            speed += DVec2::select(
                agreement,
                (gyro_speed - signed_speed).max(DVec2::ZERO) * assistance * 0.45,
                DVec2::ZERO,
            );
        }
        let cutoff = (DVec2::splat(0.85) + 0.32 * speed).min(DVec2::splat(19.0));
        let alpha = DVec2::new(low_pass_alpha(cutoff.x, dt), low_pass_alpha(cutoff.y, dt));

        let reversing_speed = (self.speed_envelope - signed_speed).max(DVec2::ZERO);
        let deadband = (DVec2::splat(0.14) + (0.033 * reversing_speed).min(DVec2::splat(0.28)))
            * (DVec2::ONE - speed / 13.0).max(DVec2::ZERO);
        for (axis, profile) in profiles.iter_mut().enumerate() {
            let movement = &mut self.movement[axis];
            let (aim, relaunched) = movement.aim(
                angles[axis],
                self.raw[axis],
                rate[axis],
                (dt, time_us),
                acceleration.unwrap_or(0.0),
                profile,
            );
            let settling = movement.landing.is_some();
            if settling {
                let forward = (aim - self.held[axis]) * movement.direction;
                let advance = (forward - 0.12).max(0.0) * low_pass_alpha(8.0, dt);
                self.held[axis] += advance * movement.direction;
                self.value[axis] = self.held[axis];
            } else {
                let response = if relaunched {
                    alpha[axis].max(low_pass_alpha(10.0, dt))
                } else {
                    alpha[axis]
                };
                self.value[axis] += (aim - self.value[axis]) * response;
                let delta = self.value[axis] - self.held[axis];
                self.held[axis] += delta - delta.clamp(-deadband[axis], deadband[axis]);
                movement.track(angles[axis] - self.raw[axis], speed[axis], dt);
            }
        }
        self.raw = angles;
        self.time_us = time_us;
    }
}

const STEM_HISTORY_MS: u64 = 1_000;
const STEM_LOOKBACK_MS: u64 = 650;
const STEM_QUIET_MS: u64 = 100;
const STEM_CONTACT_HOLD_MS: u64 = 80;
const STEM_RELEASE_MIN_MS: u64 = 120;
const STEM_RELEASE_MAX_MS: u64 = 450;
const STEM_RESUME_MS: u64 = 140;

struct StemFrame {
    time: u64,
    pose: DQuat,
    cursor: Option<Point>,
    stable: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StemMotion {
    Track,
    Freeze,
    Resume(Point),
}

#[derive(Default)]
pub struct StemGuard {
    history: VecDeque<StemFrame>,
    quiet_since: Option<u64>,
    contact: Option<(u64, Option<Point>)>,
    confirmed: Option<(u64, Option<Point>)>,
}

impl StemGuard {
    pub fn clear(&mut self) {
        self.history.clear();
        self.quiet_since = None;
        self.contact = None;
        self.confirmed = None;
    }

    pub fn track(&mut self, pose: DQuat, time: u64, cursor: Option<Point>) -> StemMotion {
        while self
            .history
            .front()
            .is_some_and(|frame| time.saturating_sub(frame.time) > STEM_HISTORY_MS)
        {
            self.history.pop_front();
        }
        let (step, speed) = self.history.back().map_or((0.0, 0.0), |last| {
            let step = separation(last.pose, pose);
            (
                step,
                step * 1000.0 / (time.saturating_sub(last.time)).max(1) as f64,
            )
        });
        if speed <= 13.0 && step <= 0.45 {
            self.quiet_since.get_or_insert(time);
        } else {
            self.quiet_since = None;
        }
        let quiet = self
            .quiet_since
            .is_some_and(|since| time.saturating_sub(since) >= STEM_QUIET_MS);
        let impact_anchor = (step >= 0.85 && speed >= 45.0)
            .then(|| {
                self.history
                    .iter()
                    .rev()
                    .take_while(|frame| time.saturating_sub(frame.time) <= 70)
                    .find(|frame| frame.stable && frame.cursor.is_some())
            })
            .flatten();

        let motion = if let Some((started, anchor)) = self.confirmed {
            let elapsed = time.saturating_sub(started);
            if elapsed >= STEM_RELEASE_MAX_MS || (elapsed >= STEM_RELEASE_MIN_MS && quiet) {
                self.clear();
                anchor.map_or(StemMotion::Track, StemMotion::Resume)
            } else {
                StemMotion::Freeze
            }
        } else if self
            .contact
            .is_some_and(|(started, _)| time.saturating_sub(started) < STEM_CONTACT_HOLD_MS)
        {
            StemMotion::Freeze
        } else if let Some(stable) = impact_anchor {
            self.contact = Some((time, stable.cursor));
            StemMotion::Freeze
        } else {
            StemMotion::Track
        };
        self.history.push_back(StemFrame {
            time,
            pose,
            cursor,
            stable: quiet && motion == StemMotion::Track,
        });
        motion
    }

    pub fn on_action(&mut self, time: u64, cursor: Option<Point>) -> Option<Point> {
        let anchor = if let Some((_, anchor)) = self.confirmed {
            anchor.or(cursor)
        } else if let Some((_, Some(anchor))) = self
            .contact
            .filter(|(at, _)| time.saturating_sub(*at) <= STEM_LOOKBACK_MS)
        {
            Some(anchor)
        } else {
            let current_pose = self.history.back().map(|frame| frame.pose);
            self.history
                .iter()
                .rev()
                .take_while(|frame| time.saturating_sub(frame.time) <= STEM_LOOKBACK_MS)
                .find(|frame| frame.stable && frame.cursor.is_some())
                .filter(|frame| {
                    current_pose.is_some_and(|pose| separation(frame.pose, pose) >= 0.65)
                })
                .and_then(|frame| frame.cursor)
                .or(cursor)
        };
        self.confirmed = Some((time, anchor));
        self.quiet_since = None;
        anchor
    }
}

fn low_pass_alpha(cutoff: f64, dt: f64) -> f64 {
    let rate = std::f64::consts::TAU * cutoff * dt;
    rate / (1.0 + rate)
}

#[cfg(windows)]
pub struct OutputTimer(windows_sys::Win32::Foundation::HANDLE);

#[cfg(windows)]
impl OutputTimer {
    pub fn new() -> Self {
        use windows_sys::Win32::System::Threading::{
            CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, CreateWaitableTimerExW,
            SYNCHRONIZATION_SYNCHRONIZE, TIMER_MODIFY_STATE,
        };
        Self(unsafe {
            CreateWaitableTimerExW(
                std::ptr::null(),
                std::ptr::null(),
                CREATE_WAITABLE_TIMER_HIGH_RESOLUTION,
                TIMER_MODIFY_STATE | SYNCHRONIZATION_SYNCHRONIZE,
            )
        })
    }

    pub fn sleep(&self, duration: Duration) {
        use windows_sys::Win32::{
            Foundation::WAIT_OBJECT_0,
            System::Threading::{SetWaitableTimer, WaitForSingleObject},
        };
        let due = -(duration.as_nanos().div_ceil(100) as i64).max(1);
        if !self.0.is_null()
            && unsafe { SetWaitableTimer(self.0, &due, 0, None, std::ptr::null(), 0) } != 0
            && unsafe { WaitForSingleObject(self.0, 20) } == WAIT_OBJECT_0
        {
            return;
        }
        std::thread::sleep(duration);
    }
}

#[cfg(windows)]
impl Drop for OutputTimer {
    fn drop(&mut self) {
        if !self.0.is_null() {
            unsafe { windows_sys::Win32::Foundation::CloseHandle(self.0) };
        }
    }
}

#[cfg(not(windows))]
pub struct OutputTimer;

#[cfg(not(windows))]
impl OutputTimer {
    pub fn new() -> Self {
        Self
    }

    pub fn sleep(&self, duration: Duration) {
        std::thread::sleep(duration);
    }
}

#[derive(Default)]
pub struct ScrollMode {
    pub enabled: bool,
    neutral: Option<(f64, u64)>,
    remainder: f64,
}

impl ScrollMode {
    pub fn neutral_angle(&self) -> Option<f64> {
        self.neutral.map(|(angle, _)| angle)
    }

    pub fn reset(&mut self) {
        self.neutral = None;
        self.remainder = 0.0;
    }

    pub fn update(&mut self, down: f64, time_ms: u64) -> i32 {
        let (anchor, previous) = self.neutral.get_or_insert((down, time_ms));
        let dt = time_ms.saturating_sub(*previous).min(60) as f64 / 1000.0;
        *previous = time_ms;
        let offset = down - *anchor;
        let rate = ((offset.abs() - 3.0).max(0.0) * 0.75).min(12.0);
        if rate == 0.0 || self.remainder.signum() != offset.signum() {
            self.remainder = 0.0;
        }
        self.remainder += offset.signum() * rate * dt;
        let clicks = self.remainder.trunc() as i32;
        self.remainder -= f64::from(clicks);
        clicks
    }
}

impl Pointer {
    pub fn new(screen: Screen) -> Self {
        Self {
            screen,
            motion: None,
            gain: 1.0,
            gain_offset: DVec2::ZERO,
            stop_profiles: [StopProfile::default(), StopProfile::default()],
            stem_resume: None,
        }
    }

    pub fn reset(&mut self) {
        self.motion = None;
        self.stem_resume = None;
    }

    pub fn recenter_gain(&mut self) {
        self.gain_offset = DVec2::ZERO;
    }

    pub fn resume_after_stem_press(&mut self, anchor: Point, time_ms: u64) {
        self.reset();
        self.stem_resume = Some((anchor, time_ms));
    }

    pub fn adjust_gain(&mut self, steps: i8) -> f64 {
        let gain = (self.gain * 1.12_f64.powi(steps.into())).clamp(0.35, 2.0);
        if let Some(motion) = &self.motion {
            self.gain_offset += motion.held * (self.gain - gain);
        }
        self.gain = gain;
        self.gain
    }

    pub fn learned_stops(&self) -> (usize, usize) {
        (self.stop_profiles[0].count, self.stop_profiles[1].count)
    }

    #[cfg(windows)]
    pub fn gain(&self) -> f64 {
        self.gain
    }

    #[cfg(test)]
    pub fn update(&mut self, direction: Direction, gyro: Option<DVec2>, time_us: u64) -> Point {
        self.update_with_imu(direction, gyro, None, time_us)
    }

    pub fn update_with_imu(
        &mut self,
        direction: Direction,
        gyro: Option<DVec2>,
        acceleration: Option<f64>,
        time_us: u64,
    ) -> Point {
        let angles = DVec2::new(direction.yaw, direction.down);
        let motion = self.motion.get_or_insert(FilteredMotion {
            raw: angles,
            value: angles,
            derivative: DVec2::ZERO,
            speed_envelope: DVec2::ZERO,
            held: angles,
            time_us,
            movement: [AxisMovement::default(); 2],
        });
        if time_us > motion.time_us {
            motion.update(angles, gyro, acceleration, time_us, &mut self.stop_profiles);
        }
        let blend = self.stem_resume.and_then(|(anchor, started)| {
            let elapsed = (time_us / 1000).saturating_sub(started);
            if elapsed >= STEM_RESUME_MS {
                self.stem_resume = None;
                None
            } else {
                let fraction = elapsed as f64 / STEM_RESUME_MS as f64;
                Some((anchor, fraction * fraction * (3.0 - 2.0 * fraction)))
            }
        });
        let mut target = self
            .screen
            .project(motion.held * self.gain + self.gain_offset);
        if let Some((anchor, blend)) = blend {
            target = DVec2::new(anchor.x.into(), anchor.y.into()).lerp(target, blend);
        }
        Point {
            x: target.x.round() as i32,
            y: target.y.round() as i32,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pose::Axes;
    use glam::DQuat;

    #[test]
    fn stem_impulse_holds_and_recovers_the_click_anchor() {
        let mut guard = StemGuard::default();
        let pose = |yaw: f64| DQuat::from_rotation_z(-yaw.to_radians());
        let anchor = Point { x: 600, y: 400 };
        let shaken = Point { x: 680, y: 400 };
        for time in (0..=160).step_by(20) {
            assert_eq!(
                guard.track(pose(0.0), time, Some(anchor)),
                StemMotion::Track
            );
        }
        assert_eq!(
            guard.track(pose(2.0), 180, Some(anchor)),
            StemMotion::Freeze
        );
        assert_eq!(
            guard.track(pose(1.0), 200, Some(anchor)),
            StemMotion::Freeze
        );
        assert_eq!(guard.track(pose(1.0), 280, Some(shaken)), StemMotion::Track);
        assert_eq!(guard.on_action(280, Some(shaken)), Some(anchor));
        assert_eq!(
            guard.track(pose(1.0), 300, Some(anchor)),
            StemMotion::Freeze
        );
        assert_eq!(
            guard.track(pose(2.5), 400, Some(anchor)),
            StemMotion::Freeze
        );
        for time in (420..=500).step_by(20) {
            assert_eq!(
                guard.track(pose(2.5), time, Some(anchor)),
                StemMotion::Freeze
            );
        }
        assert_eq!(
            guard.track(pose(2.5), 520, Some(anchor)),
            StemMotion::Resume(anchor)
        );
    }

    #[test]
    fn stem_hold_has_a_deadline_when_the_user_keeps_moving() {
        let mut guard = StemGuard::default();
        let anchor = Point { x: 600, y: 400 };
        guard.track(DQuat::IDENTITY, 0, Some(anchor));
        assert_eq!(guard.on_action(0, Some(anchor)), Some(anchor));
        for time in (20..STEM_RELEASE_MAX_MS).step_by(20) {
            let pose = DQuat::from_rotation_z(time as f64 * 0.003);
            assert_eq!(guard.track(pose, time, Some(anchor)), StemMotion::Freeze);
        }
        let pose = DQuat::from_rotation_z(STEM_RELEASE_MAX_MS as f64 * 0.003);
        assert_eq!(
            guard.track(pose, STEM_RELEASE_MAX_MS, Some(anchor)),
            StemMotion::Resume(anchor)
        );
    }

    #[test]
    fn repeated_stem_presses_preserve_the_original_off_center_mapping() {
        let screen = Screen {
            width: 2560,
            height: 1440,
            edge_slopes: DVec2::new(20.0_f64.to_radians().tan(), 13.0_f64.to_radians().tan()),
        };
        let mut pointer = Pointer::new(screen);
        let mut guard = StemGuard::default();
        let aim = DQuat::from_rotation_z(-0.15) * DQuat::from_rotation_y(-0.10);
        let touched = aim * DQuat::from_rotation_z(-2.0_f64.to_radians());
        let released = aim * DQuat::from_rotation_z(-0.8_f64.to_radians());
        let direction =
            |pose| Direction::from_pose(pose, DQuat::IDENTITY, Axes::CALIBRATED).unwrap();
        let original = pointer.update(direction(aim), None, 0);
        let mut cursor = original;
        let mut clicks = 0;
        for time in (0..24_000).step_by(20) {
            let phase = time % 1_200;
            let pose = match phase {
                200..=220 => touched,
                240..=540 => released,
                _ => aim,
            };
            let motion = guard.track(pose, time, Some(cursor));
            if phase == 280 {
                cursor = guard.on_action(time, Some(cursor)).unwrap();
                assert!((cursor.x - original.x).abs() <= 12);
                assert!((cursor.y - original.y).abs() <= 2);
                clicks += 1;
                continue;
            }
            match motion {
                StemMotion::Freeze => continue,
                StemMotion::Resume(anchor) => {
                    pointer.resume_after_stem_press(anchor, time);
                    assert_eq!(pointer.update(direction(pose), None, time * 1000), anchor);
                    cursor = anchor;
                    continue;
                }
                StemMotion::Track => {}
            }
            let point = pointer.update(direction(pose), None, time * 1000);
            cursor = point;
            if phase == 1_180 {
                assert!((cursor.x - original.x).abs() <= 12);
                assert!((cursor.y - original.y).abs() <= 2);
            }
        }
        assert_eq!(clicks, 20);
        assert_eq!(pointer.gain_offset, DVec2::ZERO);
    }

    #[test]
    fn small_stationary_wobble_is_held_and_deliberate_turns_reach_edge() {
        let screen = Screen {
            width: 2560,
            height: 1440,
            edge_slopes: DVec2::new(20.0_f64.to_radians().tan(), 13.0_f64.to_radians().tan()),
        };
        let mut pointer = Pointer::new(screen);
        let orientation = |degrees: f64| {
            Direction::from_pose(
                DQuat::from_rotation_z(-degrees.to_radians()),
                DQuat::IDENTITY,
                Axes::CALIBRATED,
            )
            .unwrap()
        };
        let initial = pointer.update(orientation(0.0), None, 0);
        for sample in 1..=80 {
            let yaw = 0.12 * (sample as f64 * 0.7).sin();
            assert_eq!(
                pointer.update(orientation(yaw), None, sample * 20_000),
                initial
            );
        }
        assert!(pointer.update(orientation(20.0), None, 1_620_000).x >= 2020);
        for sample in 82..=120 {
            pointer.update(orientation(25.0), None, sample * 20_000);
        }
        assert!(pointer.update(orientation(25.0), None, 2_420_000).x == 2559);
    }

    #[test]
    fn axis_jitter_stays_held_during_a_turn_on_the_other_axis() {
        let initial = DVec2::new(4.0, -3.0);
        let mut motion = FilteredMotion {
            raw: initial,
            value: initial,
            derivative: DVec2::ZERO,
            speed_envelope: DVec2::ZERO,
            held: initial,
            time_us: 0,
            movement: [AxisMovement::default(); 2],
        };
        let mut profiles = [StopProfile::default(), StopProfile::default()];
        for i in 1..=250 {
            let sample = i as f64;
            let jitter = 0.45 * (sample * 0.62).sin()
                + 0.20 * (sample * 0.127).sin()
                + 0.14 * (sample * 2.57).sin();
            motion.update(
                initial + DVec2::new(0.04 * sample, jitter),
                None,
                None,
                i * 20_000,
                &mut profiles,
            );
            assert!((motion.held.y - initial.y).abs() < 0.16);
        }
        assert!(motion.held.x > initial.x + 9.5);
    }

    fn head_turn(time: f64, amplitude: f64, wobble: f64, frequency: f64) -> f64 {
        let t = (time / 0.26).clamp(0.0, 1.0);
        let reach = amplitude * t.powi(3) * (10.0 - 15.0 * t + 6.0 * t * t);
        let stopped = (time - 0.26).max(0.0);
        reach
            + wobble * (-stopped / 0.25).exp() * (std::f64::consts::TAU * frequency * stopped).sin()
    }

    #[test]
    fn revisiting_a_stop_with_damped_head_motion_keeps_the_cursor_from_backtracking() {
        for (wobble, frequency) in [(0.8, 2.6), (1.5, 3.6), (2.4, 4.5)] {
            for step_us in [10_000, 20_000, 24_000] {
                let mut pointer = Pointer::new(Screen {
                    width: 1921,
                    height: 1081,
                    edge_slopes: DVec2::splat(0.35),
                });
                let mut peak_x = 0;
                let mut backtrack = 0;
                let mut first = None;
                for time in (0..800_000).step_by(step_us) {
                    let seconds = time as f64 / 1e6;
                    let yaw = head_turn(seconds, 16.0, wobble, frequency);
                    let pitch = head_turn(seconds, 0.0, wobble * 0.2, frequency)
                        + 0.06 * (39.0 * seconds).sin();
                    let rotation = DQuat::from_rotation_z(-yaw.to_radians())
                        * DQuat::from_rotation_y(pitch.to_radians());
                    let direction =
                        Direction::from_pose(rotation, DQuat::IDENTITY, Axes::CALIBRATED).unwrap();
                    let point = pointer.update(direction, None, time);
                    if point.x > 968 {
                        first.get_or_insert(time);
                    }
                    peak_x = peak_x.max(point.x);
                    if time > 220_000 {
                        backtrack = backtrack.max(peak_x - point.x);
                    }
                }
                assert!(first.unwrap_or(u64::MAX) <= 100_000);
                assert!(
                    backtrack <= 3,
                    "{wobble}/{frequency}/{step_us}: {backtrack}px"
                );
                let expected = Screen {
                    width: 1921,
                    height: 1081,
                    edge_slopes: DVec2::splat(0.35),
                }
                .project(DVec2::new(16.0, 0.0))
                .x;
                assert!(
                    (f64::from(peak_x) - expected).abs() <= 30.0,
                    "{wobble}/{frequency}/{step_us}: {peak_x}px vs {expected}px"
                );
            }
        }
    }

    #[test]
    fn settled_pointer_accepts_small_correction_and_fast_intentional_reverse() {
        for (start, amount, duration, max_wait) in
            [(0.57, -0.55, 0.17, 0.22), (0.29, -5.0, 0.16, 0.12)]
        {
            let mut pointer = Pointer::new(Screen {
                width: 1921,
                height: 1081,
                edge_slopes: DVec2::splat(0.35),
            });
            let mut anchor = 960;
            let mut reverse_at = None;
            for time in (0..1_000_000).step_by(20_000) {
                let seconds = time as f64 / 1e6;
                let t = ((seconds - start) / duration).clamp(0.0, 1.0);
                let correction = amount * t * t * (3.0 - 2.0 * t);
                let yaw = head_turn(seconds, 16.0, 1.1, 3.4) + correction;
                let pose = DQuat::from_rotation_z(-yaw.to_radians());
                let direction =
                    Direction::from_pose(pose, DQuat::IDENTITY, Axes::CALIBRATED).unwrap();
                let x = pointer.update(direction, None, time).x;
                if seconds <= start {
                    anchor = anchor.max(x);
                } else if x <= anchor - 4 {
                    reverse_at.get_or_insert(seconds);
                }
            }
            assert!(
                reverse_at.is_some_and(|time| time - start <= max_wait),
                "{start}: {reverse_at:?}"
            );
        }
    }

    #[test]
    fn learns_the_typical_stop_across_repetitions_without_teaching_it_the_outlier() {
        let mut profile = StopProfile::default();
        for swing in [1.1, 0.95, 1.2, 4.8] {
            let mut bins = [Some((-0.06, 0.08)); SETTLE_BINS];
            bins[0] = Some((-0.2, swing));
            profile.record(bins);
        }
        assert_eq!(profile.count, 4);
        let baseline = profile.envelope(55_000);
        assert!((1.1..1.5).contains(&baseline), "{baseline}");
        let mut turning_again = [Some((0.0, 0.1)); SETTLE_BINS];
        turning_again[5] = Some((0.0, 3.5));
        profile.record(turning_again);
        assert_eq!(profile.count, 4);
        assert!(profile.envelope(500_000) < 0.11);
    }

    #[test]
    fn acceleration_changes_braking_at_the_same_measured_rotation() {
        let movement = AxisMovement {
            direction: 1.0,
            peak_speed: 100.0,
            landing: None,
        };
        let mut profile = StopProfile::default();
        let mut without = movement;
        let mut with = movement;
        without.aim(3.15, 2.55, 30.0, (0.020, 100_000), 0.0, &mut profile);
        with.aim(3.15, 2.55, 30.0, (0.020, 100_000), 0.8, &mut profile);
        assert!(without.landing.is_none());
        assert!(with.landing.is_some());
    }

    #[test]
    fn head_scroll_uses_mode_entry_pitch_as_its_neutral() {
        let mut scroll = ScrollMode::default();
        assert_eq!(scroll.update(12.0, 0), 0);
        assert_eq!(scroll.update(14.0, 20), 0);
        let down: i32 = (2..=60).map(|i| scroll.update(23.0, i * 20)).sum();
        let up: i32 = (61..=120).map(|i| scroll.update(1.0, i * 20)).sum();
        assert!(down > 0 && up < 0);
        assert_eq!(scroll.update(12.0, 2420), 0);
    }

    #[test]
    fn screen_plane_projects_physical_dimensions_and_diagonal_corners() {
        let screen = Screen {
            width: 1921,
            height: 1081,
            edge_slopes: DVec2::new(60.0, 34.0) / 140.0,
        };
        let physical_right: f64 = 30.0;
        let physical_up: f64 = 17.0;
        let distance: f64 = 70.0;
        let yaw = physical_right.atan2(distance).to_degrees();
        let pitch = -physical_up
            .atan2(physical_right.hypot(distance))
            .to_degrees();
        let corner = screen.project(DVec2::new(yaw, pitch));
        assert!(corner.distance(DVec2::new(1920.0, 0.0)) < 1e-9);
        assert!(
            screen
                .project(DVec2::new(yaw, 0.0))
                .distance(DVec2::new(1920.0, 540.0))
                < 1e-9
        );
    }

    #[test]
    fn centers_clamps_and_inverts_screen_y() {
        let screen = Screen {
            width: 1920,
            height: 1080,
            edge_slopes: DVec2::new(20.0_f64.to_radians().tan(), 13.0_f64.to_radians().tan()),
        };
        let project = |pose| {
            let ray = Direction::from_pose(pose, DQuat::IDENTITY, Axes::CALIBRATED).unwrap();
            screen.project(DVec2::new(ray.yaw, ray.down))
        };
        let center = project(DQuat::IDENTITY);
        assert_eq!(center, DVec2::new(959.5, 539.5));
        let right = project(DQuat::from_rotation_z(-20.0_f64.to_radians()));
        assert!((right.x - 1919.0).abs() < 1e-8);
        let top = project(DQuat::from_rotation_y(-13.0_f64.to_radians()));
        assert!(top.y.abs() < 1e-8);
        let outside = project(DQuat::from_rotation_z(30.0_f64.to_radians()));
        assert_eq!(outside.x, 0.0);
    }
}
