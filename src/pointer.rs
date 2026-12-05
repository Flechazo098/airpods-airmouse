use std::{
    collections::VecDeque,
    time::{Duration, Instant},
};

use glam::{DQuat, DVec2};

use crate::gesture::{Action, Gesture, Point};
use crate::pose::{Direction, separation};

#[derive(Clone, Copy)]
pub struct Screen {
    pub width: i32,
    pub height: i32,
    pub horizontal: f64,
    pub vertical: f64,
}

impl Screen {
    fn project(self, ray: Direction) -> DVec2 {
        let radius = DVec2::new((self.width - 1) as f64, (self.height - 1) as f64) * 0.5;
        let limits = DVec2::new(
            self.horizontal.to_radians().tan(),
            self.vertical.to_radians().tan(),
        );
        let normalized = DVec2::new(ray.right, -ray.up) / (ray.depth * limits);
        radius + radius * normalized.clamp(DVec2::NEG_ONE, DVec2::ONE)
    }
}

pub struct Pointer {
    screen: Screen,
    motion: Option<FilteredMotion>,
    gesture: Gesture,
    click_enabled: bool,
    gain: f64,
    gain_offset: DVec2,
    stem_resume: Option<(Point, u64)>,
}

struct FilteredMotion {
    raw: DVec2,
    value: DVec2,
    derivative: DVec2,
    speed_envelope: DVec2,
    held: DVec2,
    time_ms: u64,
}

impl FilteredMotion {
    fn update(&mut self, angles: DVec2, time_ms: u64) {
        let dt = time_ms.saturating_sub(self.time_ms).clamp(1, 100) as f64 / 1000.0;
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
        let speed = signed_speed * coherence;
        let cutoff = (DVec2::splat(0.85) + 0.32 * speed).min(DVec2::splat(16.0));
        let alpha = DVec2::new(low_pass_alpha(cutoff.x, dt), low_pass_alpha(cutoff.y, dt));
        self.value += (angles - self.value) * alpha;

        // A deadband around the held angle stabilizes arbitrary screen positions.
        let reversing_speed = (self.speed_envelope - signed_speed).max(DVec2::ZERO);
        let deadband = (DVec2::splat(0.14) + (0.033 * reversing_speed).min(DVec2::splat(0.28)))
            * (DVec2::ONE - speed / 13.0).max(DVec2::ZERO);
        let delta = self.value - self.held;
        self.held += delta - delta.clamp(-deadband, deadband);
        self.raw = angles;
        self.time_ms = time_ms;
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
            .is_some_and(|frame| time - frame.time > STEM_HISTORY_MS)
        {
            self.history.pop_front();
        }
        let (step, speed) = self.history.back().map_or((0.0, 0.0), |last| {
            let step = separation(last.pose, pose);
            (step, step * 1000.0 / (time - last.time).max(1) as f64)
        });
        if speed <= 13.0 && step <= 0.45 {
            self.quiet_since.get_or_insert(time);
        } else {
            self.quiet_since = None;
        }
        let quiet = self
            .quiet_since
            .is_some_and(|since| time - since >= STEM_QUIET_MS);
        let impact_anchor = (step >= 0.85 && speed >= 45.0)
            .then(|| {
                self.history
                    .iter()
                    .rev()
                    .take_while(|frame| time - frame.time <= 70)
                    .find(|frame| frame.stable && frame.cursor.is_some())
            })
            .flatten();

        let motion = if let Some((started, anchor)) = self.confirmed {
            let elapsed = time - started;
            if elapsed >= STEM_RELEASE_MAX_MS || (elapsed >= STEM_RELEASE_MIN_MS && quiet) {
                self.clear();
                anchor.map_or(StemMotion::Track, StemMotion::Resume)
            } else {
                StemMotion::Freeze
            }
        } else if self
            .contact
            .is_some_and(|(started, _)| time - started < STEM_CONTACT_HOLD_MS)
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
        } else if let Some((_, Some(anchor))) =
            self.contact.filter(|(at, _)| time - at <= STEM_LOOKBACK_MS)
        {
            Some(anchor)
        } else {
            let current_pose = self.history.back().map(|frame| frame.pose);
            self.history
                .iter()
                .rev()
                .take_while(|frame| time - frame.time <= STEM_LOOKBACK_MS)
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

const OUTPUT_PERIOD: Duration = Duration::from_nanos(8_333_333);
const STEP_BLEND: Duration = Duration::from_millis(16);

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
pub struct CursorOutput {
    step: Option<(Instant, DVec2, DVec2)>,
    next_tick: Option<Instant>,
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

impl CursorOutput {
    pub fn clear(&mut self) {
        *self = Self::default();
    }

    pub fn wait(&self, now: Instant) -> Duration {
        let poll_interval = Duration::from_millis(3);
        self.next_tick.map_or(poll_interval, |tick| {
            tick.saturating_duration_since(now).min(poll_interval)
        })
    }

    pub fn aim(&mut self, target: Point, last: Option<Point>, now: Instant) {
        let from = last.unwrap_or(target);
        if from == target {
            self.clear();
            return;
        }
        let target = DVec2::new(target.x.into(), target.y.into());
        if self
            .step
            .is_some_and(|(_, _, old_target)| old_target == target)
        {
            return;
        }
        let from = DVec2::new(from.x.into(), from.y.into());
        self.step = Some((now, from, target));
        self.next_tick.get_or_insert(now + OUTPUT_PERIOD);
    }

    pub fn tick(&mut self, now: Instant) -> Option<Point> {
        let deadline = self.next_tick?;
        if now < deadline {
            return None;
        }
        let (started, from, target) = self.step?;
        let elapsed = now.saturating_duration_since(started);
        let fraction = elapsed.as_secs_f64() / STEP_BLEND.as_secs_f64();
        if fraction >= 1.0 {
            self.clear();
        } else {
            self.next_tick = Some(
                deadline
                    .checked_add(OUTPUT_PERIOD)
                    .filter(|next| *next > now)
                    .unwrap_or(now + OUTPUT_PERIOD),
            );
        }
        let point = from.lerp(target, fraction.min(1.0));
        Some(Point {
            x: point.x.round() as i32,
            y: point.y.round() as i32,
        })
    }
}

impl Pointer {
    pub fn new(screen: Screen, click_enabled: bool) -> Self {
        Self {
            screen,
            motion: None,
            gesture: Gesture::new(),
            click_enabled,
            gain: 1.0,
            gain_offset: DVec2::ZERO,
            stem_resume: None,
        }
    }

    pub fn reset(&mut self, now: u64) {
        self.motion = None;
        self.stem_resume = None;
        self.cancel_gesture(now);
    }

    pub fn cancel_gesture(&mut self, now: u64) {
        self.gesture.reset(now);
    }

    pub fn recenter_gain(&mut self) {
        self.gain_offset = DVec2::ZERO;
    }

    pub fn resume_after_stem_press(&mut self, anchor: Point, time_ms: u64) {
        self.reset(time_ms);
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

    #[cfg(windows)]
    pub fn gain(&self) -> f64 {
        self.gain
    }

    pub fn update(
        &mut self,
        direction: Direction,
        pitch_rate: Option<f64>,
        time_ms: u64,
    ) -> Action {
        let angles = DVec2::new(direction.yaw, direction.down);
        let motion = self.motion.get_or_insert(FilteredMotion {
            raw: angles,
            value: angles,
            derivative: DVec2::ZERO,
            speed_envelope: DVec2::ZERO,
            held: angles,
            time_ms,
        });
        motion.update(angles, time_ms);
        let projected = motion.held * self.gain + self.gain_offset;
        let yaw = projected.x.to_radians();
        let down = projected.y.to_radians();
        let mut target = self.screen.project(Direction {
            right: yaw.sin() * down.cos(),
            up: -down.sin(),
            depth: (yaw.cos() * down.cos()).max(0.001),
            ..direction
        });
        if let Some((anchor, started)) = self.stem_resume {
            let elapsed = time_ms.saturating_sub(started);
            if elapsed < STEM_RESUME_MS {
                // Recover in screen space so a touch never changes the calibrated mapping.
                let fraction = elapsed as f64 / STEM_RESUME_MS as f64;
                let blend = fraction * fraction * (3.0 - 2.0 * fraction);
                target = DVec2::new(anchor.x.into(), anchor.y.into()).lerp(target, blend);
            } else {
                self.stem_resume = None;
            }
        }
        let point = Point {
            x: target.x.round() as i32,
            y: target.y.round() as i32,
        };
        if self.click_enabled {
            self.gesture.update(direction, pitch_rate, point, time_ms)
        } else {
            Action::Move(point)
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
            horizontal: 20.0,
            vertical: 13.0,
        };
        let mut pointer = Pointer::new(screen, false);
        let mut guard = StemGuard::default();
        let aim = DQuat::from_rotation_z(-0.15) * DQuat::from_rotation_y(-0.10);
        let touched = aim * DQuat::from_rotation_z(-2.0_f64.to_radians());
        let released = aim * DQuat::from_rotation_z(-0.8_f64.to_radians());
        let direction =
            |pose| Direction::from_pose(pose, DQuat::IDENTITY, Axes::CALIBRATED).unwrap();
        let Action::Move(original) = pointer.update(direction(aim), None, 0) else {
            panic!("calibrated pose must produce a cursor target");
        };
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
                    assert_eq!(
                        pointer.update(direction(pose), None, time),
                        Action::Move(anchor)
                    );
                    cursor = anchor;
                    continue;
                }
                StemMotion::Track => {}
            }
            let Action::Move(point) = pointer.update(direction(pose), None, time) else {
                panic!("the test disables automatic nod clicks");
            };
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
            horizontal: 20.0,
            vertical: 13.0,
        };
        let mut pointer = Pointer::new(screen, false);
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
            assert_eq!(pointer.update(orientation(yaw), None, sample * 20), initial);
        }
        assert!(
            matches!(pointer.update(orientation(20.0), None, 1620), Action::Move(point) if point.x >= 2020)
        );
        for sample in 82..=120 {
            pointer.update(orientation(25.0), None, sample * 20);
        }
        assert!(
            matches!(pointer.update(orientation(25.0), None, 2420), Action::Move(point) if point.x == 2559)
        );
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
            time_ms: 0,
        };
        for i in 1..=250 {
            let sample = i as f64;
            let jitter = 0.45 * (sample * 0.62).sin()
                + 0.20 * (sample * 0.127).sin()
                + 0.14 * (sample * 2.57).sin();
            motion.update(initial + DVec2::new(0.04 * sample, jitter), i * 20);
            assert!((motion.held.y - initial.y).abs() < 0.16);
        }
        assert!(motion.held.x > initial.x + 9.5);
    }

    #[test]
    fn output_blends_to_target_and_stops_after_settling() {
        let now = Instant::now();
        let mut output = CursorOutput::default();
        let origin = Point { x: 10, y: 20 };
        let target = Point { x: 90, y: 20 };
        output.aim(target, Some(origin), now);
        assert_eq!(output.tick(now), None);
        assert!(
            matches!(output.tick(now + Duration::from_millis(9)), Some(point) if (10..90).contains(&point.x))
        );
        assert_eq!(output.tick(now + Duration::from_millis(17)), Some(target));
        assert_eq!(output.tick(now + Duration::from_millis(50)), None);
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
    fn centers_clamps_and_inverts_screen_y() {
        let screen = Screen {
            width: 1920,
            height: 1080,
            horizontal: 20.0,
            vertical: 13.0,
        };
        let project = |pose| {
            screen.project(Direction::from_pose(pose, DQuat::IDENTITY, Axes::CALIBRATED).unwrap())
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
