use crate::pose::{Axes, separation};
use glam::{DQuat, DVec3, DVec4};

const STABLE_MS: u64 = 600;
const STABLE_DEGREES: f64 = 2.5;
// Keep the return window inside the smallest accepted upward tilt (6 degrees).
const RETURN_CENTER_DEGREES: f64 = 4.0;

#[derive(Clone, Copy)]
enum Stage {
    Neutral,
    Right(DQuat),
    Center(DQuat, DQuat),
    Up(DQuat, DQuat),
    Finish(Axes, DQuat),
}

pub struct Calibration {
    stage: Stage,
    guided: bool,
    hold: Option<Hold>,
    axes: Option<Axes>,
}

struct Hold {
    start_ms: u64,
    reference: DQuat,
    sum: DVec4,
}

impl Calibration {
    pub fn new(guided: bool) -> Self {
        Self {
            stage: Stage::Neutral,
            guided,
            hold: None,
            axes: None,
        }
    }

    pub fn recenter(&mut self) {
        self.stage = Stage::Neutral;
        self.hold = None;
    }

    pub fn reset_hold(&mut self) {
        self.hold = None;
    }

    pub fn prompt(&self) -> &'static str {
        match self.stage {
            Stage::Neutral => "看屏幕中心，保持头部稳定。",
            Stage::Right(_) => "向右转头约 15 度，停住。尽量保持水平。",
            Stage::Center(..) | Stage::Finish(..) => "回到屏幕中心，停住。",
            Stage::Up(..) => "向上抬头约 15 度，停住。尽量保持左右方向。",
        }
    }

    pub fn step(&self) -> (u8, u8) {
        if !self.guided || self.axes.is_some() {
            return (1, 1);
        }
        (
            match self.stage {
                Stage::Neutral => 1,
                Stage::Right(_) => 2,
                Stage::Center(..) => 3,
                Stage::Up(..) => 4,
                Stage::Finish(..) => 5,
            },
            5,
        )
    }

    pub fn progress(&self, time_ms: u64) -> f64 {
        self.hold.as_ref().map_or(0.0, |hold| {
            (time_ms.saturating_sub(hold.start_ms) as f64 / self.hold_duration() as f64).min(1.0)
        })
    }

    fn hold_duration(&self) -> u64 {
        if matches!(self.stage, Stage::Neutral) && self.guided {
            1_100
        } else {
            STABLE_MS
        }
    }

    pub fn push(&mut self, pose: DQuat, time_ms: u64) -> Option<(Axes, DQuat)> {
        let acceptable = match self.stage {
            Stage::Neutral => true,
            Stage::Right(center) => {
                let axis = turn_axis(center, pose);
                // The sender can use either vertical polarity. The guided right
                // turn determines its sign when Axes::from_turns builds the frame.
                (11.0..=38.0).contains(&separation(center, pose)) && axis.z.abs() > 0.65
            }
            Stage::Up(center, right) => {
                let axis = turn_axis(center, pose);
                let vertical = turn_axis(center, right);
                (6.0..=42.0).contains(&separation(center, pose)) && axis.dot(vertical).abs() < 0.4
            }
            Stage::Center(center, _) | Stage::Finish(_, center) => {
                separation(center, pose) <= RETURN_CENTER_DEGREES
            }
        };
        if !acceptable {
            self.hold = None;
            return None;
        }
        if self
            .hold
            .as_ref()
            .is_none_or(|hold| separation(hold.reference, pose) > STABLE_DEGREES)
        {
            self.hold = Some(Hold {
                start_ms: time_ms,
                reference: pose,
                sum: DVec4::ZERO,
            });
        }
        let duration = self.hold_duration();
        let hold = self.hold.as_mut().unwrap();
        let sign = if hold.reference.dot(pose) < 0.0 {
            -1.0
        } else {
            1.0
        };
        hold.sum += DVec4::from_array(pose.to_array()) * sign;
        if time_ms.saturating_sub(hold.start_ms) < duration {
            return None;
        }

        let mean = DQuat::from_array(hold.sum.normalize().to_array());
        self.hold = None;
        self.stage = match self.stage {
            Stage::Neutral if self.axes.is_some() || !self.guided => {
                return Some((self.axes.unwrap_or(Axes::CALIBRATED), mean));
            }
            Stage::Neutral => Stage::Right(mean),
            Stage::Right(center) => Stage::Center(center, mean),
            Stage::Center(_, right_turn) => Stage::Up(mean, right_turn),
            Stage::Up(center, right_turn) => match Axes::from_turns(center, right_turn, mean) {
                Some(axes) => Stage::Finish(axes, center),
                None => Stage::Neutral,
            },
            Stage::Finish(axes, center) => {
                self.axes = Some(axes);
                // Returning to center confirms the calibration without shifting its origin.
                return Some((axes, center));
            }
        };
        None
    }
}

fn turn_axis(from: DQuat, to: DQuat) -> DVec3 {
    let delta = to * from.conjugate();
    (DVec3::new(delta.x, delta.y, delta.z) * delta.w.signum()).normalize_or_zero()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn guided_calibration_waits_for_a_continuous_hold_near_center_after_looking_up() {
        let mut calibration = Calibration::new(true);
        let center = DQuat::IDENTITY;
        let right = DQuat::from_rotation_z(-16.0_f64.to_radians());
        // This upward angle used to fall inside the final return window.
        let up = DQuat::from_rotation_y(-7.0_f64.to_radians());
        let mut time = 0;
        for (pose, frame_count, expected_step) in [
            (center, 60, 2),
            (right, 35, 3),
            (center, 35, 4),
            (up, 70, 5),
        ] {
            for _ in 0..frame_count {
                assert!(calibration.push(pose, time).is_none());
                time += 20;
            }
            assert_eq!(calibration.step(), (expected_step, 5));
        }
        assert_eq!(calibration.progress(time), 0.0);

        for pose in [center, up] {
            for _ in 0..20 {
                assert!(calibration.push(pose, time).is_none());
                time += 20;
            }
        }
        assert_eq!(calibration.progress(time), 0.0);
        let almost_center = DQuat::from_rotation_y(-2.5_f64.to_radians());
        for _ in 0..30 {
            assert!(calibration.push(almost_center, time).is_none());
            time += 20;
        }
        let (_, reference) = calibration.push(almost_center, time).unwrap();
        assert!(separation(reference, center) < 1e-6);
    }
}
