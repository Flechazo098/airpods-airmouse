use crate::pose::{Axes, rotation_vector, separation};
use glam::{DQuat, DVec3, DVec4};

const HOLD_MS: u64 = 600;
const STABLE_DEGREES: f64 = 2.5;
const RETURN_DEGREES: f64 = 7.0;
const FINAL_RETURN_DEGREES: f64 = 4.0;
const TOTAL: u8 = 9;

pub struct Calibration {
    step: u8,
    guided: bool,
    hold: Option<Hold>,
    initial: DQuat,
    center: DQuat,
    turns: [DVec3; 4],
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
            step: 1,
            guided,
            hold: None,
            initial: DQuat::IDENTITY,
            center: DQuat::IDENTITY,
            turns: [DVec3::ZERO; 4],
            axes: None,
        }
    }

    pub fn recenter(&mut self) {
        self.step = 1;
        self.reset_hold();
    }

    pub fn reset_hold(&mut self) {
        self.hold = None;
    }

    pub fn prompt(&self) -> &'static str {
        match self.step {
            2 => "向右转头约 15–20 度，保持水平并停住。",
            4 => "向左转头约 15–20 度，保持水平并停住。",
            6 => "抬头约 15–20 度，保持左右朝向并停住。",
            8 => "低头约 15–20 度，保持左右朝向并停住。",
            1 => "看屏幕中心，保持头部稳定。",
            _ => "回到屏幕中心，停住。",
        }
    }

    pub fn step(&self) -> (u8, u8) {
        if !self.guided || self.axes.is_some() {
            (1, 1)
        } else {
            (self.step, TOTAL)
        }
    }

    pub fn neutral_error(&self, pose: DQuat) -> Option<f64> {
        (self.step != 1).then(|| separation(self.initial, pose))
    }

    pub fn progress(&self, time_ms: u64) -> f64 {
        self.hold.as_ref().map_or(0.0, |hold| {
            (time_ms.saturating_sub(hold.start_ms) as f64 / self.hold_duration() as f64).min(1.0)
        })
    }

    fn hold_duration(&self) -> u64 {
        if self.step == 1 && self.guided {
            1_100
        } else {
            HOLD_MS
        }
    }

    fn accepts(&self, pose: DQuat) -> bool {
        if self.step == 1 {
            return true;
        }
        if self.step % 2 == 1 {
            let limit = if self.step == TOTAL {
                FINAL_RETURN_DEGREES
            } else {
                RETURN_DEGREES
            };
            return separation(self.initial, pose) <= limit;
        }
        let turn = rotation_vector(pose * self.center.conjugate());
        let axis = turn.normalize_or_zero();
        let degrees = turn.length().to_degrees();
        match self.step {
            2 => (10.0..=42.0).contains(&degrees) && axis.z.abs() >= 0.55,
            4 => (10.0..=42.0).contains(&degrees) && axis.dot(self.turns[0]) <= -0.78,
            6 | 8 => {
                let up = (self.turns[1] - self.turns[0]).normalize();
                (9.0..=42.0).contains(&degrees)
                    && axis.dot(up).abs() <= 0.48
                    && (self.step == 6 || axis.dot(self.turns[2]) <= -0.78)
            }
            _ => false,
        }
    }

    pub fn push(&mut self, pose: DQuat, time_ms: u64) -> Option<(Axes, DQuat)> {
        if !self.accepts(pose) {
            self.reset_hold();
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
        self.reset_hold();
        match self.step {
            1 => {
                if self.axes.is_some() || !self.guided {
                    return Some((self.axes.unwrap_or(Axes::CALIBRATED), mean));
                }
                self.initial = mean;
                self.center = mean;
            }
            2 | 4 | 6 | 8 => {
                self.turns[(self.step / 2 - 1) as usize] =
                    rotation_vector(mean * self.center.conjugate()).normalize();
            }
            TOTAL => {
                let axes = Axes::fit(self.turns);
                self.axes = axes;
                if let Some(axes) = axes {
                    return Some((axes, self.initial));
                }
                self.step = 1;
                return None;
            }
            _ => self.center = mean,
        }
        self.step += 1;
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bilateral_calibration_requires_the_opposite_moves_and_final_center() {
        let mut calibration = Calibration::new(true);
        let neutral = DQuat::from_rotation_x(1.1);
        let pose =
            |axis: DVec3, angle: f64| DQuat::from_axis_angle(axis, angle.to_radians()) * neutral;
        let right = pose(DVec3::NEG_Z, 17.0);
        let left = pose(DVec3::Z, 19.0);
        let up = pose(DVec3::NEG_Y, 15.0);
        let down = pose(DVec3::Y, 16.0);
        let mut time = 0;
        for (input, count, step) in [
            (neutral, 60, 2),
            (right, 35, 3),
            (neutral, 35, 4),
            (right, 80, 4),
            (left, 35, 5),
            (neutral, 35, 6),
            (up, 35, 7),
            (neutral, 35, 8),
            (up, 80, 8),
            (down, 35, 9),
            (down, 130, 9),
        ] {
            for _ in 0..count {
                assert!(calibration.push(input, time).is_none());
                time += 20;
            }
            assert_eq!(calibration.step(), (step, TOTAL));
        }
        let mut result = None;
        let almost_center = pose(DVec3::Y, 2.5);
        for _ in 0..31 {
            result = calibration.push(almost_center, time);
            time += 20;
        }
        let (axes, origin) = result.unwrap();
        assert!(separation(neutral, origin) < 1e-5);
        assert!(axes.forward.distance(DVec3::X) < 1e-9);
    }
}
