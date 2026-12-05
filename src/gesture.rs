use std::collections::VecDeque;

use crate::pose::Direction;

#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct Point {
    pub x: i32,
    pub y: i32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    Move(Point),
    Hold(Point),
    Click(Point),
}

#[derive(Clone, Copy)]
struct Observation {
    time_ms: u64,
    down: f64,
    yaw: f64,
    roll: f64,
    point: Point,
}

struct Nod {
    anchor: Observation,
    peak: f64,
    returned: bool,
}

pub struct Gesture {
    history: VecDeque<Observation>,
    nod: Option<Nod>,
    blocked_until: u64,
    previous: Option<Observation>,
    pitch_rate: f64,
}

impl Gesture {
    pub fn new() -> Self {
        Self {
            history: VecDeque::with_capacity(24),
            nod: None,
            blocked_until: 0,
            previous: None,
            pitch_rate: 0.0,
        }
    }

    pub fn reset(&mut self, now: u64) {
        self.history.clear();
        self.nod = None;
        self.blocked_until = now + 240;
        self.previous = None;
        self.pitch_rate = 0.0;
    }

    pub fn update(
        &mut self,
        direction: Direction,
        gyro_pitch: Option<f64>,
        point: Point,
        time_ms: u64,
    ) -> Action {
        let observation = Observation {
            time_ms,
            down: direction.down,
            yaw: direction.yaw,
            roll: direction.roll,
            point,
        };
        let pose_rate = self.previous.map(|old| {
            let dt = time_ms.saturating_sub(old.time_ms).max(1) as f64 / 1000.0;
            (observation.down - old.down) / dt
        });
        self.previous = Some(observation);
        // Fall back to the attitude derivative if the gyro is unavailable or
        // disagrees strongly with the observed change in the pointing angle.
        if let Some(pose_rate) = pose_rate {
            let rate = gyro_pitch
                .filter(|gyro| (gyro - pose_rate).abs() < 45.0)
                .map_or(pose_rate, |gyro| 0.65 * gyro + 0.35 * pose_rate);
            self.pitch_rate += 0.62 * (rate - self.pitch_rate);
        }
        while self
            .history
            .front()
            .is_some_and(|old| time_ms - old.time_ms > 110)
        {
            self.history.pop_front();
        }

        if let Some(nod) = self.nod.as_mut() {
            let down = observation.down - nod.anchor.down;
            let age = time_ms - nod.anchor.time_ms;
            let side_motion = (observation.yaw - nod.anchor.yaw).abs() > 7.0
                || (observation.roll - nod.anchor.roll).abs() > 8.0;
            nod.peak = nod.peak.max(down);
            nod.returned |= nod.peak - down >= 1.0 && self.pitch_rate <= -16.0;
            if age > 570 || side_motion || nod.peak > 20.0 {
                self.reset(time_ms);
                return Action::Move(point);
            }
            if down < 2.3 && age >= 110 {
                let anchor = nod.anchor.point;
                let clicked = nod.peak >= 5.0 && nod.returned && down > -4.0;
                self.reset(time_ms);
                return if clicked {
                    Action::Click(anchor)
                } else {
                    Action::Move(point)
                };
            }
            return Action::Hold(nod.anchor.point);
        }

        let anchor = (time_ms >= self.blocked_until && self.pitch_rate >= 34.0)
            .then(|| {
                self.history.iter().copied().find(|anchor| {
                    let elapsed = time_ms - anchor.time_ms;
                    let down = observation.down - anchor.down;
                    elapsed >= 35
                        && down >= 1.8
                        && down * 1000.0 / elapsed as f64 >= 31.0
                        && (observation.yaw - anchor.yaw).abs() <= 3.5
                        && (observation.roll - anchor.roll).abs() <= 5.0
                })
            })
            .flatten();
        if let Some(anchor) = anchor {
            self.nod = Some(Nod {
                anchor,
                peak: observation.down - anchor.down,
                returned: false,
            });
            return Action::Hold(anchor.point);
        }

        self.history.push_back(observation);
        Action::Move(point)
    }
}
