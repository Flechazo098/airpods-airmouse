use glam::{DQuat, DVec3};
use serde::Deserialize;

const MAX_PACKET: usize = 2048;

#[derive(Clone, Copy, Debug, clap::ValueEnum, PartialEq, Eq)]
pub enum Input {
    Podmotion,
    Raw,
    Opentrack,
    #[cfg(windows)]
    Bluetooth,
}

impl Input {
    pub fn guided(self) -> bool {
        match self {
            Self::Raw => true,
            #[cfg(windows)]
            Self::Bluetooth => true,
            _ => false,
        }
    }

    pub fn port(self) -> u16 {
        match self {
            Self::Podmotion => 4243,
            Self::Raw => 4245,
            Self::Opentrack => 4242,
            #[cfg(windows)]
            Self::Bluetooth => unreachable!("Bluetooth input does not use a port"),
        }
    }
}

#[derive(Clone, Copy)]
pub struct Sample {
    pub orientation: DQuat,
    pub time_us: Option<u64>,
    #[cfg(windows)]
    pub native: Option<NativeMotion>,
    pub linear_activity: Option<f64>,
    pub received_at: Option<std::time::Instant>,
    pub angular_velocity: Option<DVec3>,
    pub sensor: Option<SensorSide>,
    pub command: Option<(u64, RemoteCommand)>,
}

#[cfg(windows)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NativeMotion {
    pub sensor_us: u64,
    pub sequence: u32,
    pub gyro_counts: [i16; 3],
    pub acceleration_counts: [i16; 3],
    pub gravity_counts: [i16; 3],
}

#[cfg(windows)]
impl NativeMotion {
    pub fn linear_activity(self) -> Option<f64> {
        // Use the vector norm so the result is independent of the earbud's axes.
        // The native divisor sets the count scale for this detector, not a claim
        // that the undocumented linear acceleration units are physical g.
        let gravity = DVec3::from_array(self.gravity_counts.map(f64::from)).length();
        (500.0..=1500.0)
            .contains(&gravity)
            .then(|| DVec3::from_array(self.acceleration_counts.map(f64::from)).length() / 1000.0)
    }
}

#[derive(Clone, Copy, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum SensorSide {
    Left,
    Right,
}

#[derive(Clone, Copy, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RemoteCommand {
    LeftClick,
    RightClick,
    GainUp,
    GainDown,
    ToggleScroll,
}

// A sliding ID window accepts mildly reordered UDP commands once each.
#[derive(Default)]
pub struct ActionIds {
    greatest: u64,
    seen: u128,
}

impl ActionIds {
    pub fn accept(&mut self, id: u64) -> bool {
        if id > self.greatest {
            let delta = id - self.greatest;
            self.seen = if delta >= 128 { 0 } else { self.seen << delta };
            self.greatest = id;
        }
        let age = self.greatest - id;
        if age >= 128 || self.seen & (1 << age) != 0 {
            return false;
        }
        self.seen |= 1 << age;
        true
    }
}

#[derive(Deserialize)]
struct Packet {
    t_ms: Option<u64>,
    t_us: Option<u64>,
    quat_rel: Option<[f64; 4]>,
    quaternion: Option<[f64; 4]>,
    euler_deg: Option<Angles>,
    omega_rad_s: Option<[f64; 3]>,
    linear_acceleration_g: Option<[f64; 3]>,
    sensor: Option<SensorSide>,
    action_id: Option<u64>,
    action: Option<RemoteCommand>,
}

#[derive(Deserialize)]
struct Angles {
    yaw: f64,
    pitch: f64,
    roll: f64,
}

impl Angles {
    fn orientation(self) -> Option<DQuat> {
        let radians = [self.yaw, self.pitch, self.roll].map(f64::to_radians);
        if !radians
            .iter()
            .all(|angle| angle.is_finite() && angle.abs() <= 7.0)
        {
            return None;
        }
        let [yaw, pitch, roll] = radians;
        Some(
            DQuat::from_rotation_z(-yaw)
                * DQuat::from_rotation_y(-pitch)
                * DQuat::from_rotation_x(roll),
        )
    }
}

pub enum InputEvent {
    Pose(Sample),
    Action(u64, RemoteCommand),
}

pub fn parse(input: Input, bytes: &[u8]) -> Option<InputEvent> {
    #[cfg(windows)]
    if input == Input::Bluetooth {
        return None;
    }
    if input == Input::Opentrack {
        if bytes.len() != 48 {
            return None;
        }
        let angle = |offset| f64::from_le_bytes(bytes[offset..offset + 8].try_into().unwrap());
        return Some(InputEvent::Pose(Sample {
            orientation: Angles {
                yaw: angle(24),
                pitch: angle(32),
                roll: angle(40),
            }
            .orientation()?,
            time_us: None,
            #[cfg(windows)]
            native: None,
            linear_activity: None,
            received_at: None,
            angular_velocity: None,
            sensor: None,
            command: None,
        }));
    }

    if bytes.len() > MAX_PACKET {
        return None;
    }
    let packet: Packet = serde_json::from_slice(bytes).ok()?;
    let coefficients = match input {
        Input::Raw => packet.quaternion,
        _ => packet.quat_rel,
    };
    let command = packet.action_id.zip(packet.action);
    if input == Input::Raw && coefficients.is_none() {
        return command.map(|(id, action)| InputEvent::Action(id, action));
    }
    let orientation = if let Some(coefficients) = coefficients {
        let q = DQuat::from_array(coefficients);
        if !q.is_finite() || !(0.8..=1.2).contains(&q.length_squared()) {
            return None;
        }
        q.normalize()
    } else if input == Input::Podmotion {
        packet.euler_deg?.orientation()?
    } else {
        return None;
    };
    Some(InputEvent::Pose(Sample {
        orientation,
        time_us: packet.t_us.or_else(|| packet.t_ms?.checked_mul(1000)),
        #[cfg(windows)]
        native: None,
        linear_activity: packet
            .linear_acceleration_g
            .map(DVec3::from_array)
            .map(DVec3::length)
            .filter(|a| (0.0..=12.0).contains(a)),
        received_at: None,
        angular_velocity: packet
            .omega_rad_s
            .map(DVec3::from_array)
            .filter(|rate| rate.is_finite() && rate.length_squared() < 900.0),
        sensor: packet.sensor,
        command,
    }))
}

#[derive(Clone, Copy)]
pub struct Axes {
    pub forward: DVec3,
    pub right: DVec3,
    pub up: DVec3,
}

impl Axes {
    pub const CALIBRATED: Self = Self {
        forward: DVec3::X,
        right: DVec3::NEG_Y,
        up: DVec3::Z,
    };

    pub fn fit([turn_right, turn_left, tilt_up, tilt_down]: [DVec3; 4]) -> Option<Self> {
        // Each opposing pair gets the same weight. Fit both axes jointly using
        // the polar factor of the 3x2 observation matrix (two-vector Wahba fit).
        let up = (turn_left - turn_right).try_normalize()?;
        let right = (tilt_up - tilt_down).try_normalize()?;
        if up.dot(right).abs() > 0.45 {
            return None;
        }
        let sum = (up + right).try_normalize()?;
        let difference = (up - right).try_normalize()?;
        let up = (sum + difference) * std::f64::consts::FRAC_1_SQRT_2;
        let right = (sum - difference) * std::f64::consts::FRAC_1_SQRT_2;
        Some(Self {
            forward: up.cross(right),
            right,
            up,
        })
    }
}

pub fn rotation_vector(mut change: DQuat) -> DVec3 {
    if change.w < 0.0 {
        change = -change;
    }
    let vector = DVec3::new(change.x, change.y, change.z);
    let length = vector.length();
    if length < 1e-12 {
        vector * 2.0
    } else {
        vector * (2.0 * length.atan2(change.w) / length)
    }
}

pub fn separation(left: DQuat, right: DQuat) -> f64 {
    (2.0 * left.dot(right).abs().min(1.0).acos()).to_degrees()
}

#[derive(Clone, Copy)]
pub struct Direction {
    pub yaw: f64,
    pub down: f64,
}

impl Direction {
    pub fn from_pose(orientation: DQuat, center: DQuat, axes: Axes) -> Option<Self> {
        let change = orientation * center.conjugate();
        let ray = change * axes.forward;
        let depth = ray.dot(axes.forward);
        if depth <= 1e-6 {
            return None;
        }

        let right = ray.dot(axes.right);
        let up = ray.dot(axes.up);
        Some(Self {
            yaw: right.atan2(depth).to_degrees(),
            down: (-up).atan2(right.hypot(depth)).to_degrees(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn raw_packets_accept_microsecond_frames_and_action_only_datagrams() {
        let packet = br#"{"t_us":25001,"t_ms":25,"quaternion":[0,0,0,1]}"#;
        assert!(
            matches!(parse(Input::Raw, packet), Some(InputEvent::Pose(sample))
            if sample.time_us == Some(25_001))
        );
        let legacy = br#"{"t_ms":25,"quaternion":[0,0,0,1],"action_id":12,"action":"left_click"}"#;
        assert!(
            matches!(parse(Input::Raw, legacy), Some(InputEvent::Pose(sample))
            if sample.time_us == Some(25_000) && matches!(sample.command, Some((12, RemoteCommand::LeftClick))))
        );
        let click = br#"{"action_id":21,"action":"right_click"}"#;
        assert!(matches!(
            parse(Input::Raw, click),
            Some(InputEvent::Action(21, RemoteCommand::RightClick))
        ));
        let mut ids = ActionIds::default();
        assert!(ids.accept(21));
        assert!(ids.accept(20));
        assert!(!ids.accept(21));
        assert!(ids.accept(300));
        assert!(!ids.accept(20));
    }

    #[test]
    fn opposing_calibration_moves_cancel_shared_cross_axis_tilt() {
        let pitch = DVec3::NEG_Y;
        let yaw = DVec3::Z;
        let axes = Axes::fit([
            (-yaw + 0.25 * pitch).normalize(),
            (yaw + 0.25 * pitch).normalize(),
            (pitch + 0.12 * yaw).normalize(),
            (-pitch + 0.12 * yaw).normalize(),
        ])
        .unwrap();
        assert!(axes.up.distance(yaw) < 1e-9);
        assert!(axes.right.distance(pitch) < 1e-9);
    }

    #[test]
    fn guided_calibration_accounts_for_the_earbuds_mounting_angle() {
        let mounting = DQuat::from_rotation_x(1.1) * DQuat::from_rotation_y(0.6);
        let heading = DQuat::from_rotation_z(0.7);
        let neutral = heading * mounting;
        let up = heading * DVec3::Z;
        let right = heading * DVec3::NEG_Y;
        let turn = 15.0_f64.to_radians();
        let axes = Axes::fit([-up, up, right, -right]).unwrap();
        assert!((axes.forward - heading * DVec3::X).length() < 1e-9);

        let aim = DQuat::from_axis_angle(-up, turn) * neutral;
        let ray = Direction::from_pose(aim, neutral, axes).unwrap();
        assert!((ray.yaw - 15.0).abs() < 1e-9 && ray.down.abs() < 1e-9);

        let tilt = DQuat::from_axis_angle(axes.forward, turn) * neutral;
        let ray = Direction::from_pose(tilt, neutral, axes).unwrap();
        assert!(ray.yaw.abs() < 1e-9 && ray.down.abs() < 1e-9);
    }
}
