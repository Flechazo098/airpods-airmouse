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
    pub time_ms: Option<u64>,
    pub angular_velocity: Option<DVec3>,
    pub sensor: Option<SensorSide>,
    pub command: Option<(u64, RemoteCommand)>,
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

#[derive(Deserialize)]
struct Packet {
    t_ms: Option<u64>,
    quat_rel: Option<[f64; 4]>,
    quaternion: Option<[f64; 4]>,
    euler_deg: Option<Angles>,
    omega_rad_s: Option<[f64; 3]>,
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

pub fn parse(input: Input, bytes: &[u8]) -> Option<Sample> {
    #[cfg(windows)]
    if input == Input::Bluetooth {
        return None;
    }
    if input == Input::Opentrack {
        if bytes.len() != 48 {
            return None;
        }
        let angle = |offset| f64::from_le_bytes(bytes[offset..offset + 8].try_into().unwrap());
        return Some(Sample {
            orientation: Angles {
                yaw: angle(24),
                pitch: angle(32),
                roll: angle(40),
            }
            .orientation()?,
            time_ms: None,
            angular_velocity: None,
            sensor: None,
            command: None,
        });
    }

    if bytes.len() > MAX_PACKET {
        return None;
    }
    let packet: Packet = serde_json::from_slice(bytes).ok()?;
    let coefficients = match input {
        Input::Raw => packet.quaternion,
        _ => packet.quat_rel,
    };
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
    Some(Sample {
        orientation,
        time_ms: packet.t_ms,
        angular_velocity: packet
            .omega_rad_s
            .map(DVec3::from_array)
            .filter(|rate| rate.is_finite() && rate.length_squared() < 900.0),
        sensor: packet.sensor,
        command: packet.action_id.zip(packet.action),
    })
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

    pub fn from_turns(center: DQuat, right_turn: DQuat, up_turn: DQuat) -> Option<Self> {
        let axis = |pose: DQuat| {
            let change = pose * center.conjugate();
            let vector = DVec3::new(change.x, change.y, change.z);
            (vector * change.w.signum()).try_normalize()
        };
        let up = -axis(right_turn)?;
        let pitch_axis = axis(up_turn)?;
        if up.dot(pitch_axis).abs() > 0.4 {
            return None;
        }
        let right = (pitch_axis - up * up.dot(pitch_axis)).try_normalize()?;
        Some(Self {
            forward: up.cross(right),
            right,
            up,
        })
    }
}

pub fn separation(left: DQuat, right: DQuat) -> f64 {
    (2.0 * left.dot(right).abs().min(1.0).acos()).to_degrees()
}

#[derive(Clone, Copy)]
pub struct Direction {
    pub right: f64,
    pub up: f64,
    pub depth: f64,
    pub yaw: f64,
    pub down: f64,
    pub roll: f64,
    pub pitch_axis: DVec3,
}

impl Direction {
    pub fn from_pose(orientation: DQuat, center: DQuat, axes: Axes) -> Option<Self> {
        let change = orientation * center.conjugate();
        let ray = change * axes.forward;
        let depth = ray.dot(axes.forward);
        if depth < 0.2 {
            return None;
        }

        let right = ray.dot(axes.right);
        let up = ray.dot(axes.up);
        let horizon_right = ray.cross(axes.up).try_normalize()?;
        let no_roll_up = horizon_right.cross(ray);
        let actual_up = change * axes.up;
        Some(Self {
            right,
            up,
            depth,
            yaw: right.atan2(depth).to_degrees(),
            down: (-up).atan2(right.hypot(depth)).to_degrees(),
            roll: actual_up
                .dot(horizon_right)
                .atan2(actual_up.dot(no_roll_up))
                .to_degrees(),
            pitch_axis: -horizon_right,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn guided_calibration_accounts_for_the_earbuds_mounting_angle() {
        let mounting = DQuat::from_rotation_x(1.1) * DQuat::from_rotation_y(0.6);
        let heading = DQuat::from_rotation_z(0.7);
        let neutral = heading * mounting;
        let up = heading * DVec3::Z;
        let right = heading * DVec3::NEG_Y;
        let turn = 15.0_f64.to_radians();
        let axes = Axes::from_turns(
            neutral,
            DQuat::from_axis_angle(-up, turn) * neutral,
            DQuat::from_axis_angle(right, turn) * neutral,
        )
        .unwrap();
        assert!((axes.forward - heading * DVec3::X).length() < 1e-9);

        let aim = DQuat::from_axis_angle(-up, turn) * neutral;
        let ray = Direction::from_pose(aim, neutral, axes).unwrap();
        assert!((ray.yaw - 15.0).abs() < 1e-9 && ray.down.abs() < 1e-9);

        let tilt = DQuat::from_axis_angle(axes.forward, turn) * neutral;
        let ray = Direction::from_pose(tilt, neutral, axes).unwrap();
        assert!(ray.right.abs() < 1e-9 && ray.up.abs() < 1e-9);
    }
}
