use std::{
    io::{BufRead, BufReader, Read},
    net::UdpSocket,
    process::{Command, Stdio},
};

use glam::DQuat;
use serde_json::json;

#[test]
fn nod_clicks_once_while_slow_pitch_and_sideways_motion_only_move() {
    let port = UdpSocket::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap()
        .port();
    let mut app = Command::new(env!("CARGO_BIN_EXE_airpods-airmouse"))
        .args(["--port", &port.to_string(), "--seconds", "2"])
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let mut log = BufReader::new(app.stdout.take().unwrap());
    let mut content = String::new();
    log.read_line(&mut content).unwrap();
    assert!(content.contains(&port.to_string()));

    let sender = UdpSocket::bind("127.0.0.1:0").unwrap();
    sender.connect(("127.0.0.1", port)).unwrap();
    let mut timestamp = 0;
    let mut pose = |yaw: f64, down: f64| {
        let orientation =
            DQuat::from_rotation_z(-yaw.to_radians()) * DQuat::from_rotation_y(down.to_radians());
        let packet = json!({"t_ms": timestamp, "quat_rel": orientation.to_array()});
        sender.send(&serde_json::to_vec(&packet).unwrap()).unwrap();
        timestamp += 20;
    };

    for _ in 0..45 {
        pose(0.0, 0.0);
    }
    for down in 0..=55 {
        pose(0.0, down as f64 * 0.2);
    }
    for down in (0..=55).rev() {
        pose(0.0, down as f64 * 0.2);
    }
    for _ in 0..20 {
        pose(0.0, 0.0);
    }

    for down in [2., 4., 6., 9., 11., 10., 8., 6., 4., 2., 0.] {
        pose(0.0, down);
    }
    for _ in 0..30 {
        pose(0.0, 0.0);
    }
    for (i, down) in [2., 4., 6., 9., 11., 10., 8., 6., 4., 2., 0.]
        .into_iter()
        .enumerate()
    {
        pose(i as f64 * 2.0, down);
    }

    for _ in 0..25 {
        pose(20.0, 0.0);
    }
    for down in [2.0, 4.0, 6.0, 9.0, 11.0] {
        pose(20.0, down);
    }
    timestamp += 230;
    let pose_after_gap = DQuat::from_rotation_z(-20.0_f64.to_radians());
    let resumed = json!({"t_ms": timestamp, "quat_rel": pose_after_gap.to_array()});
    sender.send(&serde_json::to_vec(&resumed).unwrap()).unwrap();

    log.read_to_string(&mut content).unwrap();
    assert!(app.wait().unwrap().success(), "{content}");
    let clicked_y: i32 = content
        .lines()
        .find_map(|line| line.strip_prefix("Nod click at (960,"))
        .and_then(|line| line.strip_suffix(')'))
        .and_then(|number| number.parse().ok())
        .unwrap_or_else(|| panic!("{content}"));
    // The stationary deadband can retain up to about 8 pixels at this gain.
    assert!((clicked_y - 540).abs() <= 8, "{content}");
    assert!(content.contains("clicks=1 invalid=0"), "{content}");
}
