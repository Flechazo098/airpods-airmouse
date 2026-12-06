use std::{
    io::{BufRead, BufReader, Read},
    net::UdpSocket,
    process::{Command, Stdio},
};

use glam::DQuat;
use serde_json::json;

#[test]
fn head_motion_never_clicks_and_explicit_actions_survive_pose_coalescing() {
    let port = UdpSocket::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap()
        .port();
    let mut app = Command::new(env!("CARGO_BIN_EXE_airpods-airmouse"))
        .args(["--port", &port.to_string(), "--seconds", "2", "--trace"])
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
        std::thread::sleep(std::time::Duration::from_millis(4));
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

    for _ in 0..17 {
        pose(20.0, 0.0);
    }
    let orientation = DQuat::from_rotation_z(-20.0_f64.to_radians());
    // Repeated action IDs preserve one click even if the carrying pose is replaced.
    for offset in [0, 20, 40] {
        let packet = json!({"t_ms": timestamp + offset, "quat_rel": orientation.to_array(),
            "action_id": 17, "action": "left_click"});
        sender.send(&serde_json::to_vec(&packet).unwrap()).unwrap();
    }

    log.read_to_string(&mut content).unwrap();
    assert!(app.wait().unwrap().success(), "{content}");
    assert!(!content.contains("Nod click"), "{content}");
    assert_eq!(
        content.matches("Explicit Left click.").count(),
        1,
        "{content}"
    );
    assert!(content.contains("clicks=1 invalid=0"), "{content}");
}
