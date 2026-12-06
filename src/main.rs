mod calibration;
mod hotkeys;
mod pointer;
mod pose;
#[cfg(windows)]
mod windows_bluetooth;

use std::{
    collections::VecDeque,
    io::ErrorKind,
    net::{IpAddr, Ipv4Addr, UdpSocket},
    time::{Duration, Instant},
};

use anyhow::{Context, Result, ensure};
use clap::Parser;
use enigo::{Axis, Button, Coordinate, Direction as ButtonDirection, Enigo, Mouse, Settings};
use glam::DVec2;
use hmac::{Hmac, Mac};
use sha2::Sha256;

use calibration::Calibration;
use hotkeys::{Command, Hotkeys};
use pointer::{OutputTimer, Point, Pointer, Screen, ScrollMode, StemGuard, StemMotion};
use pose::{Direction, Input, InputEvent, RemoteCommand, separation};

const RESET_AFTER_GAP_MS: u64 = 170;
const AUTH_TAG_LEN: usize = 32;
type PoseMac = Hmac<Sha256>;

#[derive(Parser)]
#[command(version, about = "Use AirPods head motion as a mouse", long_about = None)]
struct Args {
    #[arg(long, value_enum, default_value_t = Input::Podmotion)]
    input: Input,
    #[arg(long, value_parser = clap::value_parser!(u16).range(1..))]
    port: Option<u16>,
    /// Local bind address. A non-loopback or wildcard address requires a network key.
    #[arg(long, default_value_t = IpAddr::V4(Ipv4Addr::LOCALHOST))]
    listen: IpAddr,
    /// Bluetooth Classic address. Omit to select a single paired AirPods device by name.
    #[cfg(windows)]
    #[arg(long, value_parser = windows_bluetooth::parse_address)]
    bluetooth_address: Option<u64>,
    /// Use native AirPods stem presses for mouse buttons and swipes for sensitivity.
    #[cfg(windows)]
    #[arg(long)]
    stem_clicks: bool,
    /// Enable OS mouse events. Without this flag the program only reports results.
    #[arg(long)]
    control: bool,
    #[arg(long, requires = "height", value_parser = clap::value_parser!(i32).range(2..))]
    width: Option<i32>,
    #[arg(long, requires = "width", value_parser = clap::value_parser!(i32).range(2..))]
    height: Option<i32>,
    /// Yaw in degrees needed to aim at either horizontal edge from the center.
    #[arg(long, default_value_t = 20.0)]
    horizontal: f64,
    /// Pitch in degrees needed to aim at either vertical edge from the center.
    #[arg(long, default_value_t = 13.0)]
    vertical: f64,
    /// Visible panel width and height and head-to-panel distance, in centimeters.
    /// Example: --screen-cm 60.0,33.8,70.0
    #[arg(long, value_parser = parse_geometry, conflicts_with_all = ["horizontal", "vertical"])]
    screen_cm: Option<DVec2>,
    #[arg(long, value_parser = clap::value_parser!(u64).range(1..))]
    seconds: Option<u64>,
    /// Periodically log pose, movement and click counts.
    #[arg(long)]
    trace: bool,
    /// Emit live calibration state and accept commands over stdin for the desktop UI.
    #[cfg(windows)]
    #[arg(long, requires = "control")]
    ui: bool,
}

#[derive(Default)]
struct Stats {
    poses: u64,
    moves: u64,
    clicks: u64,
    dropped: u64,
    scroll_steps: u64,
    #[cfg(windows)]
    direct_skipped_frames: u64,
}

enum SampleSource {
    Udp {
        socket: UdpSocket,
        auth: Option<Box<PoseMac>>,
        pending: VecDeque<(u64, RemoteCommand)>,
        latest: Option<pose::Sample>,
    },
    #[cfg(windows)]
    Bluetooth(windows_bluetooth::BluetoothInput),
}

impl SampleSource {
    fn open(args: &Args) -> Result<Self> {
        #[cfg(windows)]
        {
            if args.input == Input::Bluetooth {
                ensure!(
                    args.port.is_none() && args.listen.is_loopback(),
                    "Windows Bluetooth input does not use a UDP listener"
                );
                println!("Opening Windows Bluetooth input.");
                return Ok(Self::Bluetooth(windows_bluetooth::BluetoothInput::open(
                    args.bluetooth_address.unwrap_or(0),
                    args.stem_clicks,
                    args.trace,
                )?));
            }
            ensure!(
                args.bluetooth_address.is_none() && !args.stem_clicks,
                "--bluetooth-address and --stem-clicks require --input bluetooth"
            );
        }
        let auth = if args.listen.is_loopback() {
            None
        } else {
            ensure!(
                args.input == Input::Raw,
                "Network listening requires --input raw."
            );
            let key = std::env::var("AIRPODS_AIRMOUSE_KEY")
                .context("Set AIRPODS_AIRMOUSE_KEY to the same key as on the iPhone.")?;
            ensure!(
                key.len() >= 16 && key.bytes().all(|byte| byte.is_ascii_graphic()),
                "AIRPODS_AIRMOUSE_KEY must contain at least 16 printable non-space ASCII characters."
            );
            Some(Box::new(
                PoseMac::new_from_slice(key.as_bytes()).expect("HMAC supports keys of any length"),
            ))
        };
        let port = args.port.unwrap_or_else(|| args.input.port());
        let socket =
            UdpSocket::bind((args.listen, port)).context("Could not bind the pose port")?;
        socket.set_nonblocking(true)?;
        println!("Listening on {}.", socket.local_addr()?);
        Ok(Self::Udp {
            socket,
            auth,
            pending: VecDeque::with_capacity(32),
            latest: None,
        })
    }

    fn receive(
        &mut self,
        input: Input,
        buffer: &mut [u8],
        dropped: &mut u64,
    ) -> Result<Option<InputEvent>> {
        let (socket, auth, pending, latest) = match self {
            Self::Udp {
                socket,
                auth,
                pending,
                latest,
            } => (socket, auth, pending, latest),
            #[cfg(windows)]
            Self::Bluetooth(input) => return input.try_receive(),
        };
        if let Some((id, action)) = pending.pop_front() {
            return Ok(Some(InputEvent::Action(id, action)));
        }
        for _ in 0..32 {
            let length = match socket.recv(buffer) {
                Ok(length) => length,
                Err(error)
                    if matches!(error.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) =>
                {
                    break;
                }
                Err(error) => return Err(error).context("Receiving pose data failed"),
            };
            let payload = &buffer[..length];
            let authenticated = match auth {
                Some(auth) if payload.len() > AUTH_TAG_LEN => {
                    let (tag, data) = payload.split_at(AUTH_TAG_LEN);
                    let mut verifier = (**auth).clone();
                    verifier.update(data);
                    verifier.verify_slice(tag).ok().map(|()| data)
                }
                Some(_) => None,
                None => Some(payload),
            };
            let action = match authenticated.and_then(|data| pose::parse(input, data)) {
                Some(InputEvent::Pose(mut sample)) => {
                    let action = sample.command.take();
                    if latest.is_none_or(|previous| match (previous.time_us, sample.time_us) {
                        (Some(a), Some(b)) => b > a,
                        _ => true,
                    }) {
                        latest.replace(sample);
                    }
                    action
                }
                Some(InputEvent::Action(id, action)) => Some((id, action)),
                None => {
                    *dropped += 1;
                    None
                }
            };
            if let Some(action) = action {
                pending.push_back(action);
            }
        }
        if let Some((id, action)) = pending.pop_front() {
            return Ok(Some(InputEvent::Action(id, action)));
        }
        Ok(latest.take().map(InputEvent::Pose))
    }
}

fn parse_geometry(input: &str) -> Result<DVec2, String> {
    let parsed = input
        .split(',')
        .map(str::parse::<f64>)
        .collect::<Result<Vec<_>, _>>();
    let Ok(values) = parsed else {
        return Err("Expected width,height,distance in cm".into());
    };
    let [width, height, distance] = values.as_slice() else {
        return Err("Expected width,height,distance in cm".into());
    };
    if values
        .iter()
        .any(|&value| !value.is_finite() || !(1.0..=2_000.0).contains(&value))
    {
        return Err("Screen measurements must each be 1–2000 cm".into());
    }
    Ok(DVec2::new(*width, *height) / (2.0 * distance))
}

// The minimum observed arrival offset aligns a remote monotonic clock to ours.
// The residual estimates variable transport time; fixed one-way delay is unknown.
#[derive(Default)]
struct SampleClock {
    minima: VecDeque<(u64, i128)>,
}

impl SampleClock {
    fn age(&mut self, measured_us: Option<u64>, host_us: u64, reset: bool) -> Duration {
        if reset {
            self.minima.clear();
        }
        let Some(measured_us) = measured_us else {
            return Duration::ZERO;
        };
        // A moving minimum follows slow clock drift and changes in the network path.
        const WINDOW_US: u64 = 5_000_000;
        let offset = i128::from(host_us) - i128::from(measured_us);
        while self
            .minima
            .front()
            .is_some_and(|&(at, _)| host_us.saturating_sub(at) > WINDOW_US)
        {
            self.minima.pop_front();
        }
        while self
            .minima
            .back()
            .is_some_and(|&(_, value)| value >= offset)
        {
            self.minima.pop_back();
        }
        self.minima.push_back((host_us, offset));
        let minimum = self.minima.front().unwrap().1;
        Duration::from_micros((offset - minimum).min(100_000) as u64)
    }
}

fn main() -> Result<()> {
    let args = Args::parse();
    ensure!(
        (5.0..=55.0).contains(&args.horizontal) && (5.0..=55.0).contains(&args.vertical),
        "Screen edge angles must be between 5 and 55 degrees."
    );

    let mut source = SampleSource::open(&args)?;
    let guided = args.input.guided();

    let mut mouse = if args.control {
        Some(Enigo::new(&Settings::default()).context("Could not initialize desktop mouse input")?)
    } else {
        None
    };
    let (width, height) = match (args.width.zip(args.height), &mouse) {
        (Some(size), _) => size,
        (None, Some(mouse)) => mouse
            .main_display()
            .context("Could not get primary screen size")?,
        (None, None) => (1920, 1080),
    };
    ensure!(width > 1 && height > 1, "Invalid primary screen size.");

    let mut hotkeys = args
        .control
        .then(Hotkeys::new)
        .transpose()
        .context("Could not register hotkeys")?;
    #[cfg(windows)]
    let ui_commands = args.ui.then(hotkeys::console_commands).transpose()?;
    #[cfg(windows)]
    let mut previous_ui = (0, 0.0);
    let mut pointer = Pointer::new(Screen {
        width,
        height,
        edge_slopes: args.screen_cm.unwrap_or_else(|| {
            DVec2::new(
                args.horizontal.to_radians().tan(),
                args.vertical.to_radians().tan(),
            )
        }),
    });
    let mut calibration = Calibration::new(guided);
    let mut reference = None;
    let mut calibration_prompt = calibration.prompt();
    let mut active = !args.control;
    let start = Instant::now();
    let mut last_sample: Option<(u64, u64)> = None;
    let mut last_position = None;
    let mut sample_clock = SampleClock::default();
    let mut previous_pose = None;
    let mut last_sensor = None;
    let mut last_stem_time: Option<u64> = None;
    let mut action_ids = pose::ActionIds::default();
    let mut scroll = ScrollMode::default();
    let mut stem_guard = StemGuard::default();
    let timer = OutputTimer::new();
    let mut scroll_resume_pending = false;
    let mut stats = Stats::default();
    let mut buffer = [0; 4096];
    let mut next_trace = 0;
    #[cfg(windows)]
    let mut last_sequence = None;

    println!("Screen {width} 脳 {height}.");
    if args.control && cfg!(windows) {
        println!(
            "Paused. Ctrl+Alt+F7 toggles scroll, F8 toggles control, F9 recenters, F10 quits."
        );
    } else if args.control {
        println!("Paused. Type p then Enter to toggle, s to scroll, r to recenter, q to quit.");
    } else {
        println!("Dry run. OS mouse input is disabled.");
    }
    println!("{}", calibration.prompt());

    loop {
        let host_ms = start.elapsed().as_millis() as u64;
        if args
            .seconds
            .is_some_and(|seconds| host_ms / 1000 >= seconds)
        {
            break;
        }

        #[cfg(windows)]
        if args.ui && host_ms.saturating_sub(previous_ui.0) >= 100 {
            let connected = last_sample.is_some_and(|(last, _)| host_ms.saturating_sub(last) < 750);
            let (step, total) = calibration.step();
            let progress = if connected {
                last_sample.map_or(0.0, |(_, time)| calibration.progress(time / 1000))
            } else {
                0.0
            };
            let hz = if connected {
                let elapsed = (host_ms - previous_ui.0) as f64;
                let instant = (stats.poses as f64 - previous_ui.1) * 1000.0 / elapsed;
                instant.round()
            } else {
                0.0
            };
            previous_ui = (host_ms, stats.poses as f64);
            println!(
                "@ui {}",
                serde_json::json!({
                    "connected": connected, "step": step, "total": total, "ready": reference.is_some(),
                    "progress": progress, "hz": hz, "active": active && reference.is_some() && connected,
                    "armed": active, "prompt": calibration.prompt(), "gain": pointer.gain(),
                })
            );
        }

        loop {
            #[cfg(windows)]
            let from_ui = ui_commands.as_ref().and_then(|queue| queue.try_recv().ok());
            #[cfg(not(windows))]
            let from_ui = None;
            let Some(command) = from_ui.or_else(|| hotkeys.as_mut().and_then(Hotkeys::next)) else {
                break;
            };
            match command {
                Command::Toggle => {
                    active = !active;
                    println!(
                        "{}",
                        if active {
                            "Mouse enabled."
                        } else {
                            "Mouse paused."
                        }
                    );
                }
                Command::Recenter | Command::Recalibrate => {
                    active = false;
                    reference = None;
                    if matches!(command, Command::Recalibrate) {
                        calibration = Calibration::new(guided);
                    } else {
                        calibration.recenter();
                    }
                    pointer.recenter_gain();
                    calibration_prompt = "";
                    scroll.enabled = false;
                    scroll_resume_pending = false;
                }
                Command::Quit => {
                    print_stats(&stats);
                    return Ok(());
                }
                Command::ToggleScroll => {
                    if active && reference.is_some() {
                        scroll.enabled = !scroll.enabled;
                        scroll_resume_pending = !scroll.enabled;
                        println!("Head scroll {}.", if scroll.enabled { "on" } else { "off" });
                    }
                }
            }
            last_sample = None;
            last_stem_time = None;
            previous_pose = None;
            if scroll.enabled {
                scroll.reset();
            }
            stem_guard.clear();
        }

        let event = source.receive(args.input, &mut buffer, &mut stats.dropped)?;
        let now = Instant::now();
        let host_us = now.duration_since(start).as_micros() as u64;
        let host_ms = host_us / 1000;
        let (sample, command) = match event {
            Some(InputEvent::Pose(sample)) => (Some(sample), sample.command),
            Some(InputEvent::Action(id, action)) => (None, Some((id, action))),
            None => {
                timer.sleep(Duration::from_millis(2));
                continue;
            }
        };
        if let Some((_, command)) = command.filter(|(id, _)| action_ids.accept(*id)) {
            if reference.is_some()
                && last_sample
                    .is_some_and(|(last, _)| host_ms.saturating_sub(last) <= RESET_AFTER_GAP_MS)
            {
                match command {
                    RemoteCommand::GainUp | RemoteCommand::GainDown => {
                        let step = if matches!(command, RemoteCommand::GainUp) {
                            1
                        } else {
                            -1
                        };
                        println!("Pointer gain {:.2}x.", pointer.adjust_gain(step));
                        if active {
                            let anchor = stem_guard.on_action(host_ms, last_position);
                            if let Some(point) = anchor.filter(|_| !scroll.enabled) {
                                emit_move(&mut mouse, point, &mut last_position, &mut stats)?;
                            }
                        }
                    }
                    RemoteCommand::ToggleScroll if active => {
                        scroll.enabled = !scroll.enabled;
                        scroll_resume_pending = !scroll.enabled;
                        if scroll.enabled {
                            scroll.reset();
                        }
                        pointer.reset();
                        stem_guard.clear();
                        println!("Head scroll {}.", if scroll.enabled { "on" } else { "off" });
                    }
                    RemoteCommand::LeftClick | RemoteCommand::RightClick
                        if active && !scroll.enabled =>
                    {
                        let button = if matches!(command, RemoteCommand::LeftClick) {
                            Button::Left
                        } else {
                            Button::Right
                        };
                        if let Some(point) = stem_guard.on_action(host_ms, last_position) {
                            emit_move(&mut mouse, point, &mut last_position, &mut stats)?;
                        }
                        if let Some(mouse) = mouse.as_mut() {
                            mouse
                                .button(button, ButtonDirection::Click)
                                .context("Explicit click failed")?;
                        }
                        stats.clicks += 1;
                        if args.trace {
                            println!("Explicit {button:?} click.");
                        }
                    }
                    _ => {}
                }
            }
        }
        let Some(sample) = sample else { continue };
        let time_us = sample.time_us.unwrap_or(host_us);
        let time_ms = time_us / 1000;
        let mut reset = last_sample.is_none();
        if let Some((last_host, last_time)) = last_sample {
            reset = host_ms.saturating_sub(last_host) > RESET_AFTER_GAP_MS
                || time_us.saturating_sub(last_time) > RESET_AFTER_GAP_MS * 1000
                || last_time.saturating_sub(time_us) > 600_000;
            if time_us <= last_time && !reset {
                continue;
            }
        }
        last_sample = Some((host_ms, time_us));
        let transport_us = sample.received_at.map_or(host_us, |at| {
            at.saturating_duration_since(start).as_micros() as u64
        });
        let age = sample_clock.age(sample.time_us, transport_us, reset)
            + Duration::from_micros(host_us.saturating_sub(transport_us));
        #[cfg(windows)]
        {
            let sequence = sample.native.map(|frame| frame.sequence);
            if let (Some(current), Some(previous)) = (sequence, last_sequence.filter(|_| !reset)) {
                let delta = current.wrapping_sub(previous);
                if (4..=256).contains(&delta) && delta % 4 == 0 {
                    stats.direct_skipped_frames += u64::from(delta / 4 - 1);
                }
            }
            last_sequence = sequence;
        }
        stats.poses += 1;

        if let Some(sensor) = sample.sensor {
            if last_sensor.is_some_and(|last| sensor != last) {
                pointer.reset();
                scroll.reset();
                stem_guard.clear();
                scroll_resume_pending = false;
                let jump =
                    previous_pose.is_some_and(|pose| separation(pose, sample.orientation) > 5.0);
                if jump || reference.is_none() {
                    reference = None;
                    pointer.recenter_gain();
                    calibration = Calibration::new(guided);
                    calibration_prompt = calibration.prompt();
                    println!("Sensor changed. {}", calibration.prompt());
                }
            }
            last_sensor = Some(sensor);
        }
        if reset {
            previous_pose = None;
            pointer.reset();
            calibration.reset_hold();
            if scroll.enabled {
                scroll.reset();
            }
            stem_guard.clear();
        }

        let abrupt = previous_pose.is_some_and(|pose| separation(pose, sample.orientation) > 42.0);
        previous_pose = Some(sample.orientation);
        if abrupt {
            pointer.reset();
            calibration.reset_hold();
            stem_guard.clear();
            continue;
        }

        if args.trace && host_ms >= next_trace {
            println!(
                "Samples={} moves={} clicks={} sample_age_us={} calibration_center_error={:.1} gyro_valid={} acceleration_activity={:?} learned_stops={:?}",
                stats.poses,
                stats.moves,
                stats.clicks,
                age.as_micros(),
                calibration.neutral_error(sample.orientation).unwrap_or(0.0),
                sample.angular_velocity.is_some(),
                sample.linear_activity,
                pointer.learned_stops()
            );
            #[cfg(windows)]
            if let Some(frame) = sample.native {
                println!(
                    "Native sensor_us={} sequence={} gyro_counts={:?} acceleration_counts={:?} gravity_counts={:?} direct_skipped_frames={}",
                    frame.sensor_us,
                    frame.sequence,
                    frame.gyro_counts,
                    frame.acceleration_counts,
                    frame.gravity_counts,
                    stats.direct_skipped_frames
                );
            }
            next_trace = host_ms + 1000;
        }

        if reference.is_none() {
            reference = calibration.push(sample.orientation, time_ms);
            if reference.is_some() {
                println!("Calibration ready.");
            } else if calibration.prompt() != calibration_prompt {
                calibration_prompt = calibration.prompt();
                println!("{calibration_prompt}");
            }
            continue;
        }
        let Some((axes, center)) = reference else {
            continue;
        };
        if !active {
            continue;
        }
        let Some(direction) = Direction::from_pose(sample.orientation, center, axes) else {
            pointer.reset();
            stem_guard.clear();
            continue;
        };

        let protect_stem = args.input == Input::Raw;
        #[cfg(windows)]
        let protect_stem = protect_stem || args.stem_clicks;
        let stem_motion = if protect_stem {
            let estimated_ms = host_ms.saturating_sub(age.as_millis() as u64);
            let event_time = last_stem_time.map_or(estimated_ms, |last| estimated_ms.max(last));
            last_stem_time = Some(event_time);
            stem_guard.track(sample.orientation, event_time, last_position)
        } else {
            StemMotion::Track
        };
        match stem_motion {
            StemMotion::Freeze => {
                continue;
            }
            StemMotion::Resume(point) => {
                if scroll.enabled {
                    scroll.reset();
                } else {
                    pointer.resume_after_stem_press(point, time_ms);
                }
            }
            StemMotion::Track => {}
        }
        if scroll.enabled {
            let clicks = scroll.update(direction.down, time_ms);
            if clicks != 0 {
                if let Some(mouse) = mouse.as_mut() {
                    mouse
                        .scroll(clicks, Axis::Vertical)
                        .context("Scrolling failed")?;
                }
                stats.scroll_steps += u64::from(clicks.unsigned_abs());
            }
            continue;
        }
        if scroll_resume_pending {
            if scroll
                .neutral_angle()
                .is_some_and(|zero| (direction.down - zero).abs() > 3.0)
            {
                continue;
            }
            scroll_resume_pending = false;
            scroll.reset();
            pointer.reset();
        }
        let gyro = sample.angular_velocity.and_then(|body_rate| {
            // Core Motion and the verified native report provide body-frame rates.
            let world_rate = sample.orientation * body_rate;
            let ahead = glam::DQuat::from_scaled_axis(world_rate * 0.001) * sample.orientation;
            let next = Direction::from_pose(ahead, center, axes)?;
            Some(DVec2::new(next.yaw - direction.yaw, next.down - direction.down) * 1000.0)
        });
        let point = pointer.update_with_imu(direction, gyro, sample.linear_activity, time_us);
        emit_move(&mut mouse, point, &mut last_position, &mut stats)?;
    }
    print_stats(&stats);
    Ok(())
}

fn move_cursor(mouse: &mut Option<Enigo>, point: Point) -> Result<()> {
    if let Some(mouse) = mouse.as_mut() {
        mouse
            .move_mouse(point.x, point.y, Coordinate::Abs)
            .context("Mouse movement failed")?;
    }
    Ok(())
}

fn emit_move(
    mouse: &mut Option<Enigo>,
    point: Point,
    last: &mut Option<Point>,
    stats: &mut Stats,
) -> Result<()> {
    if *last != Some(point) {
        move_cursor(mouse, point)?;
        *last = Some(point);
        stats.moves += 1;
    }
    Ok(())
}

fn print_stats(stats: &Stats) {
    println!(
        "poses={} moves={} clicks={} invalid={} scroll={}",
        stats.poses, stats.moves, stats.clicks, stats.dropped, stats.scroll_steps
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn udp_burst_delivers_action_before_only_the_freshest_pose() {
        let socket = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        socket.set_nonblocking(true).unwrap();
        let sender = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        sender.connect(socket.local_addr().unwrap()).unwrap();
        let mut input = SampleSource::Udp {
            socket,
            auth: None,
            pending: VecDeque::new(),
            latest: None,
        };
        for payload in [
            br#"{"t_us":60000,"quaternion":[0,0,0,1]}"#.as_slice(),
            br#"{"action_id":5,"action":"left_click"}"#,
            br#"{"t_us":40000,"quaternion":[0,0,0,1]}"#,
        ] {
            sender.send(payload).unwrap();
        }
        let mut buffer = [0; 4096];
        let mut dropped = 0;
        assert!(matches!(
            input
                .receive(Input::Raw, &mut buffer, &mut dropped)
                .unwrap(),
            Some(InputEvent::Action(5, RemoteCommand::LeftClick))
        ));
        assert!(
            matches!(input.receive(Input::Raw, &mut buffer, &mut dropped).unwrap(),
            Some(InputEvent::Pose(sample)) if sample.time_us == Some(60_000))
        );
        assert!(
            input
                .receive(Input::Raw, &mut buffer, &mut dropped)
                .unwrap()
                .is_none()
        );
        assert_eq!(dropped, 0);
    }
}
