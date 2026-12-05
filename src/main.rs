mod calibration;
mod gesture;
mod hotkeys;
mod pointer;
mod pose;
#[cfg(windows)]
mod windows_bluetooth;

use std::{
    io::ErrorKind,
    net::{IpAddr, Ipv4Addr, UdpSocket},
    time::Instant,
};

use anyhow::{Context, Result, ensure};
use clap::Parser;
use enigo::{Axis, Button, Coordinate, Direction as ButtonDirection, Enigo, Mouse, Settings};
use hmac::{Hmac, Mac};
use sha2::Sha256;

use calibration::Calibration;
use gesture::{Action, Point};
use hotkeys::{Command, Hotkeys};
use pointer::{CursorOutput, OutputTimer, Pointer, Screen, ScrollMode, StemGuard, StemMotion};
use pose::{Direction, Input, RemoteCommand, Sample, separation};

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
    /// Disable automatic nod clicks; explicit buttons remain enabled.
    #[arg(long)]
    no_click: bool,
    /// Calibrate using an earbud held in the hand and disable nod clicks.
    #[arg(long, conflicts_with = "no_click")]
    hand: bool,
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
}

enum SampleSource {
    Udp {
        socket: UdpSocket,
        auth: Option<PoseMac>,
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
            Some(PoseMac::new_from_slice(key.as_bytes()).expect("HMAC supports keys of any length"))
        };
        let port = args.port.unwrap_or_else(|| args.input.port());
        let socket =
            UdpSocket::bind((args.listen, port)).context("Could not bind the pose port")?;
        socket.set_nonblocking(true)?;
        println!("Listening on {}.", socket.local_addr()?);
        Ok(Self::Udp { socket, auth })
    }

    fn receive(
        &self,
        input: Input,
        buffer: &mut [u8],
        dropped: &mut u64,
    ) -> Result<Option<Sample>> {
        let (socket, auth) = match self {
            Self::Udp { socket, auth } => (socket, auth),
            #[cfg(windows)]
            Self::Bluetooth(input) => return input.try_receive(),
        };
        let length = match socket.recv(buffer) {
            Ok(length) => length,
            Err(error) if matches!(error.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {
                return Ok(None);
            }
            Err(error) => return Err(error).context("Receiving pose data failed"),
        };
        let payload = &buffer[..length];
        let sample = if let Some(auth) = auth {
            if payload.len() > AUTH_TAG_LEN {
                let (tag, data) = payload.split_at(AUTH_TAG_LEN);
                let mut verifier = auth.clone();
                verifier.update(data);
                verifier
                    .verify_slice(tag)
                    .ok()
                    .and_then(|()| pose::parse(input, data))
            } else {
                None
            }
        } else {
            pose::parse(input, payload)
        };
        *dropped += u64::from(sample.is_none());
        Ok(sample)
    }
}

fn main() -> Result<()> {
    let args = Args::parse();
    ensure!(
        (5.0..=55.0).contains(&args.horizontal) && (5.0..=55.0).contains(&args.vertical),
        "Screen edge angles must be between 5 and 55 degrees."
    );

    let source = SampleSource::open(&args)?;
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
    let mut pointer = Pointer::new(
        Screen {
            width,
            height,
            horizontal: args.horizontal,
            vertical: args.vertical,
        },
        !args.no_click && !args.hand,
    );
    let mut calibration = Calibration::new(guided);
    let mut reference = None;
    let mut calibration_prompt = calibration.prompt();
    let mut active = !args.control;
    let start = Instant::now();
    let mut last_sample: Option<(u64, u64)> = None;
    let mut last_position = None;
    let mut nod_anchor = None;
    let mut previous_pose = None;
    let mut last_sensor = None;
    let mut last_action: Option<u64> = None;
    let mut scroll = ScrollMode::default();
    let mut output = CursorOutput::default();
    let mut stem_guard = StemGuard::default();
    let timer = OutputTimer::new();
    let mut scroll_resume_pending = false;
    let mut stats = Stats::default();
    let mut buffer = [0; 4096];
    let mut next_trace = 0;

    println!("Screen {width} × {height}.");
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
                last_sample.map_or(0.0, |(_, time)| calibration.progress(time))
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
            previous_pose = None;
            if scroll.enabled {
                scroll.reset();
            }
            output.clear();
            nod_anchor = None;
            stem_guard.clear();
        }

        let sample = match source.receive(args.input, &mut buffer, &mut stats.dropped)? {
            Some(sample) => sample,
            None => {
                if last_sample.is_some_and(|(last_host, _)| {
                    host_ms.saturating_sub(last_host) > RESET_AFTER_GAP_MS
                }) {
                    output.clear();
                }
                let now = Instant::now();
                if let Some(point) = output.tick(now) {
                    emit_move(&mut mouse, point, &mut last_position, &mut stats)?;
                }
                let delay = output.wait(now);
                if !delay.is_zero() {
                    timer.sleep(delay);
                }
                continue;
            }
        };

        let host_ms = start.elapsed().as_millis() as u64;
        let time_ms = sample.time_ms.unwrap_or(host_ms);
        let mut reset = last_sample.is_none();
        if let Some((last_host, last_time)) = last_sample {
            reset = host_ms.saturating_sub(last_host) > RESET_AFTER_GAP_MS
                || time_ms.saturating_sub(last_time) > RESET_AFTER_GAP_MS
                || last_time.saturating_sub(time_ms) > 600;
            if time_ms <= last_time && !reset {
                continue;
            }
        }
        last_sample = Some((host_ms, time_ms));
        stats.poses += 1;

        if let Some(sensor) = sample.sensor {
            if last_sensor.is_some_and(|last| sensor != last) {
                pointer.reset(time_ms);
                output.clear();
                scroll.reset();
                nod_anchor = None;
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
            pointer.reset(time_ms);
            calibration.reset_hold();
            if scroll.enabled {
                scroll.reset();
            }
            output.clear();
            nod_anchor = None;
            stem_guard.clear();
        }

        let abrupt = previous_pose.is_some_and(|pose| separation(pose, sample.orientation) > 42.0);
        previous_pose = Some(sample.orientation);
        if abrupt {
            pointer.reset(time_ms);
            calibration.reset_hold();
            output.clear();
            nod_anchor = None;
            stem_guard.clear();
            continue;
        }

        if args.trace && host_ms >= next_trace {
            println!(
                "Samples={} moves={} clicks={}",
                stats.poses, stats.moves, stats.clicks
            );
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
        let command = sample
            .command
            .filter(|(id, _)| last_action.is_none_or(|last| *id > last));
        if let Some((id, command)) = command {
            last_action = Some(id);
            let step = match command {
                RemoteCommand::GainUp => 1,
                RemoteCommand::GainDown => -1,
                _ => 0,
            };
            if step != 0 {
                println!("Pointer gain {:.2}x.", pointer.adjust_gain(step));
            }
        }
        if !active {
            continue;
        }
        let Some(direction) = Direction::from_pose(sample.orientation, center, axes) else {
            pointer.reset(time_ms);
            output.clear();
            nod_anchor = None;
            stem_guard.clear();
            continue;
        };

        let protect_stem = sample.angular_velocity.is_some() || sample.sensor.is_some();
        #[cfg(windows)]
        let protect_stem = protect_stem || args.stem_clicks;
        let stem_motion = if protect_stem {
            stem_guard.track(sample.orientation, time_ms, last_position)
        } else {
            StemMotion::Track
        };
        if let Some((_, command)) = command {
            match command {
                RemoteCommand::ToggleScroll => {
                    scroll.enabled = !scroll.enabled;
                    scroll_resume_pending = !scroll.enabled;
                    if scroll.enabled {
                        scroll.reset();
                    }
                    pointer.reset(time_ms);
                    output.clear();
                    nod_anchor = None;
                    stem_guard.clear();
                    println!("Head scroll {}.", if scroll.enabled { "on" } else { "off" });
                    continue;
                }
                RemoteCommand::GainUp | RemoteCommand::GainDown => {
                    let anchor = stem_guard.on_action(time_ms, last_position);
                    output.clear();
                    pointer.cancel_gesture(time_ms);
                    nod_anchor = None;
                    if !scroll.enabled {
                        if let Some(point) = anchor {
                            emit_move(&mut mouse, point, &mut last_position, &mut stats)?;
                        }
                    }
                    continue;
                }
                RemoteCommand::LeftClick | RemoteCommand::RightClick if !scroll.enabled => {
                    let button = if matches!(command, RemoteCommand::LeftClick) {
                        Button::Left
                    } else {
                        Button::Right
                    };
                    if let Some(point) = stem_guard.on_action(time_ms, last_position) {
                        emit_move(&mut mouse, point, &mut last_position, &mut stats)?;
                    }
                    if let Some(mouse) = mouse.as_mut() {
                        mouse
                            .button(button, ButtonDirection::Click)
                            .context("Explicit click failed")?;
                    }
                    output.clear();
                    pointer.cancel_gesture(time_ms);
                    nod_anchor = None;
                    stats.clicks += 1;
                    if let Some(point) = last_position {
                        println!("Explicit {button:?} click at ({},{}).", point.x, point.y);
                    } else {
                        println!("Explicit {button:?} click.");
                    }
                    continue;
                }
                _ => {}
            }
        }
        match stem_motion {
            StemMotion::Freeze => {
                output.clear();
                continue;
            }
            StemMotion::Resume(point) => {
                output.clear();
                if scroll.enabled {
                    scroll.reset();
                } else {
                    pointer.resume_after_stem_press(point, time_ms);
                    nod_anchor = None;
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
            pointer.reset(time_ms);
        }
        let pitch_rate = sample.angular_velocity.map(|gyro| {
            (sample.orientation * gyro)
                .dot(direction.pitch_axis)
                .to_degrees()
        });
        let now = Instant::now();
        match pointer.update(direction, pitch_rate, time_ms) {
            Action::Move(point) if mouse.is_some() && last_position.is_some() => {
                nod_anchor = None;
                output.aim(point, last_position, now);
            }
            Action::Move(point) => {
                nod_anchor = None;
                emit_move(&mut mouse, point, &mut last_position, &mut stats)?;
            }
            Action::Hold(point) => {
                output.clear();
                let held = *nod_anchor.get_or_insert(point);
                emit_move(&mut mouse, held, &mut last_position, &mut stats)?;
            }
            Action::Click(point) => {
                output.clear();
                let point = nod_anchor.take().unwrap_or(point);
                move_cursor(&mut mouse, point)?;
                if let Some(mouse) = mouse.as_mut() {
                    mouse
                        .button(Button::Left, ButtonDirection::Click)
                        .context("Left click failed")?;
                }
                last_position = Some(point);
                stats.clicks += 1;
                println!("Nod click at ({},{})", point.x, point.y);
            }
        }
        if let Some(point) = output.tick(now) {
            emit_move(&mut mouse, point, &mut last_position, &mut stats)?;
        }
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
