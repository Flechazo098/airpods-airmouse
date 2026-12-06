use std::{
    ffi::{CStr, c_char, c_void},
    mem,
    os::windows::ffi::OsStrExt,
    ptr,
    sync::{
        Arc, Mutex,
        mpsc::{self, Receiver, SyncSender, TryRecvError, TrySendError},
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

use anyhow::{Context, Result, anyhow};
use glam::{DQuat, DVec3};
use windows_sys::Win32::{
    Foundation::{CloseHandle, FreeLibrary, HANDLE, HMODULE},
    System::{
        LibraryLoader::{GetProcAddress, LOAD_LIBRARY_SEARCH_SYSTEM32, LoadLibraryExW},
        Threading::{CreateEventW, SetEvent, WaitForSingleObject},
    },
};

use crate::pose::{InputEvent, NativeMotion, RemoteCommand, Sample, rotation_vector};

#[derive(Default)]
#[repr(C)]
struct BluetoothReport {
    orientation: [f64; 4],
    sensor_us: u64,
    sequence: u32,
    stem: u32,
    gyro_counts: [i16; 3],
    linear_acceleration_counts: [i16; 3],
    gravity_counts: [i16; 3],
    reserved: u16,
}

type Open = unsafe extern "C" fn(u64, HANDLE, u32, *mut c_char, usize) -> *mut c_void;
type Read = unsafe extern "C" fn(*mut c_void, *mut BluetoothReport, *mut c_char, usize) -> i32;
type Close = unsafe extern "C" fn(*mut c_void);

struct Library(HMODULE);

impl Library {
    fn load() -> Result<Self> {
        let path = std::env::current_exe()?.with_file_name("AirPodsBluetooth.dll");
        let name: Vec<_> = path.as_os_str().encode_wide().chain([0]).collect();
        let handle =
            unsafe { LoadLibraryExW(name.as_ptr(), ptr::null_mut(), LOAD_LIBRARY_SEARCH_SYSTEM32) };
        if handle.is_null() {
            return Err(std::io::Error::last_os_error()).with_context(|| {
                format!(
                    "Cannot load {}. Run Build-Bluetooth.ps1 first.",
                    path.display()
                )
            });
        }
        Ok(Self(handle))
    }
}

impl Drop for Library {
    fn drop(&mut self) {
        unsafe { FreeLibrary(self.0) };
    }
}

// The handle belongs to BluetoothInput and remains valid until its worker joins.
#[derive(Clone, Copy)]
struct StopEvent(usize);

impl StopEvent {
    fn handle(self) -> HANDLE {
        self.0 as HANDLE
    }

    fn stopped(self) -> bool {
        unsafe { WaitForSingleObject(self.handle(), 0) == 0 }
    }
}

struct Stream {
    handle: *mut c_void,
    close: Close,
}

impl Drop for Stream {
    fn drop(&mut self) {
        unsafe { (self.close)(self.handle) };
    }
}

pub struct BluetoothInput {
    latest: Arc<Mutex<Option<Sample>>>,
    actions: Receiver<(Instant, u64, RemoteCommand)>,
    finished: Receiver<Result<()>>,
    stop: StopEvent,
    worker: Option<JoinHandle<()>>,
}

impl BluetoothInput {
    pub fn open(address: u64, stem_clicks: bool, trace: bool) -> Result<Self> {
        let handle = unsafe { CreateEventW(ptr::null(), 1, 0, ptr::null()) };
        if handle.is_null() {
            return Err(std::io::Error::last_os_error())
                .context("Could not create the Bluetooth stop event");
        }
        let stop = StopEvent(handle as usize);
        let latest = Arc::new(Mutex::new(None));
        let output = Arc::clone(&latest);
        let (events, actions) = mpsc::sync_channel(16);
        let (done, finished) = mpsc::channel();
        let mut input = Self {
            latest,
            actions,
            finished,
            stop,
            worker: None,
        };
        input.worker = Some(
            thread::Builder::new()
                .name("airpods-bluetooth".into())
                .spawn(move || {
                    let _ = done.send(read_frames(
                        address,
                        stop,
                        &output,
                        events,
                        stem_clicks,
                        trace,
                    ));
                })?,
        );
        Ok(input)
    }

    pub fn try_receive(&self) -> Result<Option<InputEvent>> {
        match self.finished.try_recv() {
            Ok(result) => {
                result?;
                Err(anyhow!("Windows Bluetooth capture ended"))
            }
            Err(TryRecvError::Disconnected) => {
                Err(anyhow!("Windows Bluetooth capture stopped unexpectedly"))
            }
            Err(TryRecvError::Empty) => {
                while let Ok((at, id, action)) = self.actions.try_recv() {
                    if at.elapsed() <= Duration::from_millis(170) {
                        return Ok(Some(InputEvent::Action(id, action)));
                    }
                }
                Ok(self.latest.lock().unwrap().take().map(InputEvent::Pose))
            }
        }
    }
}

impl Drop for BluetoothInput {
    fn drop(&mut self) {
        unsafe { SetEvent(self.stop.handle()) };
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
        unsafe { CloseHandle(self.stop.handle()) };
    }
}

fn read_frames(
    address: u64,
    stop: StopEvent,
    output: &Mutex<Option<Sample>>,
    events: SyncSender<(Instant, u64, RemoteCommand)>,
    stem_clicks: bool,
    trace: bool,
) -> Result<()> {
    let library = Library::load()?;
    let entry = |name: &CStr| {
        unsafe { GetProcAddress(library.0, name.as_ptr().cast()) }
            .with_context(|| format!("Missing Bluetooth entry point {name:?}"))
    };
    // The in-tree DLL exports these exact C signatures.
    let open: Open = unsafe { mem::transmute(entry(c"airmouse_bluetooth_open_v2")?) };
    let read: Read = unsafe {
        mem::transmute(
            entry(c"airmouse_bluetooth_read_v4")
                .context("Rebuild AirPodsBluetooth.dll with Build-Bluetooth.ps1")?,
        )
    };
    let close: Close = unsafe { mem::transmute(entry(c"airmouse_bluetooth_close")?) };
    let mut error = [0; 1024];
    let handle = unsafe {
        open(
            address,
            stop.handle(),
            u32::from(stem_clicks),
            error.as_mut_ptr(),
            error.len(),
        )
    };
    if handle.is_null() {
        return if stop.stopped() {
            Ok(())
        } else {
            Err(native_error(&error))
        };
    }
    let stream = Stream { handle, close };
    let started = Instant::now();
    let mut sensor_clock = NativeClock::default();
    let mut action_id = 0;
    while !stop.stopped() {
        let mut report = BluetoothReport::default();
        error[0] = 0;
        let status = unsafe { read(stream.handle, &mut report, error.as_mut_ptr(), error.len()) };
        let received_at = Instant::now();
        match status {
            1 => {
                let orientation = DQuat::from_array(report.orientation);
                if !orientation.is_finite() || !(0.8..=1.2).contains(&orientation.length_squared())
                {
                    continue;
                }
                let orientation = orientation.normalize();
                let (time_us, angular_velocity, native) =
                    sensor_clock.update(&report, orientation, received_at.duration_since(started));
                *output.lock().unwrap() = Some(Sample {
                    orientation,
                    time_us: Some(time_us),
                    native,
                    linear_activity: native.and_then(NativeMotion::linear_activity),
                    received_at: Some(received_at),
                    angular_velocity,
                    sensor: None,
                    command: None,
                });
            }
            2 if stem_clicks => {
                let (name, command) = match report.stem {
                    3 => ("swipe up", RemoteCommand::GainUp),
                    4 => ("swipe down", RemoteCommand::GainDown),
                    5 => ("single", RemoteCommand::LeftClick),
                    6 => ("double", RemoteCommand::RightClick),
                    _ => continue,
                };
                if trace {
                    println!("AirPods stem event: {name}");
                }
                action_id += 1;
                match events.try_send((received_at, action_id, command)) {
                    Ok(()) => {}
                    Err(TrySendError::Full(_)) if trace => println!("AirPods command queue full."),
                    Err(TrySendError::Full(_)) => {}
                    Err(TrySendError::Disconnected(_)) => break,
                }
            }
            2 => continue,
            0 => continue,
            -2 => break,
            _ => return Err(native_error(&error)),
        }
    }
    Ok(())
}

// Keep one monotonic timeline while switching between sensor and host timing.
#[derive(Default)]
struct NativeClock {
    previous: Option<(u64, u64, u64, DQuat)>,
    validated_steps: u8,
}

impl NativeClock {
    fn update(
        &mut self,
        report: &BluetoothReport,
        pose: DQuat,
        received: Duration,
    ) -> (u64, Option<DVec3>, Option<NativeMotion>) {
        let host = received.as_micros() as u64;
        let sensor = report.sensor_us;
        let mut time = host;
        let mut rate = None;
        if let Some((last_sensor, last_host, last_time, last_pose)) = self.previous {
            let observed = host.saturating_sub(last_host);
            let measured = sensor.checked_sub(last_sensor);
            if let Some(delta) = measured.filter(|delta| {
                last_sensor != 0
                    && (3_000..=250_000).contains(delta)
                    && delta.abs_diff(observed) <= 130_000
            }) {
                self.validated_steps = self.validated_steps.saturating_add(1);
                if self.validated_steps >= 3 {
                    time = last_time + delta;
                    // A reference-frame check against quaternion differences
                    // keeps unknown revisions or quiescent garbage out of filtering.
                    let raw = DVec3::from_array(report.gyro_counts.map(f64::from))
                        * (std::f64::consts::PI / 1800.0);
                    let measured =
                        rotation_vector(last_pose.conjugate() * pose) * (1e6 / delta as f64);
                    if raw.is_finite()
                        && raw.length_squared() < 900.0
                        && (raw - measured).length() <= (0.22 + 0.65 * measured.length())
                    {
                        rate = Some(raw);
                    }
                } else {
                    time = last_time + observed.max(1);
                }
            } else {
                self.validated_steps = 0;
                time = last_time + observed.max(1);
            }
        }
        self.previous = Some((sensor, host, time, pose));
        (
            time,
            rate,
            (self.validated_steps >= 3).then_some(NativeMotion {
                sensor_us: sensor,
                sequence: report.sequence,
                gyro_counts: report.gyro_counts,
                acceleration_counts: report.linear_acceleration_counts,
                gravity_counts: report.gravity_counts,
            }),
        )
    }
}

fn native_error(buffer: &[c_char]) -> anyhow::Error {
    if buffer[0] == 0 {
        return anyhow!("Windows Bluetooth capture failed");
    }
    // The native API always terminates its error buffer.
    let message = unsafe { CStr::from_ptr(buffer.as_ptr()) };
    anyhow!(message.to_string_lossy().into_owned())
}

pub fn parse_address(input: &str) -> Result<u64, String> {
    let digits: String = input.chars().filter(|&ch| ch != ':' && ch != '-').collect();
    if digits.len() == 12 && digits.bytes().all(|ch| ch.is_ascii_hexdigit()) {
        let address = u64::from_str_radix(&digits, 16).expect("checked 12 hex digits");
        if address != 0 {
            return Ok(address);
        }
    }
    Err("Expected a Bluetooth address like AA:BB:CC:DD:EE:FF".into())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn native_sensor_clock_runs_through_batched_host_arrivals_and_falls_back() {
        let mut clock = NativeClock::default();
        let mut report = BluetoothReport {
            sensor_us: 1_000_000,
            ..Default::default()
        };
        report.linear_acceleration_counts = [37, -18, 5];
        let mut time = 0;
        for (i, arrival) in [0, 26_000, 40_000, 68_000, 68_000, 105_000]
            .into_iter()
            .enumerate()
        {
            report.sensor_us = 1_000_000 + 20_100 * i as u64;
            report.sequence = 1 + 4 * i as u32;
            let (next, gyro, native) =
                clock.update(&report, DQuat::IDENTITY, Duration::from_micros(arrival));
            if i >= 3 {
                assert_eq!(next - time, 20_100);
                assert_eq!(gyro, Some(DVec3::ZERO));
                assert_eq!(native.unwrap().sequence, report.sequence);
                assert_eq!(native.unwrap().sensor_us, report.sensor_us);
                assert_eq!(native.unwrap().acceleration_counts, [37, -18, 5]);
            }
            time = next;
        }
        report.sensor_us = 0;
        let (next, gyro, native) =
            clock.update(&report, DQuat::IDENTITY, Duration::from_micros(110_000));
        assert_eq!(next - time, 5_000);
        assert_eq!((gyro, native), (None, None));
    }
}
