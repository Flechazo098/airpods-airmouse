use std::{
    collections::VecDeque,
    ffi::{CStr, c_char, c_void},
    mem,
    os::windows::ffi::OsStrExt,
    ptr,
    sync::mpsc::{self, Receiver, SyncSender, TryRecvError, TrySendError},
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

use anyhow::{Context, Result, anyhow};
use glam::DQuat;
use windows_sys::Win32::{
    Foundation::{CloseHandle, FreeLibrary, HANDLE, HMODULE},
    System::{
        LibraryLoader::{GetProcAddress, LOAD_LIBRARY_SEARCH_SYSTEM32, LoadLibraryExW},
        Threading::{CreateEventW, SetEvent, WaitForSingleObject},
    },
};

use crate::pose::{RemoteCommand, Sample};

#[derive(Default)]
#[repr(C)]
struct BluetoothReport {
    orientation: [f64; 4],
    stem: u32,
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
    samples: Receiver<Sample>,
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
        let (output, samples) = mpsc::sync_channel(2);
        let (done, finished) = mpsc::channel();
        let mut input = Self {
            samples,
            finished,
            stop,
            worker: None,
        };
        input.worker = Some(
            thread::Builder::new()
                .name("airpods-bluetooth".into())
                .spawn(move || {
                    let _ = done.send(read_frames(address, stop, output, stem_clicks, trace));
                })?,
        );
        Ok(input)
    }

    pub fn try_receive(&self) -> Result<Option<Sample>> {
        match self.finished.try_recv() {
            Ok(result) => {
                result?;
                Err(anyhow!("Windows Bluetooth capture ended"))
            }
            Err(TryRecvError::Disconnected) => {
                Err(anyhow!("Windows Bluetooth capture stopped unexpectedly"))
            }
            Err(TryRecvError::Empty) => Ok(self.samples.try_recv().ok()),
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
    output: SyncSender<Sample>,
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
    let read: Read = unsafe { mem::transmute(entry(c"airmouse_bluetooth_read_v2")?) };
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
    let mut actions = VecDeque::<(Instant, u64, RemoteCommand)>::new();
    let mut action_id = 0;
    while !stop.stopped() {
        let mut report = BluetoothReport::default();
        error[0] = 0;
        match unsafe { read(stream.handle, &mut report, error.as_mut_ptr(), error.len()) } {
            1 => {
                let orientation = DQuat::from_array(report.orientation);
                if !orientation.is_finite() || !(0.8..=1.2).contains(&orientation.length_squared())
                {
                    continue;
                }
                while actions
                    .front()
                    .is_some_and(|(at, _, _)| at.elapsed() > Duration::from_millis(170))
                {
                    actions.pop_front();
                }
                let sample = Sample {
                    orientation: orientation.normalize(),
                    time_ms: Some(started.elapsed().as_millis() as u64),
                    angular_velocity: None,
                    sensor: None,
                    command: actions.front().map(|&(_, id, command)| (id, command)),
                };
                match output.try_send(sample) {
                    Ok(()) => {
                        actions.pop_front();
                    }
                    Err(TrySendError::Full(_)) => {}
                    Err(TrySendError::Disconnected(_)) => break,
                }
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
                if actions.len() < 8 {
                    actions.push_back((Instant::now(), action_id, command));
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
