#[derive(Clone, Copy)]
pub enum Command {
    Toggle,
    Recenter,
    Quit,
    ToggleScroll,
    Recalibrate,
}

#[cfg(windows)]
pub fn console_commands() -> std::io::Result<std::sync::mpsc::Receiver<Command>> {
    use std::io::{self, BufRead};
    use std::sync::mpsc;
    let (sender, receiver) = mpsc::channel();
    std::thread::Builder::new()
        .name("ui-input".into())
        .spawn(move || {
            for line in io::stdin().lock().lines().map_while(Result::ok) {
                let command = match line.trim() {
                    "toggle" => Command::Toggle,
                    "recenter" => Command::Recenter,
                    "recalibrate" => Command::Recalibrate,
                    "scroll" => Command::ToggleScroll,
                    "quit" => Command::Quit,
                    _ => continue,
                };
                if sender.send(command).is_err() {
                    return;
                }
            }
            let _ = sender.send(Command::Quit);
        })?;
    Ok(receiver)
}

#[cfg(windows)]
mod system {
    use std::{io, ptr::null_mut};
    use windows_sys::Win32::UI::{
        Input::KeyboardAndMouse::{
            MOD_ALT, MOD_CONTROL, MOD_NOREPEAT, RegisterHotKey, UnregisterHotKey,
        },
        WindowsAndMessaging::{MSG, PM_REMOVE, PeekMessageW, WM_HOTKEY},
    };

    use super::Command;

    pub struct Hotkeys {
        registered: i32,
    }

    impl Hotkeys {
        pub fn new() -> io::Result<Self> {
            let mut keys = Self { registered: 0 };
            for key in [0x77, 0x78, 0x79, 0x76] {
                let result = unsafe {
                    RegisterHotKey(
                        null_mut(),
                        keys.registered + 1,
                        MOD_CONTROL | MOD_ALT | MOD_NOREPEAT,
                        key,
                    )
                };
                if result == 0 {
                    return Err(io::Error::last_os_error());
                }
                keys.registered += 1;
            }
            Ok(keys)
        }

        pub fn next(&mut self) -> Option<Command> {
            let mut message = MSG::default();
            let found =
                unsafe { PeekMessageW(&mut message, null_mut(), WM_HOTKEY, WM_HOTKEY, PM_REMOVE) };
            if found == 0 {
                return None;
            }
            match message.wParam {
                1 => Some(Command::Toggle),
                2 => Some(Command::Recenter),
                3 => Some(Command::Quit),
                4 => Some(Command::ToggleScroll),
                _ => None,
            }
        }
    }

    impl Drop for Hotkeys {
        fn drop(&mut self) {
            for id in 1..=self.registered {
                unsafe { UnregisterHotKey(null_mut(), id) };
            }
        }
    }
}

#[cfg(not(windows))]
mod system {
    use std::{
        io::{self, BufRead},
        sync::mpsc::{self, Receiver},
        thread,
    };

    use super::Command;

    pub struct Hotkeys(Receiver<Command>);

    impl Hotkeys {
        pub fn new() -> io::Result<Self> {
            let (sender, receiver) = mpsc::channel();
            thread::Builder::new()
                .name("console-input".into())
                .spawn(move || {
                    for line in io::stdin().lock().lines().map_while(Result::ok) {
                        let command = match line.trim() {
                            "p" => Command::Toggle,
                            "r" => Command::Recenter,
                            "c" => Command::Recalibrate,
                            "q" => Command::Quit,
                            "s" => Command::ToggleScroll,
                            _ => continue,
                        };
                        if sender.send(command).is_err() {
                            return;
                        }
                    }
                })?;
            Ok(Self(receiver))
        }

        pub fn next(&mut self) -> Option<Command> {
            self.0.try_recv().ok()
        }
    }
}

pub use system::Hotkeys;
