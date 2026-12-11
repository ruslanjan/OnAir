// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR's side of a codec helper process (`host`): starts it, sends each
//! call and waits for the answer with a time limit.
//!
//! * The plug-in crashes or aborts: the helper process ends, the pipe
//!   closes, the call returns no sound.
//! * The plug-in does not return within the time limit: the helper is
//!   killed (a process can be killed safely; a thread cannot).
//! * The helper sends something that is not an answer (for example the
//!   plug-in printed on the standard output): the helper is killed.
//!
//! After the first such fault the codec is stopped for the rest of the run:
//! its decoders give no sound and no new decoder is made, as in the C++ app
//! (`codec_guard.h`). A new search of the codecs folders
//! ([`crate::Codecs::rescan`]) starts a new helper. The receiver thread
//! never runs plug-in code and waits at most the time limit, once.
//!
//! Calls to one plug-in go through one lock, so they reach the helper one
//! at a time (the threading contract is in `host`).

use crate::host::{self, HOST_ARG};
use crate::plugin::{MAX_SAMPLES, OpenError};
use crate::wire::{self, Hello};
use rusty_air_sdr_core::codec::SpeechDecoder;
use std::io::BufReader;
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::mpsc::{Receiver, RecvTimeoutError, sync_channel};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::Duration;

/// The time limit of one call (as the C++ guard).
const CALL_TIMEOUT: Duration = Duration::from_millis(1500);
/// The time limit to start the helper and load the plug-in.
const START_TIMEOUT: Duration = Duration::from_secs(10);
/// The name of the helper program of this crate.
const HOST_PROGRAM: &str = "rusty-air-sdr-codec-host";

static HOST_OVERRIDE: Mutex<Option<PathBuf>> = Mutex::new(None);

/// Sets the helper program for this process (a program that calls
/// [`host::serve_if_requested`], for example `rusty-air-sdr-codec-host`). Without
/// it the helper is: this program itself when it called
/// `serve_if_requested`; else the file named by the environment variable
/// `RUSTYAIRSDR_CODEC_HOST`; else `rusty-air-sdr-codec-host` beside this program.
pub fn set_host_program(program: Option<PathBuf>) {
    *HOST_OVERRIDE.lock().unwrap_or_else(|e| e.into_inner()) = program;
}

/// The helper program, or None when there is none.
pub fn host_program() -> Option<PathBuf> {
    if let Some(p) = HOST_OVERRIDE
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .clone()
    {
        return Some(p);
    }
    let exe = std::env::current_exe().ok();
    if host::self_host() {
        return exe;
    }
    if let Some(p) = std::env::var_os("RUSTYAIRSDR_CODEC_HOST").filter(|p| !p.is_empty()) {
        return Some(p.into());
    }
    // beside this program, or one folder up (a test program is in target/<profile>/deps)
    let dir = exe.as_deref().and_then(Path::parent)?;
    let name = format!("{HOST_PROGRAM}{}", std::env::consts::EXE_SUFFIX);
    [Some(dir), dir.parent()]
        .into_iter()
        .flatten()
        .map(|d| d.join(&name))
        .find(|p| p.is_file())
}

enum Msg {
    Hello(Hello),
    Reply(u8, Vec<u8>),
    /// The helper sent bytes that are not a message.
    Rubbish,
}

struct Proc {
    child: Child,
    stdin: ChildStdin,
    rx: Receiver<Msg>,
}

impl Proc {
    /// Ends the helper and says how it ended.
    fn end(mut self) -> String {
        let _ = self.child.kill();
        match self.child.wait() {
            Ok(st) => {
                #[cfg(unix)]
                if let Some(sig) = std::os::unix::process::ExitStatusExt::signal(&st) {
                    return format!("signal {sig}");
                }
                match st.code() {
                    Some(c) => format!("exit code {c}"),
                    None => "ended".into(),
                }
            }
            Err(e) => e.to_string(),
        }
    }
}

enum State {
    Running(Proc),
    /// Why the codec was stopped.
    Stopped(String),
}

/// One plug-in file in its helper process.
pub(crate) struct Guard {
    id: String,
    rate: u32,
    state: Mutex<State>,
}

/// What went wrong in a call.
enum Fault {
    Crashed,
    TimedOut,
    Rubbish,
}

fn spawn(program: &Path, plugin: &Path) -> std::io::Result<Proc> {
    let mut cmd = Command::new(program);
    cmd.arg(HOST_ARG)
        .arg(plugin)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::inherit());
    #[cfg(windows)]
    {
        // CREATE_NO_WINDOW: no console window appears beside the app
        std::os::windows::process::CommandExt::creation_flags(&mut cmd, 0x0800_0000);
    }
    let mut child = cmd.spawn()?;
    let (Some(stdin), Some(stdout)) = (child.stdin.take(), child.stdout.take()) else {
        let _ = child.kill();
        let _ = child.wait();
        return Err(std::io::Error::other("no pipe to the helper"));
    };
    let (tx, rx) = sync_channel(4);
    // The reader ends when the helper closes its output (it ended) or sent rubbish. The channel then closes,
    // which the caller sees as a crash.
    let reader = move || {
        let mut r = BufReader::new(stdout);
        let first = match wire::read_hello(&mut r) {
            Ok(h) => Msg::Hello(h),
            Err(e) if e.kind() == std::io::ErrorKind::InvalidData => Msg::Rubbish,
            Err(_) => return,
        };
        let mut next = Some(first);
        while let Some(m) = next.take() {
            let last = matches!(m, Msg::Rubbish);
            if tx.send(m).is_err() || last {
                return;
            }
            next = match wire::read_reply(&mut r, 2 * MAX_SAMPLES) {
                Ok((st, data)) => Some(Msg::Reply(st, data)),
                Err(e) if e.kind() == std::io::ErrorKind::InvalidData => Some(Msg::Rubbish),
                Err(_) => None,
            };
        }
    };
    if let Err(e) = std::thread::Builder::new()
        .name("codec-helper".into())
        .spawn(reader)
    {
        let _ = child.kill();
        let _ = child.wait();
        return Err(e);
    }
    Ok(Proc { child, stdin, rx })
}

impl Guard {
    /// Starts a helper for the plug-in file `path` of the codec `id` and
    /// waits until it has loaded the plug-in.
    pub(crate) fn start(id: &str, path: &Path) -> Result<Arc<Guard>, OpenError> {
        let Some(program) = host_program() else {
            return Err(OpenError::Load(format!(
                "the codec helper program ({HOST_PROGRAM}) was not found beside this program"
            )));
        };
        let proc = spawn(&program, path).map_err(|e| {
            OpenError::Load(format!(
                "the codec helper {} did not start: {e}",
                program.display()
            ))
        })?;
        let hello = match proc.rx.recv_timeout(START_TIMEOUT) {
            Ok(Msg::Hello(h)) => h,
            Ok(_) => {
                proc.end();
                return Err(OpenError::Load(
                    "its helper did not answer as a codec helper".into(),
                ));
            }
            Err(RecvTimeoutError::Timeout) => {
                proc.end();
                return Err(OpenError::Load(format!(
                    "it did not load within {} seconds",
                    START_TIMEOUT.as_secs()
                )));
            }
            Err(RecvTimeoutError::Disconnected) => {
                let how = proc.end();
                return Err(OpenError::Load(format!(
                    "it crashed while it loaded ({how})"
                )));
            }
        };
        match hello.kind {
            wire::HELLO_READY => Ok(Arc::new(Guard {
                id: id.to_owned(),
                rate: hello.value.clamp(4000, 96_000) as u32,
                state: Mutex::new(State::Running(proc)),
            })),
            wire::HELLO_WRONG_ABI => {
                proc.end();
                Err(OpenError::WrongAbi(hello.value))
            }
            _ => {
                proc.end();
                Err(OpenError::Load(hello.text))
            }
        }
    }

    /// The PCM rate of the plug-in, Hz.
    pub(crate) fn sample_rate(&self) -> u32 {
        self.rate
    }

    fn lock(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Why the codec was stopped, or None while it works.
    pub(crate) fn stopped(&self) -> Option<String> {
        match &*self.lock() {
            State::Running(_) => None,
            State::Stopped(why) => Some(why.clone()),
        }
    }

    /// One call. None: the plug-in refused, or the codec is stopped (now or
    /// before).
    fn call(&self, op: u8, handle: u32, data: &[u8]) -> Option<Vec<u8>> {
        let mut st = self.lock();
        let State::Running(p) = &mut *st else {
            return None;
        };
        let fault = match wire::write_request(&mut p.stdin, op, handle, data) {
            Err(_) => Fault::Crashed,
            Ok(()) => match p.rx.recv_timeout(CALL_TIMEOUT) {
                Ok(Msg::Reply(wire::OK, data)) => return Some(data),
                Ok(Msg::Reply(..)) => return None,
                Ok(_) => Fault::Rubbish,
                Err(RecvTimeoutError::Timeout) => Fault::TimedOut,
                Err(RecvTimeoutError::Disconnected) => Fault::Crashed,
            },
        };
        let State::Running(p) = std::mem::replace(&mut *st, State::Stopped(String::new())) else {
            return None;
        };
        let how = p.end();
        let what = match fault {
            Fault::Crashed => format!("its plug-in crashed ({how})"),
            Fault::TimedOut => format!(
                "its plug-in did not answer within {} ms",
                CALL_TIMEOUT.as_millis()
            ),
            Fault::Rubbish => "its plug-in wrote on the standard output".to_owned(),
        };
        let why = format!(
            "voice codec {} was stopped: {what}. RustyAirSDR goes on without it; search the codecs again to start it again",
            self.id
        );
        log::error!("{why}");
        *st = State::Stopped(why);
        None
    }

    /// A new decoder (a new state of the plug-in in the helper).
    pub(crate) fn open(this: &Arc<Guard>) -> Option<GuardedDecoder> {
        let h = this.call(wire::OP_OPEN, 0, &[])?;
        let handle = u32::from_le_bytes(h.get(..4)?.try_into().ok()?);
        Some(GuardedDecoder {
            guard: Arc::clone(this),
            handle,
        })
    }
}

impl Drop for Guard {
    fn drop(&mut self) {
        let st = std::mem::replace(&mut *self.lock(), State::Stopped(String::new()));
        if let State::Running(p) = st {
            p.end();
        }
    }
}

/// One decoder state of a plug-in, in its helper; closed when dropped.
/// It holds no pointer into the plug-in: only the number of its state in
/// the helper, so it can move between threads with no `unsafe`.
pub struct GuardedDecoder {
    guard: Arc<Guard>,
    handle: u32,
}

impl SpeechDecoder for GuardedDecoder {
    fn sample_rate(&self) -> u32 {
        self.guard.rate
    }

    fn decode(&mut self, coded: &[u8]) -> Vec<i16> {
        if coded.is_empty() || coded.len() > wire::MAX_CODED {
            return Vec::new();
        }
        let Some(bytes) = self.guard.call(wire::OP_DECODE, self.handle, coded) else {
            return Vec::new();
        };
        bytes
            .chunks_exact(2)
            .take(MAX_SAMPLES)
            .map(|b| i16::from_le_bytes([b[0], b[1]]))
            .collect()
    }
}

impl Drop for GuardedDecoder {
    fn drop(&mut self) {
        self.guard.call(wire::OP_CLOSE, self.handle, &[]);
    }
}
