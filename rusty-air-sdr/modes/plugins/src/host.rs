// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The plugin process: started without a shell, fed JSON lines on its stdin by a writer thread,
//! read on its stdout by a reader thread. The radio thread only ever does `try_send` and
//! `try_recv`, so a slow, stuck or hostile plugin can never block it.

use std::collections::VecDeque;
use std::io::{BufRead, BufReader, Read, Write};
use std::process::{Child, Command, Stdio};
use std::sync::mpsc::{Receiver, SyncSender, TryRecvError, TrySendError, sync_channel};
use std::sync::{Arc, Mutex};
use std::thread;

use serde_json::Value;

/// Longest line a plugin may write (an image of 4 MiB in base64 fits).
pub const MAX_LINE: usize = 8 << 20;
/// Lines queued for the plugin (each about 50 ms of samples): the rest is dropped.
const DOWN_QUEUE: usize = 32;
/// Messages queued from the plugin before its stdout is no longer read (it then waits).
const UP_QUEUE: usize = 1024;
/// Lines of the plugin's stderr kept.
const STDERR_LINES: usize = 50;

/// What the reader thread passes on.
#[derive(Debug)]
pub enum Up {
    /// One JSON object from the plugin.
    Msg(serde_json::Map<String, Value>),
    /// A line that is not a JSON object (reported, then ignored).
    Bad(String),
    /// The plugin closed its output, or broke the protocol; nothing more comes.
    Closed(String),
}

/// A running plugin.
pub struct PluginProcess {
    child: Child,
    down: Option<SyncSender<String>>,
    up: Receiver<Up>,
    stderr: Arc<Mutex<VecDeque<String>>>,
    /// Lines dropped because the plugin did not keep up.
    pub dropped: u64,
    closed: bool,
}

impl PluginProcess {
    /// Start `command` (program, then arguments; no shell). White space separates the parts;
    /// put a part that has a space between quotes: `"C:\Program Files\x\plugin.exe" --fast`
    /// (see [`crate::wire::split_command`]). The plugin's environment holds only PATH, HOME and LANG.
    pub fn start(command: &str) -> Result<PluginProcess, String> {
        let mut parts = crate::wire::split_command(command)?.into_iter();
        let prog = &parts.next().ok_or("no plugin command")?;
        let mut cmd = Command::new(prog);
        cmd.args(parts)
            .env_clear()
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        for k in ["PATH", "HOME", "LANG"] {
            if let Ok(v) = std::env::var(k) {
                cmd.env(k, v);
            }
        }
        let mut child = cmd
            .spawn()
            .map_err(|e| format!("cannot start \"{prog}\": {e}"))?;
        let (Some(stdin), Some(stdout), Some(stderr)) =
            (child.stdin.take(), child.stdout.take(), child.stderr.take())
        else {
            let _ = child.kill();
            let _ = child.wait();
            return Err("no pipes to the plugin".into());
        };
        let (down_tx, down_rx) = sync_channel::<String>(DOWN_QUEUE);
        let (up_tx, up_rx) = sync_channel::<Up>(UP_QUEUE);
        let spawn = |name: &str, f: Box<dyn FnOnce() + Send>| {
            thread::Builder::new()
                .name(name.into())
                .spawn(f)
                .map(|_| ())
                .map_err(|e| format!("thread: {e}"))
        };
        let started = spawn(
            "plugin-writer",
            Box::new(move || {
                let mut w = std::io::BufWriter::new(stdin);
                while let Ok(line) = down_rx.recv() {
                    if w.write_all(line.as_bytes()).is_err()
                        || w.write_all(b"\n").is_err()
                        || w.flush().is_err()
                    {
                        break;
                    }
                }
            }),
        )
        .and_then(|_| {
            spawn(
                "plugin-reader",
                Box::new(move || read_lines(stdout, &up_tx)),
            )
        });
        let stderr_lines = Arc::new(Mutex::new(VecDeque::new()));
        let started = started.and_then(|_| {
            let keep = Arc::clone(&stderr_lines);
            spawn(
                "plugin-stderr",
                Box::new(move || {
                    let mut r = BufReader::new(stderr);
                    let mut buf = Vec::new();
                    loop {
                        buf.clear();
                        match (&mut r).take(4096).read_until(b'\n', &mut buf) {
                            Ok(0) | Err(_) => break,
                            Ok(_) => {
                                let s = crate::wire::clean(
                                    String::from_utf8_lossy(&buf).trim_end(),
                                    1000,
                                );
                                let mut q = keep.lock().unwrap_or_else(|e| e.into_inner());
                                q.push_back(s);
                                while q.len() > STDERR_LINES {
                                    q.pop_front();
                                }
                            }
                        }
                    }
                }),
            )
        });
        if let Err(e) = started {
            let _ = child.kill();
            let _ = child.wait();
            return Err(e);
        }
        Ok(PluginProcess {
            child,
            down: Some(down_tx),
            up: up_rx,
            stderr: stderr_lines,
            dropped: 0,
            closed: false,
        })
    }

    /// Queue one line for the plugin; false (and counted) when the queue is full or closed.
    pub fn send(&mut self, line: String) -> bool {
        let Some(tx) = &self.down else { return false };
        match tx.try_send(line) {
            Ok(()) => true,
            Err(TrySendError::Full(_)) => {
                self.dropped += 1;
                false
            }
            Err(TrySendError::Disconnected(_)) => {
                self.down = None;
                false
            }
        }
    }

    /// The next message from the plugin, if one is there.
    pub fn poll(&mut self) -> Option<Up> {
        if self.closed {
            return None;
        }
        match self.up.try_recv() {
            Ok(Up::Closed(why)) => {
                self.closed = true;
                Some(Up::Closed(self.exit_text(why)))
            }
            Ok(m) => Some(m),
            Err(TryRecvError::Empty) => None,
            Err(TryRecvError::Disconnected) => {
                self.closed = true;
                Some(Up::Closed(self.exit_text("stopped".into())))
            }
        }
    }

    fn exit_text(&mut self, why: String) -> String {
        match self.child.try_wait() {
            Ok(Some(st)) => format!("{why} ({st})"),
            _ => why,
        }
    }

    /// The last lines the plugin wrote on stderr.
    pub fn stderr_tail(&self) -> Vec<String> {
        self.stderr
            .lock()
            .map(|q| q.iter().cloned().collect())
            .unwrap_or_default()
    }

    pub fn is_closed(&self) -> bool {
        self.closed
    }
}

impl Drop for PluginProcess {
    fn drop(&mut self) {
        // ask it to quit, then make sure: a plugin never outlives its mode
        if let Some(tx) = self.down.take() {
            let _ = tx.try_send("{\"type\":\"quit\"}".into());
        }
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

fn read_lines(stdout: std::process::ChildStdout, up: &SyncSender<Up>) {
    let mut r = BufReader::with_capacity(1 << 16, stdout);
    let mut buf = Vec::new();
    loop {
        buf.clear();
        let n = match (&mut r)
            .take(MAX_LINE as u64 + 1)
            .read_until(b'\n', &mut buf)
        {
            Ok(n) => n,
            Err(e) => {
                let _ = up.send(Up::Closed(format!("plugin output: {e}")));
                return;
            }
        };
        if n == 0 {
            let _ = up.send(Up::Closed("the plugin closed its output".into()));
            return;
        }
        if buf.len() > MAX_LINE {
            let _ = up.send(Up::Closed(format!(
                "protocol error: a line longer than {MAX_LINE} bytes"
            )));
            return;
        }
        let line = String::from_utf8_lossy(&buf);
        let line = line.trim();
        if line.is_empty() {
            continue;
        }
        let msg = match serde_json::from_str::<Value>(line) {
            Ok(Value::Object(m)) => Up::Msg(m),
            _ => Up::Bad(crate::wire::clean(line, 200)),
        };
        if up.send(msg).is_err() {
            return;
        }
    }
}
