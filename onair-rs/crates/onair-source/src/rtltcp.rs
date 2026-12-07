// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! rtl_tcp client: an RTL-SDR (or another radio behind an rtl_tcp-compatible
//! server) over the network.
//!
//! Protocol: on connect the server sends 12 bytes, a 4-character magic
//! ("RTL0"; other servers use their own), the tuner type and the number of
//! tuner gains (big-endian u32 each), then streams unsigned 8-bit IQ without
//! end. Commands are 5 bytes: a command byte and a big-endian u32 parameter.
//!
//! A background thread reads the socket into a bounded queue (the oldest
//! samples are dropped and counted when it is full), so `read` never waits.
//! When the connection drops, the thread reconnects with back-off and sends
//! all settings again; `read` returns `Error::Device` while it is down.

use onair_core::{Complex32, Error, Hz, Result, Source};
use std::collections::VecDeque;
use std::io::{ErrorKind, Read, Write};
use std::net::{Shutdown, SocketAddr, TcpStream, ToSocketAddrs};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// rtl_tcp command bytes.
pub mod cmd {
    pub const FREQ: u8 = 0x01;
    pub const SAMPLE_RATE: u8 = 0x02;
    /// 0 = automatic tuner gain, 1 = manual.
    pub const GAIN_MODE: u8 = 0x03;
    /// Tuner gain in tenths of a dB.
    pub const GAIN: u8 = 0x04;
    pub const PPM: u8 = 0x05;
    pub const IF_GAIN: u8 = 0x06;
    pub const TEST_MODE: u8 = 0x07;
    /// RTL2832 digital AGC on / off.
    pub const AGC: u8 = 0x08;
    pub const DIRECT_SAMPLING: u8 = 0x09;
    pub const OFFSET_TUNING: u8 = 0x0a;
    pub const GAIN_INDEX: u8 = 0x0d;
    pub const BIAS_TEE: u8 = 0x0e;
}

/// The 5 bytes of a command.
pub fn command_bytes(cmd: u8, value: u32) -> [u8; 5] {
    let v = value.to_be_bytes();
    [cmd, v[0], v[1], v[2], v[3]]
}

/// The server's greeting.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Greeting {
    /// "RTL0" for librtlsdr's rtl_tcp.
    pub magic: String,
    /// 1 E4000, 2 FC0012, 3 FC0013, 4 FC2580, 5 R820T, 6 R828D, 0 unknown.
    pub tuner: u32,
    pub gain_count: u32,
}

impl Greeting {
    /// Parses the 12-byte greeting. The magic must be 4 printable ASCII letters or digits.
    pub fn parse(b: &[u8]) -> Option<Greeting> {
        let b: &[u8; 12] = b.get(..12)?.try_into().ok()?;
        if !b[..4].iter().all(u8::is_ascii_alphanumeric) {
            return None;
        }
        Some(Greeting {
            magic: String::from_utf8_lossy(&b[..4]).into_owned(),
            tuner: u32::from_be_bytes([b[4], b[5], b[6], b[7]]),
            gain_count: u32::from_be_bytes([b[8], b[9], b[10], b[11]]),
        })
    }

    pub fn tuner_name(&self) -> &'static str {
        match self.tuner {
            1 => "E4000",
            2 => "FC0012",
            3 => "FC0013",
            4 => "FC2580",
            5 => "R820T",
            6 => "R828D",
            _ => "unknown tuner",
        }
    }
}

const fn build_lut() -> [f32; 256] {
    let mut t = [0f32; 256];
    let mut i = 0;
    while i < 256 {
        t[i] = (i as f32 - 127.4) / 128.0;
        i += 1;
    }
    t
}

/// Unsigned 8-bit rtl_tcp sample to float.
pub static U8_LUT: [f32; 256] = build_lut();

/// Connection and buffer settings.
#[derive(Debug, Clone, PartialEq)]
pub struct RtlTcpConfig {
    pub sample_rate: u32,
    pub center: Hz,
    /// Tuner gain in dB, None for automatic gain.
    pub gain: Option<f32>,
    /// Frequency correction in ppm.
    pub ppm: i32,
    /// Capacity of the sample queue between the network thread and `read`.
    pub buffer_samples: usize,
    pub connect_timeout: Duration,
    /// No samples for this long: the connection is taken as lost.
    pub stall_timeout: Duration,
    /// Longest wait between reconnect attempts (starts at 250 ms, doubles).
    pub max_backoff: Duration,
}

impl Default for RtlTcpConfig {
    fn default() -> Self {
        RtlTcpConfig {
            sample_rate: 2_400_000,
            center: 100e6,
            gain: None,
            ppm: 0,
            buffer_samples: 1 << 21,
            connect_timeout: Duration::from_secs(5),
            stall_timeout: Duration::from_secs(5),
            max_backoff: Duration::from_secs(5),
        }
    }
}

/// The settings that are sent again after a reconnect.
#[derive(Debug, Clone, Copy)]
struct Settings {
    rate: u32,
    freq: u32,
    /// Tenths of a dB, None = automatic.
    gain: Option<u32>,
    ppm: i32,
    agc: bool,
    bias_tee: bool,
}

impl Settings {
    fn commands(&self) -> Vec<[u8; 5]> {
        let mut c = vec![
            command_bytes(cmd::SAMPLE_RATE, self.rate),
            command_bytes(cmd::FREQ, self.freq),
            command_bytes(cmd::PPM, self.ppm as u32),
            command_bytes(cmd::GAIN_MODE, u32::from(self.gain.is_some())),
        ];
        if let Some(g) = self.gain {
            c.push(command_bytes(cmd::GAIN, g));
        }
        c.push(command_bytes(cmd::AGC, u32::from(self.agc)));
        if self.bias_tee {
            c.push(command_bytes(cmd::BIAS_TEE, 1));
        }
        c
    }
}

enum Link {
    Connected(Greeting),
    Down(String),
}

struct Shared {
    addr: String,
    cfg: RtlTcpConfig,
    queue: Mutex<VecDeque<Complex32>>,
    dropped: AtomicU64,
    link: Mutex<Link>,
    /// The socket, for commands (a clone of the reader's).
    ctrl: Mutex<Option<TcpStream>>,
    settings: Mutex<Settings>,
    stop: AtomicBool,
}

/// A poisoned lock only means another thread panicked while holding it; the data is still usable.
fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

impl Shared {
    fn set_down(&self, why: String) {
        log::warn!("rtl_tcp {}: {why}", self.addr);
        *lock(&self.link) = Link::Down(why);
        *lock(&self.ctrl) = None;
    }

    fn send_raw(&self, bytes: &[u8]) -> std::result::Result<(), String> {
        let mut g = lock(&self.ctrl);
        match g.as_mut() {
            Some(s) => s
                .write_all(bytes)
                .map_err(|e| format!("sending a command failed: {e}")),
            None => Err(match &*lock(&self.link) {
                Link::Down(w) => format!("not connected ({w})"),
                Link::Connected(_) => "not connected".into(),
            }),
        }
    }

    /// Sends a command; one more try after a short wait if it fails.
    fn send(&self, bytes: &[u8]) -> Result<()> {
        match self.send_raw(bytes) {
            Ok(()) => Ok(()),
            Err(first) => {
                log::debug!("rtl_tcp {}: {first}, trying once more", self.addr);
                std::thread::sleep(Duration::from_millis(100));
                self.send_raw(bytes)
                    .map_err(|e| Error::Device(format!("rtl_tcp {}: {e}", self.addr)))
            }
        }
    }

    /// Sends every setting (after a connect).
    fn replay(&self) -> std::result::Result<(), String> {
        let s = *lock(&self.settings);
        let bytes: Vec<u8> = s.commands().concat();
        self.send_raw(&bytes)
    }

    fn push(&self, samples: &[Complex32]) {
        let cap = self.cfg.buffer_samples.max(1);
        let samples = if samples.len() > cap {
            self.dropped
                .fetch_add((samples.len() - cap) as u64, Ordering::Relaxed);
            &samples[samples.len() - cap..]
        } else {
            samples
        };
        let mut q = lock(&self.queue);
        let over = (q.len() + samples.len()).saturating_sub(cap);
        if over > 0 {
            q.drain(..over);
            self.dropped.fetch_add(over as u64, Ordering::Relaxed);
        }
        q.extend(samples.iter().copied());
    }

    fn sleep_unless_stopped(&self, d: Duration) {
        let until = Instant::now() + d;
        while !self.stop.load(Ordering::Relaxed) {
            let now = Instant::now();
            if now >= until {
                break;
            }
            std::thread::sleep((until - now).min(Duration::from_millis(50)));
        }
    }
}

fn resolve(addr: &str) -> std::result::Result<Vec<SocketAddr>, String> {
    let v: Vec<SocketAddr> = addr
        .to_socket_addrs()
        .map_err(|e| format!("cannot resolve {addr}: {e}"))?
        .collect();
    if v.is_empty() {
        return Err(format!("cannot resolve {addr}"));
    }
    Ok(v)
}

/// Connects and reads the greeting.
fn connect_once(
    addr: &str,
    timeout: Duration,
) -> std::result::Result<(TcpStream, Greeting), String> {
    let mut last = String::from("no address");
    for sa in resolve(addr)? {
        match TcpStream::connect_timeout(&sa, timeout) {
            Ok(mut s) => {
                let _ = s.set_nodelay(true);
                s.set_read_timeout(Some(timeout))
                    .map_err(|e| e.to_string())?;
                let mut hdr = [0u8; 12];
                s.read_exact(&mut hdr).map_err(|e| {
                    format!(
                        "connected but no greeting came (another client may have the server): {e}"
                    )
                })?;
                let g = Greeting::parse(&hdr)
                    .ok_or_else(|| "the server did not greet like rtl_tcp".to_string())?;
                return Ok((s, g));
            }
            Err(e) => last = format!("cannot connect to {sa}: {e}"),
        }
    }
    Err(last)
}

/// Reads samples until the connection fails or `stop` is set. Returns why it ended.
fn stream_loop(sh: &Shared, mut s: TcpStream) -> String {
    if let Err(e) = s.set_read_timeout(Some(Duration::from_millis(100))) {
        return format!("socket error: {e}");
    }
    let mut buf = vec![0u8; 1 << 18];
    let mut conv: Vec<Complex32> = Vec::with_capacity(buf.len() / 2);
    let mut carry: Option<u8> = None;
    let mut last_data = Instant::now();
    while !sh.stop.load(Ordering::Relaxed) {
        let start = usize::from(carry.is_some());
        if let Some(c) = carry {
            buf[0] = c;
        }
        match s.read(&mut buf[start..]) {
            Ok(0) => return "the server closed the connection".into(),
            Ok(n) => {
                last_data = Instant::now();
                let mut len = start + n;
                carry = None;
                if len % 2 == 1 {
                    carry = Some(buf[len - 1]);
                    len -= 1;
                }
                conv.clear();
                conv.extend(
                    buf[..len].chunks_exact(2).map(|p| {
                        Complex32::new(U8_LUT[usize::from(p[0])], U8_LUT[usize::from(p[1])])
                    }),
                );
                sh.push(&conv);
            }
            Err(e)
                if matches!(
                    e.kind(),
                    ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted
                ) =>
            {
                if last_data.elapsed() > sh.cfg.stall_timeout {
                    return format!("no samples for {:.1} s", sh.cfg.stall_timeout.as_secs_f32());
                }
            }
            Err(e) => return format!("connection lost: {e}"),
        }
    }
    "stopped".into()
}

fn run(sh: Arc<Shared>, mut first: Option<TcpStream>) {
    let min_backoff = Duration::from_millis(250);
    let mut backoff = min_backoff;
    while !sh.stop.load(Ordering::Relaxed) {
        let stream = match first.take() {
            Some(s) => Some(s),
            None => match connect_once(&sh.addr, sh.cfg.connect_timeout) {
                Ok((s, g)) => match s.try_clone() {
                    Ok(c) => {
                        log::info!(
                            "rtl_tcp {}: reconnected ({}, {})",
                            sh.addr,
                            g.magic,
                            g.tuner_name()
                        );
                        *lock(&sh.ctrl) = Some(c);
                        *lock(&sh.link) = Link::Connected(g);
                        match sh.replay() {
                            Ok(()) => Some(s),
                            Err(e) => {
                                sh.set_down(e);
                                None
                            }
                        }
                    }
                    Err(e) => {
                        sh.set_down(format!("socket error: {e}"));
                        None
                    }
                },
                Err(e) => {
                    sh.set_down(e);
                    None
                }
            },
        };
        if let Some(s) = stream {
            backoff = min_backoff;
            let why = stream_loop(&sh, s);
            if sh.stop.load(Ordering::Relaxed) {
                break;
            }
            sh.set_down(why);
        }
        sh.sleep_unless_stopped(backoff);
        backoff = (backoff * 2).min(sh.cfg.max_backoff.max(min_backoff));
    }
}

/// An rtl_tcp server as a sample source.
pub struct RtlTcpSource {
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
}

impl RtlTcpSource {
    /// Connects to `host:port` with the default settings (2.4 Msps, 100 MHz, automatic gain).
    pub fn connect(host: &str, port: u16) -> Result<Self> {
        Self::connect_with(host, port, RtlTcpConfig::default())
    }

    /// Connects, sends the settings and starts the network thread. Fails if
    /// the first connection fails; later drops are handled by reconnecting.
    pub fn connect_with(host: &str, port: u16, cfg: RtlTcpConfig) -> Result<Self> {
        let addr = if host.contains(':') && !host.starts_with('[') {
            format!("[{host}]:{port}")
        } else {
            format!("{host}:{port}")
        };
        let (stream, greeting) = connect_once(&addr, cfg.connect_timeout)
            .map_err(|e| Error::Device(format!("rtl_tcp {addr}: {e}")))?;
        log::info!(
            "rtl_tcp {addr}: connected ({}, {}, {} gains)",
            greeting.magic,
            greeting.tuner_name(),
            greeting.gain_count
        );
        let settings = Settings {
            rate: cfg.sample_rate,
            freq: freq_u32(cfg.center),
            gain: cfg.gain.map(gain_tenths),
            ppm: cfg.ppm,
            agc: false,
            bias_tee: false,
        };
        let ctrl = stream.try_clone()?;
        let shared = Arc::new(Shared {
            addr,
            queue: Mutex::new(VecDeque::with_capacity(
                cfg.buffer_samples.clamp(1, 1 << 22),
            )),
            cfg,
            dropped: AtomicU64::new(0),
            link: Mutex::new(Link::Connected(greeting)),
            ctrl: Mutex::new(Some(ctrl)),
            settings: Mutex::new(settings),
            stop: AtomicBool::new(false),
        });
        shared
            .replay()
            .map_err(|e| Error::Device(format!("rtl_tcp {}: {e}", shared.addr)))?;
        let sh = Arc::clone(&shared);
        let thread = std::thread::Builder::new()
            .name("rtl_tcp".into())
            .spawn(move || run(sh, Some(stream)))?;
        Ok(RtlTcpSource {
            shared,
            thread: Some(thread),
        })
    }

    /// Samples dropped because `read` did not keep up.
    pub fn dropped_samples(&self) -> u64 {
        self.shared.dropped.load(Ordering::Relaxed)
    }

    pub fn is_connected(&self) -> bool {
        matches!(*lock(&self.shared.link), Link::Connected(_))
    }

    /// The greeting of the current connection.
    pub fn greeting(&self) -> Option<Greeting> {
        match &*lock(&self.shared.link) {
            Link::Connected(g) => Some(g.clone()),
            Link::Down(_) => None,
        }
    }

    /// Samples waiting in the queue.
    pub fn buffered(&self) -> usize {
        lock(&self.shared.queue).len()
    }

    fn update(&self, f: impl FnOnce(&mut Settings), bytes: &[u8]) -> Result<()> {
        f(&mut lock(&self.shared.settings));
        self.shared.send(bytes)
    }

    /// Asks for a new sample rate. Returns the rate asked for. The queue is
    /// emptied, so `read` gives no samples of the old rate.
    pub fn set_sample_rate(&mut self, rate: f64) -> Result<f64> {
        if !(rate.is_finite() && rate >= 1.0 && rate <= f64::from(u32::MAX)) {
            return Err(Error::Device(format!("rtl_tcp: bad sample rate {rate}")));
        }
        let r = rate.round() as u32;
        self.update(|s| s.rate = r, &command_bytes(cmd::SAMPLE_RATE, r))?;
        lock(&self.shared.queue).clear();
        Ok(f64::from(r))
    }

    pub fn set_ppm(&mut self, ppm: i32) -> Result<()> {
        self.update(|s| s.ppm = ppm, &command_bytes(cmd::PPM, ppm as u32))
    }

    /// The RTL2832's own digital AGC (OnAir runs its own; off by default).
    pub fn set_rtl_agc(&mut self, on: bool) -> Result<()> {
        self.update(|s| s.agc = on, &command_bytes(cmd::AGC, u32::from(on)))
    }

    /// Antenna power (RTL-SDR Blog servers; others ignore it).
    pub fn set_bias_tee(&mut self, on: bool) -> Result<()> {
        self.update(
            |s| s.bias_tee = on,
            &command_bytes(cmd::BIAS_TEE, u32::from(on)),
        )
    }
}

fn freq_u32(f: Hz) -> u32 {
    if f.is_finite() {
        f.round().clamp(0.0, f64::from(u32::MAX)) as u32
    } else {
        0
    }
}

fn gain_tenths(db: f32) -> u32 {
    if db.is_finite() {
        (db * 10.0).round().clamp(0.0, 1000.0) as u32
    } else {
        0
    }
}

impl Source for RtlTcpSource {
    fn sample_rate(&self) -> f64 {
        f64::from(lock(&self.shared.settings).rate)
    }

    fn center_frequency(&self) -> Hz {
        f64::from(lock(&self.shared.settings).freq)
    }

    /// The protocol takes the frequency as u32 Hz: it is cut to 0 .. 4.29 GHz.
    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        let hz = freq_u32(f);
        self.update(|s| s.freq = hz, &command_bytes(cmd::FREQ, hz))?;
        Ok(f64::from(hz))
    }

    fn set_gain(&mut self, db: Option<f32>) -> Result<()> {
        match db {
            None => self.update(|s| s.gain = None, &command_bytes(cmd::GAIN_MODE, 0)),
            Some(db) => {
                let t = gain_tenths(db);
                let mut b = command_bytes(cmd::GAIN_MODE, 1).to_vec();
                b.extend_from_slice(&command_bytes(cmd::GAIN, t));
                self.update(|s| s.gain = Some(t), &b)
            }
        }
    }

    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        let n = {
            let mut q = lock(&self.shared.queue);
            let n = q.len().min(out.len());
            for (o, s) in out.iter_mut().zip(q.drain(..n)) {
                *o = s;
            }
            n
        };
        if n == 0
            && let Link::Down(why) = &*lock(&self.shared.link)
        {
            return Err(Error::Device(format!(
                "rtl_tcp {}: {why}; reconnecting",
                self.shared.addr
            )));
        }
        Ok(n)
    }

    fn is_realtime(&self) -> bool {
        true
    }

    fn describe(&self) -> String {
        match &*lock(&self.shared.link) {
            Link::Connected(g) => format!(
                "rtl_tcp {} ({}, {})",
                self.shared.addr,
                g.magic,
                g.tuner_name()
            ),
            Link::Down(w) => format!("rtl_tcp {} (disconnected: {w})", self.shared.addr),
        }
    }
}

impl Drop for RtlTcpSource {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::Relaxed);
        if let Some(s) = lock(&self.shared.ctrl).as_ref() {
            if lock(&self.shared.settings).bias_tee {
                let mut w = s;
                let _ = w.write_all(&command_bytes(cmd::BIAS_TEE, 0)); // antenna power off
            }
            let _ = s.shutdown(Shutdown::Both);
        }
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn greeting_and_commands() {
        let mut h = b"RTL0".to_vec();
        h.extend(5u32.to_be_bytes());
        h.extend(29u32.to_be_bytes());
        let g = Greeting::parse(&h).unwrap();
        assert_eq!(g.magic, "RTL0");
        assert_eq!(g.tuner_name(), "R820T");
        assert_eq!(g.gain_count, 29);
        assert!(Greeting::parse(&h[..11]).is_none());
        assert!(Greeting::parse(b"\0\0\0\0\0\0\0\0\0\0\0\0").is_none());
        assert_eq!(
            command_bytes(cmd::FREQ, 100_000_000),
            [1, 0x05, 0xF5, 0xE1, 0x00]
        );
        assert!((U8_LUT[0] + 0.9953).abs() < 1e-3);
        assert!((U8_LUT[255] - 0.9969).abs() < 1e-3);
        assert_eq!(freq_u32(-5.0), 0);
        assert_eq!(freq_u32(1e12), u32::MAX);
        assert_eq!(freq_u32(f64::NAN), 0);
        assert_eq!(gain_tenths(49.6), 496);
    }
}
