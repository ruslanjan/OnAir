// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! "Share my radio": an rtl_tcp server that sends the engine's source IQ to
//! other programs (C++ `core/src/net/share_server.cpp`). OnAir, SDR++ or
//! SDR# connect to it as an rtl_tcp radio and get the samples at the source
//! rate as 8-bit IQ.
//!
//! The rtl_tcp protocol has no password: the server binds to 127.0.0.1
//! unless `lan` is set, and it is off by default. Client commands (set the
//! frequency or the gain) are obeyed only with `allow_control`.
//!
//! The engine side is [`ShareTap`]: it converts a block and offers it to each
//! client's bounded queue; a client that cannot keep up loses blocks (and
//! the bytes are counted), the engine never waits.

use crate::bridge::{Bridge, Control};
use crate::net::TcpServer;
use crossbeam_channel::{Sender, TrySendError, bounded};
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_engine::{Tap, TapCtx, TapEvent, TapMask};
use std::io::{Read, Write};
use std::net::TcpStream;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// The default port.
pub const DEFAULT_PORT: u16 = 1234;
/// Most clients at one time.
pub const MAX_CLIENTS: usize = 8;
/// Most bytes waiting for one client (about 2 s of 2 Msps).
pub const MAX_PENDING: usize = 8 << 20;

/// The settings.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct ShareConfig {
    pub on: bool,
    pub port: u16,
    pub lan: bool,
    /// Clients may set the frequency and the gain.
    pub allow_control: bool,
}

impl Default for ShareConfig {
    fn default() -> Self {
        ShareConfig {
            on: false,
            port: DEFAULT_PORT,
            lan: false,
            allow_control: false,
        }
    }
}

/// The 8-bit IQ of complex samples (rtl_tcp: 127.4 is zero).
pub fn to_u8(x: &[Complex32], out: &mut Vec<u8>) {
    out.clear();
    out.reserve(x.len() * 2);
    for s in x {
        for v in [s.re, s.im] {
            let b = (v * 128.0 + 127.4).round_ties_even();
            out.push(if b.is_nan() {
                127
            } else {
                b.clamp(0.0, 255.0) as u8
            });
        }
    }
}

/// The 12-byte greeting: "RTL0", tuner type 0 (not an RTL-SDR tuner: a
/// client then takes any rate), 0 gains.
pub const GREETING: [u8; 12] = *b"RTL0\0\0\0\0\0\0\0\0";

/// The client side of the share: what the tap offers goes to each client.
/// A client's queue and its count of waiting bytes.
type Client = (Sender<Arc<Vec<u8>>>, Arc<AtomicUsize>);

#[derive(Default)]
pub struct ShareHub {
    clients: Mutex<Vec<Client>>,
    n: AtomicUsize,
    sent: AtomicU64,
    dropped: AtomicU64,
    allow_control: AtomicBool,
    bridge: Mutex<Option<Arc<Bridge>>>,
    /// The rate of the source (the greeting cannot carry it).
    rate: Mutex<f64>,
}

impl ShareHub {
    /// Bytes sent to all clients.
    pub fn sent_bytes(&self) -> u64 {
        self.sent.load(Ordering::Relaxed)
    }

    /// Bytes thrown away because a client was slow.
    pub fn dropped_bytes(&self) -> u64 {
        self.dropped.load(Ordering::Relaxed)
    }

    /// Clients connected now.
    pub fn clients(&self) -> usize {
        self.n.load(Ordering::Relaxed)
    }

    /// The source rate the share sends (0 when not known yet).
    pub fn rate(&self) -> f64 {
        *self.rate.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Offer a source block. Never waits.
    pub fn offer(&self, x: &[Complex32]) {
        if self.n.load(Ordering::Relaxed) == 0 || x.is_empty() {
            return;
        }
        let Ok(cs) = self.clients.try_lock() else {
            return;
        };
        let mut b = Vec::new();
        to_u8(x, &mut b);
        let len = b.len();
        let b = Arc::new(b);
        for (tx, pending) in cs.iter() {
            if pending.load(Ordering::Relaxed) + len > MAX_PENDING {
                self.dropped.fetch_add(len as u64, Ordering::Relaxed);
                continue;
            }
            match tx.try_send(b.clone()) {
                Ok(()) => {
                    pending.fetch_add(len, Ordering::Relaxed);
                }
                Err(TrySendError::Full(_)) | Err(TrySendError::Disconnected(_)) => {
                    self.dropped.fetch_add(len as u64, Ordering::Relaxed);
                }
            }
        }
    }

    /// A 5-byte rtl_tcp command from a client: 0x01 frequency, 0x03 gain
    /// mode (0 automatic), 0x04 gain in tenths of a dB. Others are ignored.
    pub fn command(&self, cmd: u8, v: u32) {
        if !self.allow_control.load(Ordering::Relaxed) {
            return;
        }
        let Some(b) = self
            .bridge
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone()
        else {
            return;
        };
        let _ = match cmd {
            0x01 => b.set_frequency(f64::from(v)),
            0x03 if v == 0 => b.control(Control::Gain(None)),
            0x04 => b.control(Control::Gain(Some(v as i32 as f32 / 10.0))),
            _ => Ok(()),
        };
    }
}

fn serve_client(hub: &ShareHub, mut s: TcpStream, quit: &AtomicBool) {
    let (tx, rx) = bounded::<Arc<Vec<u8>>>(4096);
    let pending = Arc::new(AtomicUsize::new(0));
    let _ = s.set_write_timeout(Some(Duration::from_secs(5)));
    if s.write_all(&GREETING).is_err() {
        return;
    }
    hub.clients
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .push((tx, pending.clone()));
    hub.n.fetch_add(1, Ordering::AcqRel);
    let mut inb = [0u8; 5];
    let mut in_n = 0usize;
    let mut buf = [0u8; 256];
    'outer: while !quit.load(Ordering::Relaxed) {
        match rx.recv_timeout(Duration::from_millis(20)) {
            Ok(d) => {
                pending.fetch_sub(d.len(), Ordering::Relaxed);
                if s.write_all(&d).is_err() {
                    break;
                }
                hub.sent.fetch_add(d.len() as u64, Ordering::Relaxed);
            }
            Err(crossbeam_channel::RecvTimeoutError::Disconnected) => break,
            Err(_) => {}
        }
        if s.set_nonblocking(true).is_err() {
            break;
        }
        loop {
            match s.read(&mut buf) {
                Ok(0) => break 'outer,
                Ok(n) => {
                    for &c in &buf[..n] {
                        inb[in_n] = c;
                        in_n += 1;
                        if in_n == 5 {
                            in_n = 0;
                            hub.command(
                                inb[0],
                                u32::from_be_bytes([inb[1], inb[2], inb[3], inb[4]]),
                            );
                        }
                    }
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => break,
                Err(_) => break 'outer,
            }
        }
        if s.set_nonblocking(false).is_err() {
            break;
        }
    }
    hub.n.fetch_sub(1, Ordering::AcqRel);
    let mut cs = hub.clients.lock().unwrap_or_else(|e| e.into_inner());
    cs.retain(|(_, p)| !Arc::ptr_eq(p, &pending));
}

/// The tap that feeds a [`ShareHub`] (add it to the engine).
pub struct ShareTap(pub Arc<ShareHub>);

impl Tap for ShareTap {
    fn name(&self) -> &str {
        "net-share"
    }
    fn wants(&self) -> TapMask {
        TapMask::IQ | TapMask::STATE
    }
    fn event(&mut self, ev: &TapEvent<'_>, _ctx: &mut TapCtx) {
        match ev {
            TapEvent::Iq { samples, tuning } => {
                *self.0.rate.lock().unwrap_or_else(|e| e.into_inner()) = tuning.source_rate;
                self.0.offer(samples);
            }
            TapEvent::Tuned(t) => {
                *self.0.rate.lock().unwrap_or_else(|e| e.into_inner()) = t.source_rate;
            }
            _ => {}
        }
    }
}

/// The rtl_tcp share server.
pub struct ShareServer {
    pub hub: Arc<ShareHub>,
    cfg: ShareConfig,
    srv: Option<TcpServer>,
    last_error: String,
}

impl ShareServer {
    /// `bridge`: where client commands go (when allowed).
    pub fn new(bridge: Option<Arc<Bridge>>) -> ShareServer {
        let hub = Arc::new(ShareHub::default());
        *hub.bridge.lock().unwrap_or_else(|e| e.into_inner()) = bridge;
        ShareServer {
            hub,
            cfg: ShareConfig::default(),
            srv: None,
            last_error: String::new(),
        }
    }

    /// Apply the settings (restarts the listener when the port or the
    /// address changes).
    pub fn configure(&mut self, c: ShareConfig) -> Result<(), String> {
        self.hub
            .allow_control
            .store(c.allow_control, Ordering::Relaxed);
        let cur = self.srv.as_ref().map(|s| s.port());
        let restart = c.on != self.srv.is_some()
            || c.lan != self.cfg.lan
            || (c.port != self.cfg.port && Some(c.port) != cur);
        let old_port = self.cfg.port;
        self.cfg = c.clone();
        if !restart {
            self.cfg.port = old_port;
            return Ok(());
        }
        self.srv = None;
        self.last_error.clear();
        if !c.on {
            return Ok(());
        }
        let hub = self.hub.clone();
        let h: crate::net::Handler = Arc::new(move |s, _peer, quit| serve_client(&hub, s, quit));
        match TcpServer::start("share", c.lan, c.port, MAX_CLIENTS, None, h) {
            Ok(s) => {
                self.srv = Some(s);
                Ok(())
            }
            Err(e) => {
                self.last_error = e.to_string();
                Err(self.last_error.clone())
            }
        }
    }

    pub fn port(&self) -> Option<u16> {
        self.srv.as_ref().map(|s| s.port())
    }

    pub fn last_error(&self) -> &str {
        &self.last_error
    }

    pub fn config(&self) -> &ShareConfig {
        &self.cfg
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    #[test]
    fn conversion() {
        let mut o = Vec::new();
        to_u8(
            &[
                Complex32::new(0.0, 1.0),
                Complex32::new(-1.0, 2.0),
                Complex32::new(f32::NAN, 0.5),
            ],
            &mut o,
        );
        assert_eq!(o, [127, 255, 0, 255, 127, 191]);
    }

    #[test]
    fn serve_and_control() {
        let b = Arc::new(Bridge::default());
        let mut s = ShareServer::new(Some(b.clone()));
        s.configure(ShareConfig {
            on: true,
            port: 0,
            ..ShareConfig::default()
        })
        .unwrap();
        let port = s.port().unwrap();
        let mut c = TcpStream::connect(("127.0.0.1", port)).unwrap();
        c.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
        let mut g = [0u8; 12];
        c.read_exact(&mut g).unwrap();
        assert_eq!(&g, &GREETING);
        let t = Instant::now();
        while s.hub.clients() == 0 && t.elapsed() < Duration::from_secs(3) {
            std::thread::sleep(Duration::from_millis(5));
        }
        let mut tap = ShareTap(s.hub.clone());
        let tuning = rusty_air_sdr_engine::Tuning {
            mode: rusty_air_sdr_core::ModeId("fm"),
            center: 100e6,
            offset: 0.0,
            source_rate: 2.4e6,
            channel_rate: 48e3,
            dc_shift: 0.0,
        };
        let x = vec![Complex32::new(0.5, -0.5); 100];
        tap.event(
            &TapEvent::Iq {
                samples: &x,
                tuning: &tuning,
            },
            &mut TapCtx::default(),
        );
        let mut d = [0u8; 200];
        c.read_exact(&mut d).unwrap();
        assert!(d.chunks(2).all(|p| p == [191, 63]));
        assert_eq!(s.hub.rate(), 2.4e6);
        // commands are ignored without allow_control
        c.write_all(&[0x01, 0x05, 0xF5, 0xE1, 0x00]).unwrap();
        std::thread::sleep(Duration::from_millis(150));
        assert!(b.take_controls(10).is_empty());
        s.configure(ShareConfig {
            on: true,
            port,
            allow_control: true,
            ..ShareConfig::default()
        })
        .unwrap();
        assert_eq!(s.port(), Some(port), "only the switch changed: no restart");
        c.write_all(&[0x01, 0x05, 0xF5]).unwrap();
        c.write_all(&[0xE1, 0x00, 0x04, 0, 0, 1, 0x2C]).unwrap();
        let t = Instant::now();
        let mut got = Vec::new();
        while got.len() < 2 && t.elapsed() < Duration::from_secs(3) {
            got.extend(b.take_controls(10));
            std::thread::sleep(Duration::from_millis(10));
        }
        assert_eq!(got, [Control::Frequency(100e6), Control::Gain(Some(30.0))]);
        drop(c);
        let t = Instant::now();
        while s.hub.clients() > 0 && t.elapsed() < Duration::from_secs(3) {
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(s.hub.clients(), 0);
        s.configure(ShareConfig::default()).unwrap();
        assert!(s.port().is_none());
    }
}
