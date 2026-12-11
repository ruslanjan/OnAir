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

use crate::queue::{Cu8Converter, SampleQueue, lock};
use rusty_air_sdr_core::{Complex32, Error, Hz, Result, Source};
use std::io::{ErrorKind, Read, Write};
use std::net::{Shutdown, SocketAddr, TcpStream, ToSocketAddrs};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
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

mod client;

pub use client::command_bytes;
#[cfg(test)]
use client::{freq_u32, gain_tenths};

/// The server's greeting.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Greeting {
    /// "RTL0" for librtlsdr's rtl_tcp.
    pub magic: String,
    /// 1 E4000, 2 FC0012, 3 FC0013, 4 FC2580, 5 R820T, 6 R828D, 0 unknown.
    pub tuner: u32,
    pub gain_count: u32,
}

/// Unsigned 8-bit rtl_tcp sample to float.
pub use crate::queue::U8_LUT;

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
    /// Direct sampling sent to the server (None: the server's own choice).
    direct: Option<u32>,
    offset_tuning: bool,
}

enum Link {
    Connected(Greeting),
    Down(String),
}

struct Shared {
    addr: String,
    cfg: RtlTcpConfig,
    queue: SampleQueue,
    link: Mutex<Link>,
    /// The socket, for commands (a clone of the reader's).
    ctrl: Mutex<Option<TcpStream>>,
    settings: Mutex<Settings>,
    stop: AtomicBool,
}

/// An rtl_tcp server as a sample source.
pub struct RtlTcpSource {
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
}

#[cfg(test)]
mod tests;
