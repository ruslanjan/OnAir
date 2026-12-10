// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The data feeds (C++ `core/src/net/feeds.cpp`): decodes out to other
//! programs in their usual formats.
//!
//! | Feed | Transport | Default |
//! |---|---|---|
//! | SBS-1 (ADS-B) | TCP server | 30003 |
//! | Beast (ADS-B, needs the frame bytes) | TCP server | 30005 |
//! | KISS (APRS / AX.25) | TCP server | 8001 |
//! | AIVDM (AIS) | UDP | 127.0.0.1:10110 |
//! | acarsdec JSON (ACARS) | UDP | 127.0.0.1:5550 |
//! | NMEA RMC + GGA (GNSS fixes) | UDP | 127.0.0.1:10111 |
//! | BLE JSON lines | UDP | 127.0.0.1:5620 |
//! | LoRa JSON lines | UDP | 127.0.0.1:5621 |
//! | APRS-IS IGate (uploads to the Internet) | TCP client | rotate.aprs2.net:14580 |
//!
//! All feeds are off by default. The TCP servers bind to 127.0.0.1 unless
//! `lan` is set. A slow client loses data (bounded queues), it never slows
//! the engine.

use crate::bridge::DecodeSink;
use crate::feeds_fmt as fmt;
use crate::net::{Handler, TcpServer};
use crate::policy::Event;
use crossbeam_channel::{Receiver, Sender, bounded};
use rusty_air_sdr_core::Decode;
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream, ToSocketAddrs, UdpSocket};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

mod deliver;
mod fanout;

use deliver::deliver;
pub use deliver::{acars_of, aprs_of, gnss_of, mode_s_of, raw_bytes};
pub(crate) use fanout::serve_fanout_stream;

/// The feeds, in status order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FeedId {
    Sbs,
    Beast,
    Kiss,
    Ais,
    Acars,
    Gnss,
    Ble,
    Lora,
    AprsIs,
}

pub const FEEDS: [FeedId; 9] = [
    FeedId::Sbs,
    FeedId::Beast,
    FeedId::Kiss,
    FeedId::Ais,
    FeedId::Acars,
    FeedId::Gnss,
    FeedId::Ble,
    FeedId::Lora,
    FeedId::AprsIs,
];

/// The feed settings.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct FeedConfig {
    pub sbs: bool,
    pub beast: bool,
    pub kiss: bool,
    pub ais: bool,
    pub acars: bool,
    pub gnss: bool,
    pub ble: bool,
    pub lora: bool,
    pub aprs_is: bool,
    /// The TCP servers listen on every address (else 127.0.0.1 only).
    pub lan: bool,
    pub sbs_port: u16,
    pub beast_port: u16,
    pub kiss_port: u16,
    /// UDP targets, "host:port".
    pub ais_to: String,
    pub acars_to: String,
    pub gnss_to: String,
    pub ble_to: String,
    pub lora_to: String,
    pub aprs_server: String,
    pub aprs_call: String,
    pub aprs_pass: String,
    /// The station name in the ACARS JSON.
    pub station: String,
}

/// The state of one feed.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct FeedStatus {
    pub active: bool,
    /// "off", "listening on 30003", "sending to ...", "needs a callsign", an error.
    pub state: String,
    pub clients: usize,
    pub sent: u64,
    pub dropped: u64,
}

// ---------------------------------------------------------------- TCP fan-out

/// Most blocks waiting for one TCP client; more are dropped.
const CLIENT_QUEUE: usize = 1024;

#[derive(Default)]
struct Fanout {
    clients: Mutex<Vec<Sender<Arc<Vec<u8>>>>>,
    sent: AtomicU64,
    dropped: AtomicU64,
}

// ---------------------------------------------------------------- the feeds

/// Most messages waiting for the feed thread; more are dropped.
pub const FEED_QUEUE: usize = 4096;

struct Udp {
    sock: UdpSocket,
    to: SocketAddr,
    sent: AtomicU64,
    err: Mutex<String>,
}

enum Out {
    Off,
    Tcp(TcpServer, Arc<Fanout>),
    Udp(Udp),
    Client(AprsIs),
    Failed(String),
}

struct Running {
    cfg: FeedConfig,
    outs: Vec<(FeedId, Out)>,
}

/// The feeds. Add it to a bridge as a [`DecodeSink`].
pub struct Feeds {
    tx: Mutex<Option<Sender<Arc<Event>>>>,
    run: Arc<Mutex<Option<Running>>>,
    worker: Mutex<Option<JoinHandle<()>>>,
    dropped: AtomicU64,
}

const LORA_MODES: &[&str] = &[
    "meshtastic",
    "meshcore",
    "lora_aprs",
    "meshcom",
    "lorawan",
    "lora_raw",
    "lorasat",
];

// ---------------------------------------------------------------- APRS-IS

/// The APRS-IS IGate client: it connects only while the feed is on, logs in
/// with the user's call sign and passcode, and sends the gated lines.
struct AprsIs {
    tx: Sender<String>,
    quit: Arc<AtomicBool>,
    state: Arc<Mutex<String>>,
    sent: Arc<AtomicU64>,
    dropped: Arc<AtomicU64>,
    th: Option<JoinHandle<()>>,
}

#[cfg(test)]
mod tests;
