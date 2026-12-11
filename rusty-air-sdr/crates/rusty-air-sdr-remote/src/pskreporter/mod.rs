// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! PSK Reporter reception reports (C++ `core/src/net/pskreporter.cpp`):
//! IPFIX over UDP to report.pskreporter.info:4739
//! (<https://pskreporter.info/pskdev.html>).
//!
//! The encoder, the decoder and the batcher are pure. [`PskReporter`] is a
//! [`DecodeSink`] with its own sender thread. It is off until the user turns
//! it on, because spots are public and need the user's own amateur callsign
//! and locator.

use crate::bridge::DecodeSink;
use crate::policy::Event;
use rusty_air_sdr_core::Decode;
use std::net::UdpSocket;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

mod ipfix;
mod reporter;

pub use ipfix::{decode_packet, encode_packet, sends_in_text, valid_callsign, valid_locator};
#[cfg(test)]
use reporter::lock;
pub use reporter::spot_of;

/// A datagram stays below this size.
pub const MAX_PACKET: usize = 1024;
pub const SENDER_TEMPLATE_ID: u16 = 0x9993;
pub const RECEIVER_TEMPLATE_ID: u16 = 0x9992;
/// Most spots that wait; more are dropped.
const MAX_PENDING: usize = 2000;

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Receiver {
    pub call: String,
    pub locator: String,
    pub software: String,
    pub antenna: String,
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Spot {
    /// The transmitting station.
    pub call: String,
    /// Its locator when the message has one ("" otherwise).
    pub locator: String,
    /// ADIF mode: FT8, FT4, WSPR, JT65...
    pub mode: String,
    /// RF frequency (dial + audio), Hz.
    pub freq_hz: u32,
    /// dB, -128..=127.
    pub snr: i32,
    /// Unix seconds.
    pub time: i64,
}

/// What [`decode_packet`] reads.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Decoded {
    pub rx: Receiver,
    pub spots: Vec<Spot>,
    pub seq: u32,
    pub stream_id: u32,
    pub time: i64,
    pub has_templates: bool,
}

/// Collects spots: the same sender, mode and band (100 kHz cells) in the
/// dedupe time is kept once; a batch is due when full or after the interval.
#[derive(Debug, Clone)]
pub struct Batcher {
    interval: i64,
    max: usize,
    dedupe: i64,
    v: Vec<Spot>,
    seen: Vec<(String, i64)>,
    last: i64,
}

/// The settings.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct PskConfig {
    pub on: bool,
    pub call: String,
    pub locator: String,
    pub antenna: String,
    pub host: String,
    pub port: u16,
}

/// The state.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PskStatus {
    pub active: bool,
    pub spots_sent: u64,
    pub packets: u64,
    pub duplicates: u64,
    /// Unix seconds, 0: never.
    pub last_send: i64,
    pub state: String,
    pub last_error: String,
}

type SendFn = Box<dyn FnMut(&[u8]) -> bool + Send>;

struct Inner {
    cfg: PskConfig,
    st: PskStatus,
    bat: Batcher,
    quit: bool,
    seq: u32,
    stream_id: u32,
    with_templates: u32,
    last_templates: i64,
    sock: Option<(UdpSocket, String)>,
    test_send: Option<SendFn>,
}

struct Shared {
    m: Mutex<Inner>,
    cv: Condvar,
    want: AtomicBool,
}

/// The PSK Reporter output. Add it to a bridge as a [`DecodeSink`].
pub struct PskReporter {
    sh: Arc<Shared>,
    th: Mutex<Option<JoinHandle<()>>>,
}

#[cfg(test)]
mod tests;
