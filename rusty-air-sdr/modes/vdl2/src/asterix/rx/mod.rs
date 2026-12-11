// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ASTERIX receiver: ignores the IQ samples and reads surveillance data from a UDP port, a file (data blocks or a pcap capture) or the
//! built-in demo traffic. The samples only drive the clock: track ages and the demo run on it, and each call reads what has arrived.

use super::proto::*;
use rusty_air_sdr_core::{Complex32, Decode, Param, Receiver, Result, RxOutput, RxStatus, TableOut};
use std::collections::{BTreeMap, VecDeque};
use std::net::{Ipv4Addr, UdpSocket};

mod asterix_rx;
mod asterix_rx_receiver;
mod demo_block;

pub use demo_block::*;

pub const RATE: f64 = 48_000.0;
/// Files larger than this are refused.
const MAX_FILE: u64 = 128 << 20;
const MAX_TRACKS: usize = 2000;
const TRAIL: usize = 40;
/// Decodes per call at most (the rest of a file waits for the next call).
const MAX_DECODES: usize = 500;
/// Datagrams read per call at most.
const MAX_DATAGRAMS: usize = 256;
const DEFAULT_ORIGIN: (f64, f64) = (54.687, 25.28);

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Input {
    Udp,
    File,
    Demo,
    Direct,
}

#[derive(Clone, Debug, Default)]
struct Track {
    t: Target,
    pos: Option<(f64, f64)>,
    /// The position came as WGS-84 (not converted from polar / Cartesian).
    reported: bool,
    trail: VecDeque<(f64, f64)>,
    reports: u64,
    last: f64,
}

#[derive(Clone, Debug, Default)]
struct Source {
    per_cat: [u64; 3],
    reports: u64,
    last: f64,
}

/// The demo aircraft: (radius NM, start bearing, GS kt, FL, vrate, callsign, address, squawk, clockwise).
type DemoAc = (f64, f64, f64, f64, f64, &'static str, u32, u32, bool);
const RADAR_AC: [DemoAc; 5] = [
    (
        28.0, 10.0, 200.0, 120.0, 1200.0, "SAS4321", 0x4A1B2C, 2301, true,
    ),
    (
        45.0, 100.0, 250.0, 240.0, 0.0, "RYR58NK", 0x4CA7B1, 4521, true,
    ),
    (
        62.0, 200.0, 430.0, 330.0, 0.0, "DLH7PA", 0x3C65A1, 1234, false,
    ),
    (
        75.0, 280.0, 450.0, 370.0, -800.0, "BAW88Z", 0x400F3A, 7001, true,
    ),
    (
        90.0, 330.0, 470.0, 390.0, 0.0, "AFR1141", 0x3944C8, 5567, false,
    ),
];
const ADSB_AC: [DemoAc; 6] = [
    (
        20.0, 40.0, 160.0, 45.0, 2000.0, "WZZ1432", 0x471F2A, 0, true,
    ),
    (38.0, 80.0, 230.0, 180.0, 0.0, "FIN7CE", 0x461E40, 0, false),
    (55.0, 150.0, 300.0, 280.0, 0.0, "LOT3AW", 0x48AD0B, 0, true),
    (70.0, 220.0, 440.0, 340.0, 0.0, "UAE77", 0x896A11, 0, false),
    (
        82.0, 300.0, 460.0, 360.0, 500.0, "KLM1823", 0x484A21, 0, true,
    ),
    (100.0, 20.0, 480.0, 410.0, 0.0, "SIA321", 0x76CD0E, 0, false),
];
const TRACK_AC: [DemoAc; 5] = [
    (33.0, 0.0, 190.0, 100.0, 0.0, "TVS3FD", 0, 3711, false),
    (50.0, 120.0, 260.0, 220.0, -1500.0, "EZY91", 0, 5201, true),
    (66.0, 190.0, 420.0, 310.0, 0.0, "ITY540", 0, 2000, false),
    (80.0, 250.0, 450.0, 350.0, 0.0, "QTR9", 0, 1000, true),
    (95.0, 340.0, 470.0, 400.0, 0.0, "ETH715", 0, 6314, true),
];

enum FileData {
    /// A stream of data blocks and the read position.
    Raw(Vec<u8>, usize),
    /// pcap UDP payloads.
    Datagrams(VecDeque<Vec<u8>>, usize),
}

pub struct AsterixRx {
    samples: u64,
    tracks: BTreeMap<u64, Track>,
    sources: BTreeMap<u32, Source>,
    stats: BlockStats,
    origin: Option<(f64, f64)>,
    max_age: f64,
    // UDP
    udp_port: u16,
    udp_lan: bool,
    udp_group: String,
    sock: Option<UdpSocket>,
    udp_buf: Vec<u8>,
    datagrams: u64,
    bytes: u64,
    // file
    file_path: String,
    file: Option<FileData>,
    file_total: usize,
    // demo
    demo: bool,
    demo_start: u64,
    demo_next: u64,
    next_table: u64,
    no_identity: u64,
    decodes: u64,
    error: String,
}
