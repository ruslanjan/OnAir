// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! PACTOR-I monitor receiver (port of core/src/pactor/pactor_rx.cpp). Experimental, receive only.
//!
//! Complex baseband at 12 kHz (the dial at 0 Hz) becomes 8 kHz upper sideband audio. A 4096-point spectrum every
//! 2048 samples looks for two tones 200 Hz apart (anywhere 150 .. 3600 Hz); a stable pair is locked. The energy of
//! the two tones every millisecond gives the bursts. Every burst is walked from its start: at each position a packet
//! (100 baud, 96 bits, or 200 baud, 192 bits; timing offsets of +-30 ms in 1 ms steps; both tone polarities) is
//! accepted when its CRC-16 passes; otherwise a 12-bit control signal (CS1 .. CS4, one bit error allowed) is accepted
//! when the rest of the burst is a packet or nothing. Packets that fail are kept as soft bits and added to the next
//! copy (memory ARQ). Identical packets are marked as repeats.

use super::proto::{self, Packet};
use num_complex::Complex64 as Cd;
use rusty_air_sdr_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use rusty_air_sdr_mode_fldigi::common::UsbFront;
use rusty_air_sdr_mode_hfutil::common::{clean, level_db, push_text};
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

pub const ID: ModeId = ModeId("pactor_i");
pub const RATE: f64 = 12_000.0;

const FS: f64 = 8000.0;
const RING_N: usize = 1 << 16;
const MASK: i64 = RING_N as i64 - 1;
const FFT_N: usize = 4096;
const FFT_HOP: i64 = 2048;
const HOP: i64 = 8;
const BIT_SLOW: i64 = 80;
const BIT_FAST: i64 = 40;
const PKT_SAMPLES: i64 = 7680;
const CS_SAMPLES: i64 = 960;
const SEARCH: i64 = 30;
const FRAMES_MAX: usize = 300;
const STATIONS_MAX: usize = 60;

fn looks_like_call(t: &str) -> bool {
    let b = t.as_bytes();
    if b.len() < 4 || b.len() > 8 {
        return false;
    }
    let mut i = 0;
    let mut pre = 0;
    while i < b.len() && (b[i].is_ascii_uppercase() || b[i].is_ascii_digit()) && pre < 3 {
        if b[i].is_ascii_digit() && pre > 0 {
            break;
        }
        i += 1;
        pre += 1;
    }
    if i == 0 || i >= b.len() || !b[i].is_ascii_digit() {
        return false;
    }
    i += 1;
    let mut suf = 0;
    while i < b.len() && b[i].is_ascii_uppercase() {
        i += 1;
        suf += 1;
    }
    i == b.len() && (1..=3).contains(&suf)
}

#[derive(Clone, Debug, Default)]
struct FrameLog {
    time_sec: f64,
    kind: String,
    baud: u32,
    header: Option<u8>,
    count: Option<u8>,
    huffman: bool,
    break_in: bool,
    crc_ok: bool,
    mem_arq: bool,
    repeat: bool,
    fec: bool,
    inverted: bool,
    sender: u8,
    text: String,
    hex: String,
    snr_db: f32,
}

#[derive(Clone, Debug)]
struct Station {
    call: String,
    count: u64,
    how: &'static str,
}

struct PktHit {
    p: Packet,
    pos: i64,
    fast: bool,
    inverted: bool,
    snr: f32,
}

#[derive(Default)]
struct CsHit {
    n: usize,
    dist: u32,
    pos: i64,
    inverted: bool,
}

pub struct Pactor1Receiver {
    usb: UsbFront,
    aud: Vec<f32>,
    fft: Arc<dyn Fft<f64>>,
    ring: Vec<f32>,
    win: Vec<f64>,
    na: i64,
    level: f32,
    // tone pair
    locked: bool,
    lock_low: f64,
    cand_low: f64,
    cand_cnt: u32,
    last_activity: i64,
    last_snr: f32,
    // envelope
    oh: Cd,
    ol: Cd,
    wh: Cd,
    wl: Cd,
    zh: Cd,
    zl: Cd,
    hist_h: [Cd; 4],
    hist_l: [Cd; 4],
    hist_n: usize,
    floor_e: f64,
    collect: Option<Vec<f64>>,
    on: bool,
    burst_start: i64,
    last_on: i64,
    off_cnt: u32,
    // region prefix sums
    r0: i64,
    ph: Vec<Cd>,
    pl: Vec<Cd>,
    // results
    frames: Vec<FrameLog>,
    stations: Vec<Station>,
    ok_pk: u64,
    bad_pk: u64,
    cs_count: u64,
    mem_saves: u64,
    repeats: u64,
    changeovers: u64,
    connects: u64,
    fec_mode: bool,
    sender: u8,
    last_text_sender: u8,
    last_frame_sec: f64,
    have_last: bool,
    last_key: Vec<u8>,
    last_pkt_time: f64,
    cs_since_last: bool,
    no_cs_run: u32,
    bad_soft: Vec<f32>,
    bad_time: f64,
    // pending output
    out_decodes: Vec<Decode>,
    out_text: String,
    changed: bool,
}

impl Default for Pactor1Receiver {
    fn default() -> Self {
        Self::new()
    }
}

mod pactor1_receiver;
mod pactor1_receiver_add_station;
