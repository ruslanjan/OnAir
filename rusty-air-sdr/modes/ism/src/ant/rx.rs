// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ANT+ sensor monitor: a 650 kHz low-pass at 4 samples per bit, an FM discriminator smoothed over a bit, sync search by soft
//! correlation with the preamble and the ANT+ marker (or an alternating run for other networks), the widest eye over the known
//! bits, the 17 bytes, the CRC, then the profile pages and a table of sensors. Port of core/src/ant/ant_rx.cpp without the
//! telemetry history views and the saved sessions.

use super::proto::{self, FRAME_BYTES, Frame};
use crate::util::{Ddc, lowpass};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::collections::VecDeque;
use std::f64::consts::PI;

const OUT: f64 = 4e6; // demodulator rate: 4 samples per bit
const SPS: usize = 4;
const MEAN: usize = 24 * SPS; // the running mean the bits are sliced against: preamble and marker
const FRAME_BITS: i64 = FRAME_BYTES as i64 * 8;
const NEED: i64 = (FRAME_BITS + 2) * SPS as i64 + 8; // samples after the marker a candidate waits for
const HIST: i64 = 24 * SPS as i64 + 16; // samples kept before the oldest pending candidate
const SYNC_PLUS: u32 = 0xAAA6C5; // preamble 0xAA then 0xA6 0xC5
const DEV_MAX: usize = 64;
const CAND_MAX: usize = 4096;

#[derive(Clone, Debug, Default)]
struct Device {
    number: u16,
    typ: u8,
    trans: u8,
    marker: u16,
    frames: u64,
    period_sec: f64,
    rssi: f32,
    last_sec: f64,
    pairing: bool,
    pages_seen: u32,
    last_page: String,
    last_text: String,
    manufacturer: String,
    serial: Option<i64>,
    model: Option<i32>,
    battery: String,
    heart_rate: Option<i32>,
    rr_sec: Option<f64>,
    power_w: Option<i32>,
    cadence_rpm: Option<i32>,
    speed_kmh: Option<f64>,
    distance_m: Option<f64>,
    temperature_c: Option<f64>,
    last_cad: Option<(i32, i32)>,
    last_spd: Option<(i32, i32)>,
    thr: f64,
}

pub struct AntReceiver {
    mode: ModeId,
    rate: f64,
    ddc: Option<Ddc>,
    tmp: Vec<Complex32>,
    prev_y: Complex32,
    boxv: [f64; SPS],
    box_pos: usize,
    box_sum: f64,
    mean_buf: Vec<f64>,
    mean_pos: usize,
    mean_sum: f64,
    pw_buf: Vec<f64>,
    pw_pos: usize,
    pw_sum: f64,
    noise_floor: f64,
    fb: Vec<f32>,
    pb: Vec<f32>,
    base: i64,
    g: i64,
    skip_until: i64,
    skip_until_pkt: i64,
    cands: VecDeque<(i64, bool)>,
    any_net: bool,
    wheel_mm: f64,
    devices: Vec<Device>,
    ok: u64,
    bad: u64,
    hits: u64,
    snr_avg: Option<f32>,
    cfo_hz: f64,
    level_db: f32,
    last_good: f64,
    changed: bool,
}

impl AntReceiver {
    pub fn new(mode: ModeId, rate: f64) -> AntReceiver {
        let mut r = AntReceiver {
            mode,
            rate,
            ddc: None,
            tmp: Vec::with_capacity(4),
            prev_y: Complex32::default(),
            boxv: [0.0; SPS],
            box_pos: 0,
            box_sum: 0.0,
            mean_buf: vec![0.0; MEAN],
            mean_pos: 0,
            mean_sum: 0.0,
            pw_buf: vec![0.0; MEAN],
            pw_pos: 0,
            pw_sum: 0.0,
            noise_floor: 1e30,
            fb: Vec::new(),
            pb: Vec::new(),
            base: 0,
            g: -1,
            skip_until: 0,
            skip_until_pkt: 0,
            cands: VecDeque::new(),
            any_net: true,
            wheel_mm: 2096.0,
            devices: Vec::new(),
            ok: 0,
            bad: 0,
            hits: 0,
            snr_avg: None,
            cfo_hz: 0.0,
            level_db: -200.0,
            last_good: -1e9,
            changed: true,
        };
        r.rebuild();
        r
    }
}

mod accept;
mod demod;
