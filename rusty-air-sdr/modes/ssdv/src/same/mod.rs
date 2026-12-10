// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! NOAA Weather Radio SAME receiver (port of C++ core/src/same/same_rx.cpp).
//!
//! Narrow FM, then AFSK at 520.83 baud (mark 2083.3 Hz, space 1562.5 Hz: one bit is exactly 4 and 3 cycles): two
//! tone correlators over one bit and a clock loop give the bits; 0xAB preamble bytes start a burst, LSB-first bytes
//! follow until the characters stop being ones the format allows. The three repeats of a header are voted bit by bit;
//! the result goes through the parser of `rusty_air_sdr_same` (every field checked) and is explained in words. The 1050 Hz
//! attention tone is found with a Goertzel filter. One decode per header, per end of message and per tone.

use crate::fm::FmFront;
use rusty_air_sdr_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use rusty_air_sdr_dsp::FirDecimator;
use rusty_air_sdr_dsp::fir::{Window, lowpass_taps_with};
use rusty_air_sdr_same::locate::{Country, event_name, locate, originator_name, valid_char};
use rusty_air_sdr_same::parse::{LOC_START, parse, trim_message};
use rusty_air_sdr_same::text::{Buf, strip_nul};
use rusty_air_sdr_same::time::{issue_text, purge_text};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("noaa_weather_radio_same");

/// The front end rate (the receiver's input rate).
pub const RATE: f64 = crate::fm::MID_RATE;
pub const BAUD: f64 = 520.0 + 5.0 / 6.0;
pub const MARK: f64 = 2083.0 + 1.0 / 3.0;
pub const SPACE: f64 = 1562.5;
const AUDIO_RATE: f64 = 48_000.0;
const WIN: usize = 92;
const TONE_HZ: f64 = 1050.0;
const TONE_BLOCK: usize = 2400;
const MAX_BURST: usize = 300;
const GROUP_GAP_SEC: f64 = 2.2;
const PREAMBLE_MIN: i32 = 2;
const ALERTS_MAX: usize = 100;

/// The seven weather radio channels.
pub const CHANNELS: [(&str, f64); 7] = [
    ("WX1", 162.400),
    ("WX2", 162.425),
    ("WX3", 162.450),
    ("WX4", 162.475),
    ("WX5", 162.500),
    ("WX6", 162.525),
    ("WX7", 162.550),
];

/// The 3-way bit vote of the repeats (C++ `same::vote`): the most common length, then per bit the majority; with only
/// two repeats, where they differ, the one that is a character the format allows. Returns (text, bits fixed, repeats
/// identical to the result); empty text when fewer than two repeats have the same length.
pub fn vote(bursts: &[Vec<u8>]) -> (Vec<u8>, u32, usize) {
    let mut best_len = 0;
    let mut best_n = 0;
    for b in bursts {
        let n = bursts.iter().filter(|c| c.len() == b.len()).count();
        if n > best_n {
            best_n = n;
            best_len = b.len();
        }
    }
    if best_n < 2 || best_len == 0 {
        return (Vec::new(), 0, 0);
    }
    let v: Vec<&Vec<u8>> = bursts.iter().filter(|b| b.len() == best_len).collect();
    let mut out = vec![0u8; best_len];
    for (i, o) in out.iter_mut().enumerate() {
        if v.len() == 2 {
            let (a, b) = (v[0][i], v[1][i]);
            *o = if a == b || valid_char(a) || !valid_char(b) {
                a
            } else {
                b
            };
            continue;
        }
        let mut byte = 0u8;
        for bit in 0..8 {
            let ones = v.iter().filter(|s| (s[i] >> bit) & 1 == 1).count();
            if 2 * ones > v.len() || (2 * ones == v.len() && (v[0][i] >> bit) & 1 == 1) {
                byte |= 1 << bit;
            }
        }
        *o = byte;
    }
    let mut fixed = 0;
    let mut agree = 0;
    for s in &v {
        let d: u32 = s.iter().zip(&out).map(|(a, b)| (a ^ b).count_ones()).sum();
        fixed += d;
        if d == 0 {
            agree += 1;
        }
    }
    (out, fixed, agree)
}

fn trim(raw: &[u8]) -> Vec<u8> {
    let (s, n) = trim_message(raw);
    if n == 0 {
        Vec::new()
    } else {
        raw[s..(s + n).min(raw.len())].to_vec()
    }
}

/// One location in words, with the state centre when known.
pub struct Location {
    pub code: String,
    pub text: String,
    pub pca: i32,
    pub state_name: String,
    pub pos: Option<(f64, f64)>,
}

/// A parsed and explained header.
pub struct Message {
    pub raw: String,
    pub valid: bool,
    pub eom: bool,
    pub err: String,
    pub org: String,
    pub event: String,
    pub org_name: String,
    pub event_name: String,
    pub event_kind: String,
    pub locs: Vec<Location>,
    pub purge_min: i32,
    pub issue_day: i32,
    pub issue_hour: i32,
    pub issue_min: i32,
    pub callsign: String,
}

fn buf_text(f: impl FnOnce(&mut Buf)) -> String {
    let mut b = [0u8; 512];
    let mut w = Buf::new(&mut b);
    f(&mut w);
    let n = w.len();
    String::from_utf8_lossy(&b[..n]).into_owned()
}

/// Parse and explain one header (C++ `same::parse`).
pub fn explain(text: &[u8], country: Country) -> Message {
    let p = parse(text);
    let s =
        |a: usize, b: usize| String::from_utf8_lossy(text.get(a..b).unwrap_or(&[])).into_owned();
    let mut locs = Vec::new();
    for k in 0..p.nloc {
        let at = LOC_START + 7 * k;
        let Some(code) = text.get(at..at + 6) else {
            break;
        };
        let mut l = None;
        let t = buf_text(|b| l = Some(locate(code, country, b"", b)));
        let Some(l) = l else { continue };
        locs.push(Location {
            code: String::from_utf8_lossy(code).into_owned(),
            text: t,
            pca: l.pca,
            state_name: l
                .region
                .map(|r| strip_nul(r.name).to_string())
                .unwrap_or_default(),
            pos: l.region.map(|r| (r.lat, r.lon)),
        });
    }
    Message {
        raw: String::from_utf8_lossy(text).into_owned(),
        valid: p.valid,
        eom: p.eom,
        err: strip_nul(p.err).to_string(),
        org: if p.org_set { s(5, 8) } else { String::new() },
        event: if p.event_set { s(9, 12) } else { String::new() },
        org_name: if p.valid && !p.eom {
            strip_nul(p.org_name).to_string()
        } else {
            String::new()
        },
        event_name: if p.valid && !p.eom {
            strip_nul(p.event_name).to_string()
        } else {
            String::new()
        },
        event_kind: if p.valid && !p.eom {
            strip_nul(p.event_kind).to_string()
        } else {
            String::new()
        },
        locs,
        purge_min: p.purge_min,
        issue_day: p.issue_day,
        issue_hour: p.issue_hour,
        issue_min: p.issue_min,
        callsign: if p.call_set {
            s(p.call_start, p.call_start + p.call_len)
        } else {
            String::new()
        },
    }
}

/// One alert (or end of message) as heard.
pub struct Alert {
    pub msg: Message,
    pub raw: String,
    pub valid: bool,
    pub eom: bool,
    pub err: String,
    pub bursts: usize,
    pub agreeing: usize,
    pub bits_fixed: u32,
    pub time_sec: f64,
    pub tone_sec: f64,
    pub snr_db: f32,
}

#[derive(Clone)]
struct BitDemod {
    mr: Vec<f32>,
    mi: Vec<f32>,
    sr: Vec<f32>,
    si: Vec<f32>,
    hist: Vec<f32>,
    hpos: usize,
    ph: f32,
    prev_lev: bool,
    locked: bool,
}

impl BitDemod {
    fn new() -> BitDemod {
        let mut d = BitDemod {
            mr: vec![0.0; WIN],
            mi: vec![0.0; WIN],
            sr: vec![0.0; WIN],
            si: vec![0.0; WIN],
            hist: vec![0.0; 2 * WIN],
            hpos: 0,
            ph: -0.5,
            prev_lev: false,
            locked: false,
        };
        for t in 0..WIN {
            let k = (WIN - 1 - t) as f64;
            d.mr[t] = (2.0 * PI * MARK * k / AUDIO_RATE).cos() as f32;
            d.mi[t] = (2.0 * PI * MARK * k / AUDIO_RATE).sin() as f32;
            d.sr[t] = (2.0 * PI * SPACE * k / AUDIO_RATE).cos() as f32;
            d.si[t] = (2.0 * PI * SPACE * k / AUDIO_RATE).sin() as f32;
        }
        d
    }
    fn reset(&mut self) {
        self.hist.iter_mut().for_each(|v| *v = 0.0);
        self.hpos = 0;
        self.ph = -0.5;
        self.prev_lev = false;
        self.locked = false;
    }
    /// One audio sample; Some(bit) once per bit.
    fn sample(&mut self, x: f32) -> Option<u8> {
        // a doubled ring: the last WIN samples are always contiguous at hpos .. hpos + WIN
        self.hist[self.hpos] = x;
        self.hist[self.hpos + WIN] = x;
        self.hpos = (self.hpos + 1) % WIN;
        let p = &self.hist[self.hpos..self.hpos + WIN];
        let (mut a, mut b, mut c, mut d) = (0.0f32, 0.0f32, 0.0f32, 0.0f32);
        for t in 0..WIN {
            let v = p[t];
            a += v * self.mr[t];
            b += v * self.mi[t];
            c += v * self.sr[t];
            d += v * self.si[t];
        }
        let lev = a * a + b * b > c * c + d * d;
        if lev != self.prev_lev {
            self.ph *= if self.locked { 0.85 } else { 0.75 };
        }
        self.prev_lev = lev;
        self.ph += (BAUD / AUDIO_RATE) as f32;
        if self.ph >= 0.5 {
            self.ph -= 1.0;
            return Some(lev as u8);
        }
        None
    }
}

struct Burst {
    bytes: Vec<u8>,
    eom: bool,
    start: f64,
    end: f64,
    snr: f32,
}

#[derive(PartialEq, Clone, Copy)]
enum St {
    Idle,
    Pre,
    Msg,
}

pub struct SameRx {
    fe: FmFront,
    dec: FirDecimator<f32>,
    a48: Vec<f32>,
    dem: BitDemod,
    country: Country,
    st: St,
    reg: u8,
    since_ab: i32,
    pre_run: i32,
    bits_in_byte: i32,
    n_pre: i32,
    invalid_run: i32,
    cur: Vec<u8>,
    n48: i64,
    burst_start: f64,
    group: Vec<Burst>,
    // tone
    tn: usize,
    ts1: f64,
    ts2: f64,
    tsum: f64,
    tone_present: i32,
    tone_absent: i32,
    tone_on: bool,
    tone_start: f64,
    tone_last: f64,
    tone_level: f32,
    // results
    alerts: VecDeque<Alert>,
    tones: u64,
    ok: u64,
    bad: u64,
    bursts: u64,
    last_alert_sec: f64,
    next_report: i64,
    pending: Vec<Decode>,
    table_due: bool,
    level_db: f32,
}

impl Default for SameRx {
    fn default() -> Self {
        Self::new()
    }
}

mod rx;
mod rx_impl;

use rx_impl::*;
