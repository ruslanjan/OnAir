// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! NOAA Weather Radio SAME receiver (port of C++ core/src/same/same_rx.cpp).
//!
//! Narrow FM, then AFSK at 520.83 baud (mark 2083.3 Hz, space 1562.5 Hz: one bit is exactly 4 and 3 cycles): two
//! tone correlators over one bit and a clock loop give the bits; 0xAB preamble bytes start a burst, LSB-first bytes
//! follow until the characters stop being ones the format allows. The three repeats of a header are voted bit by bit;
//! the result goes through the parser of `onair_same` (every field checked) and is explained in words. The 1050 Hz
//! attention tone is found with a Goertzel filter. One decode per header, per end of message and per tone.

use crate::fm::FmFront;
use onair_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use onair_dsp::FirDecimator;
use onair_dsp::fir::{Window, lowpass_taps_with};
use onair_same::locate::{Country, event_name, locate, originator_name, valid_char};
use onair_same::parse::{LOC_START, parse, trim_message};
use onair_same::text::{Buf, strip_nul};
use onair_same::time::{issue_text, purge_text};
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

impl SameRx {
    pub fn new() -> SameRx {
        SameRx {
            // the 520 baud tones need much less than the 9 kHz channel: a 4.5 kHz channel of their own
            fe: FmFront::new(9000.0, 17000.0, Some((4500.0, 8100.0)), 8000.0, 12000.0),
            dec: FirDecimator::with_taps(
                2,
                lowpass_taps_with(
                    ((3300.0 + 8000.0) / 2.0 / RATE) as f32,
                    ((8000.0 - 3300.0) / RATE) as f32,
                    Window::Kaiser { atten_db: 50.0 },
                ),
            ),
            a48: Vec::new(),
            dem: BitDemod::new(),
            country: Country::Us,
            st: St::Idle,
            reg: 0,
            since_ab: 100,
            pre_run: 0,
            bits_in_byte: 0,
            n_pre: 0,
            invalid_run: 0,
            cur: Vec::new(),
            n48: 0,
            burst_start: 0.0,
            group: Vec::new(),
            tn: 0,
            ts1: 0.0,
            ts2: 0.0,
            tsum: 0.0,
            tone_present: 0,
            tone_absent: 0,
            tone_on: false,
            tone_start: 0.0,
            tone_last: 0.0,
            tone_level: -200.0,
            alerts: VecDeque::new(),
            tones: 0,
            ok: 0,
            bad: 0,
            bursts: 0,
            last_alert_sec: -1e9,
            next_report: 0,
            pending: Vec::new(),
            table_due: false,
            level_db: -200.0,
        }
    }

    fn now(&self) -> f64 {
        self.n48 as f64 / AUDIO_RATE
    }

    /// The alerts heard, oldest first.
    pub fn alerts(&self) -> impl Iterator<Item = &Alert> {
        self.alerts.iter()
    }
    /// Attention tones heard.
    pub fn tones(&self) -> u64 {
        self.tones
    }

    fn end_burst(&mut self) {
        let raw = std::mem::take(&mut self.cur);
        self.st = St::Idle;
        self.pre_run = 0;
        self.since_ab = 100;
        self.bits_in_byte = 0;
        self.n_pre = 0;
        self.invalid_run = 0;
        self.dem.locked = false;
        if raw.len() < 4 {
            return;
        }
        let m4 = |r: &[u8]| raw.iter().zip(r).filter(|(a, b)| a == b).count();
        let (mz, mn) = (m4(b"ZCZC"), m4(b"NNNN"));
        let (bytes, eom) = if mn >= 2 && mn > mz {
            (raw[..4].to_vec(), true)
        } else if mz >= 2 {
            let mut b = trim(&raw);
            if b.is_empty() || !b.starts_with(b"ZCZC") {
                // damaged start or structure: the raw bytes without the noise at the end
                b = raw.clone();
                while b.last().is_some_and(|&c| !valid_char(c)) {
                    b.pop();
                }
            }
            (b, false)
        } else {
            return;
        };
        let b = Burst {
            bytes,
            eom,
            start: self.burst_start,
            end: self.now(),
            snr: self.fe.snr_ema as f32,
        };
        self.bursts += 1;
        if self
            .group
            .last()
            .is_some_and(|last| last.eom != b.eom || b.start - last.end > GROUP_GAP_SEC)
        {
            self.finish_group();
        }
        self.group.push(b);
        if self.group.len() >= 3 {
            self.finish_group();
        }
    }

    fn on_byte(&mut self, c: u8) {
        if self.st == St::Pre {
            if (c ^ 0xAB).count_ones() <= 1 && self.n_pre < 40 {
                self.n_pre += 1;
                return;
            }
            self.st = St::Msg;
            self.cur.clear();
            self.invalid_run = 0;
            self.dem.locked = true;
        }
        self.cur.push(c);
        if valid_char(c) {
            self.invalid_run = 0;
        } else {
            self.invalid_run += 1;
        }
        if self.invalid_run >= 4 || self.cur.len() >= MAX_BURST {
            while self.cur.last().is_some_and(|&c| !valid_char(c)) {
                self.cur.pop();
            }
            self.end_burst();
        }
    }

    fn on_bit(&mut self, bit: u8) {
        self.reg = (self.reg >> 1) | (bit << 7);
        if self.st == St::Idle {
            self.since_ab += 1;
            if self.reg == 0xAB {
                self.pre_run = if self.since_ab == 8 {
                    self.pre_run + 1
                } else {
                    1
                };
                self.since_ab = 0;
                if self.pre_run >= PREAMBLE_MIN {
                    self.st = St::Pre;
                    self.bits_in_byte = 0;
                    self.n_pre = self.pre_run;
                    self.burst_start = self.now() - self.pre_run as f64 * 8.0 / BAUD;
                }
            }
            return;
        }
        self.bits_in_byte += 1;
        if self.bits_in_byte == 8 {
            self.bits_in_byte = 0;
            self.on_byte(self.reg);
        }
    }

    fn add_alert(&mut self, mut a: Alert) {
        a.time_sec = self.now();
        if a.valid {
            self.ok += 1;
        } else {
            self.bad += 1;
        }
        self.last_alert_sec = a.time_sec;
        let d = self.alert_decode(&a);
        self.pending.push(d);
        self.alerts.push_back(a);
        while self.alerts.len() > ALERTS_MAX {
            self.alerts.pop_front();
        }
        self.table_due = true;
    }

    fn alert_decode(&self, a: &Alert) -> Decode {
        let m = &a.msg;
        if a.eom {
            return Decode::new(
                ID,
                if a.valid {
                    "End of message (NNNN)"
                } else {
                    "Damaged end of message"
                },
            )
            .field("raw", &a.raw)
            .field("repeats", format!("{} of {}", a.agreeing, a.bursts));
        }
        if !a.valid {
            return Decode::new(ID, format!("Damaged SAME header ({})", a.err))
                .field("raw", &a.raw)
                .field("error", &a.err)
                .field("repeats", a.bursts);
        }
        let ev = if m.event_name.is_empty() {
            m.event.clone()
        } else {
            m.event_name.clone()
        };
        let locs: Vec<&str> = m.locs.iter().map(|l| l.text.as_str()).collect();
        let issue =
            buf_text(|b| issue_text(current_year(), m.issue_day, m.issue_hour, m.issue_min, b));
        let purge = buf_text(|b| purge_text(m.purge_min, b));
        let mut d = Decode::new(
            ID,
            format!(
                "{} ({}) from {}: {}; valid {}, issued {}, by {}",
                ev,
                m.event,
                if m.org_name.is_empty() {
                    &m.org
                } else {
                    &m.org_name
                },
                locs.join("; "),
                purge,
                issue,
                m.callsign
            ),
        )
        .field("raw", &a.raw)
        .field(
            "originator",
            format!(
                "{} ({})",
                m.org,
                strip_nul(originator_name(m.org.as_bytes()))
            ),
        )
        .field(
            "event",
            format!(
                "{} ({})",
                m.event,
                strip_nul(event_name(m.event.as_bytes()))
            ),
        )
        .field("kind", &m.event_kind);
        for (i, l) in m.locs.iter().enumerate() {
            d = d.field(
                format!("location {}", i + 1),
                format!("{} = {}", l.code, l.text),
            );
        }
        d = d
            .field("valid_for", purge)
            .field("issued", issue)
            .field("sender", &m.callsign)
            .field("repeats", format!("{} of {} agree", a.agreeing, a.bursts))
            .field("bits_fixed", a.bits_fixed)
            .field("snr_db", format!("{:.1}", a.snr_db));
        if let Some((lat, lon)) = m.locs.iter().find_map(|l| l.pos) {
            d = d.at(lat, lon);
        }
        d
    }

    fn finish_group(&mut self) {
        if self.group.is_empty() {
            return;
        }
        let g = std::mem::take(&mut self.group);
        let snr = g.last().map_or(0.0, |b| b.snr);
        if g[0].eom {
            let ok = g.iter().filter(|b| b.bytes == b"NNNN").count();
            let valid = ok >= 1 || g.len() >= 2;
            let a = Alert {
                msg: explain(b"NNNN", self.country),
                raw: "NNNN".into(),
                valid,
                eom: true,
                err: if valid {
                    String::new()
                } else {
                    "damaged end of message".into()
                },
                bursts: g.len(),
                agreeing: ok,
                bits_fixed: 0,
                time_sec: 0.0,
                tone_sec: 0.0,
                snr_db: snr,
            };
            self.add_alert(a);
            return;
        }
        let v: Vec<Vec<u8>> = g.iter().map(|b| b.bytes.clone()).collect();
        let (voted, fixed, agree) = vote(&v);
        let mut m = if voted.is_empty() {
            None
        } else {
            Some(explain(&voted, self.country))
        };
        let (mut raw, mut agreeing, mut bits_fixed) = (Vec::new(), 0, 0);
        if m.as_ref().is_some_and(|m| m.valid) {
            raw = voted.clone();
            agreeing = agree;
            bits_fixed = fixed;
        } else {
            // the vote did not give a message: a repeat that is whole by itself is better than nothing
            let mut found = false;
            for b in &g {
                let x = explain(&b.bytes, self.country);
                if x.valid {
                    raw = b.bytes.clone();
                    agreeing = g.iter().filter(|c| c.bytes == b.bytes).count();
                    m = Some(x);
                    found = true;
                    break;
                }
            }
            if !found {
                raw = if voted.is_empty() {
                    v.iter()
                        .max_by_key(|s| s.len())
                        .cloned()
                        .unwrap_or_default()
                } else {
                    voted
                };
                m = Some(explain(&raw, self.country));
            }
        }
        let m = m.unwrap_or_else(|| explain(&raw, self.country));
        let a = Alert {
            raw: String::from_utf8_lossy(&raw).into_owned(),
            valid: m.valid,
            eom: false,
            err: m.err.clone(),
            msg: m,
            bursts: g.len(),
            agreeing,
            bits_fixed,
            time_sec: 0.0,
            tone_sec: 0.0,
            snr_db: snr,
        };
        self.add_alert(a);
    }

    fn tone_block(&mut self) {
        let n = TONE_BLOCK as f64;
        let p = self.ts1 * self.ts1 + self.ts2 * self.ts2
            - 2.0 * (2.0 * PI * TONE_HZ / AUDIO_RATE).cos() * self.ts1 * self.ts2;
        let msq = self.tsum / n;
        let rho = if self.tsum > 0.0 {
            2.0 * p / (n * self.tsum)
        } else {
            0.0
        };
        let present = rho > 0.5 && msq > 1e5;
        let t = self.now();
        if present {
            self.tone_absent = 0;
            self.tone_present += 1;
            if self.tone_present >= 3 && !self.tone_on {
                self.tone_on = true;
                self.tone_start = t - 3.0 * 0.05;
            }
            if self.tone_on {
                self.tone_last = t;
                self.tone_level = (10.0 * (msq / 1e12 + 1e-20).log10()) as f32;
            }
        } else {
            self.tone_present = 0;
            if self.tone_on {
                self.tone_absent += 1;
                if self.tone_absent >= 3 {
                    self.end_tone();
                }
            }
        }
        self.tn = 0;
        self.ts1 = 0.0;
        self.ts2 = 0.0;
        self.tsum = 0.0;
    }

    fn end_tone(&mut self) {
        self.tone_on = false;
        self.tone_absent = 0;
        let dur = self.tone_last - self.tone_start;
        if dur < 0.5 {
            return;
        }
        self.tones += 1;
        // the tone follows the header within about twenty seconds: it belongs to the newest alert
        let start = self.tone_start;
        let mut of = String::new();
        if let Some(a) = self.alerts.back_mut().filter(|a| {
            !a.eom && a.tone_sec == 0.0 && start - a.time_sec < 25.0 && start >= a.time_sec - 3.0
        }) {
            a.tone_sec = dur;
            of = a.msg.event.clone();
        }
        let mut d = Decode::new(ID, format!("1050 Hz attention tone, {dur:.1} s"))
            .field("duration_s", format!("{dur:.2}"))
            .field("level_db", format!("{:.1}", self.tone_level));
        if !of.is_empty() {
            d = d.field("follows", of);
        }
        self.pending.push(d);
        self.table_due = true;
    }

    fn table(&self) -> TableOut {
        TableOut {
            key: "same.alerts".into(),
            title: "SAME alerts (newest first)".into(),
            columns: [
                "Time s",
                "Event",
                "Originator",
                "Locations",
                "Valid for",
                "Sender",
                "Repeats",
                "Tone s",
                "Raw",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .alerts
                .iter()
                .rev()
                .map(|a| {
                    let m = &a.msg;
                    vec![
                        format!("{:.1}", a.time_sec),
                        if a.eom {
                            "end of message".into()
                        } else if !a.valid {
                            format!("damaged: {}", a.err)
                        } else {
                            format!("{} ({})", m.event_name, m.event)
                        },
                        m.org_name.clone(),
                        m.locs
                            .iter()
                            .map(|l| l.text.as_str())
                            .collect::<Vec<_>>()
                            .join("; "),
                        if a.valid && !a.eom {
                            buf_text(|b| purge_text(m.purge_min, b))
                        } else {
                            String::new()
                        },
                        m.callsign.clone(),
                        format!("{}/{}", a.agreeing, a.bursts),
                        if a.tone_sec > 0.0 {
                            format!("{:.1}", a.tone_sec)
                        } else {
                            String::new()
                        },
                        a.raw.clone(),
                    ]
                })
                .collect(),
        }
    }

    fn summary(&self) -> String {
        if let Some(a) = self.alerts.iter().rev().find(|a| a.valid && !a.eom) {
            let m = &a.msg;
            return format!(
                "{} ({}), {} location{}, {} message{}",
                if m.event_name.is_empty() {
                    &m.event
                } else {
                    &m.event_name
                },
                m.event,
                m.locs.len(),
                if m.locs.len() == 1 { "" } else { "s" },
                self.ok,
                if self.ok == 1 { "" } else { "s" }
            );
        }
        if self.tone_on {
            return "1050 Hz alert tone".into();
        }
        format!(
            "listening for SAME alerts, {} message{}",
            self.ok,
            if self.ok == 1 { "" } else { "s" }
        )
    }
}

fn current_year() -> i32 {
    let s = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(0);
    // days to civil (H. Hinnant)
    let z = s.div_euclid(86400) + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    (yoe + era * 400 + i64::from(m <= 2)) as i32
}

impl Receiver for SameRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.fe.process(iq);
        let mut a48 = std::mem::take(&mut self.a48);
        self.dec.process(self.fe.narrow_disc(), &mut a48);
        let coeff = 2.0 * (2.0 * PI * TONE_HZ / AUDIO_RATE).cos();
        for &x in &a48 {
            // the tone first (its clock is the sample count before this sample)
            let s0 = x as f64 + coeff * self.ts1 - self.ts2;
            self.ts2 = self.ts1;
            self.ts1 = s0;
            self.tsum += x as f64 * x as f64;
            self.tn += 1;
            if self.tn == TONE_BLOCK {
                self.tone_block();
            }
            if let Some(b) = self.dem.sample(x) {
                self.on_bit(b);
            }
            self.n48 += 1;
            if self.n48 >= self.next_report {
                self.next_report += (0.25 * AUDIO_RATE) as i64;
                self.level_db = self.fe.take_level_db();
                // not while the next repeat is arriving
                if self
                    .group
                    .last()
                    .is_some_and(|b| self.st == St::Idle && self.now() - b.end > GROUP_GAP_SEC)
                {
                    self.finish_group();
                }
            }
        }
        self.a48 = a48;
        out.decodes.append(&mut self.pending);
        if self.table_due {
            self.table_due = false;
            out.tables.push(self.table());
        }
    }

    fn status(&self) -> RxStatus {
        let t = self.now();
        let valid = t - self.last_alert_sec < 120.0;
        RxStatus {
            locked: valid || self.st != St::Idle,
            level_db: self.level_db,
            snr_db: self
                .fe
                .carrier_recent(5.0)
                .then_some(self.fe.snr_ema as f32),
            text: self.summary(),
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.fe.reset();
        self.dec.reset();
        self.dem.reset();
        self.st = St::Idle;
        self.reg = 0;
        self.since_ab = 100;
        self.pre_run = 0;
        self.bits_in_byte = 0;
        self.n_pre = 0;
        self.invalid_run = 0;
        self.cur.clear();
        self.group.clear();
        self.tn = 0;
        self.ts1 = 0.0;
        self.ts2 = 0.0;
        self.tsum = 0.0;
        self.tone_present = 0;
        self.tone_absent = 0;
        self.tone_on = false;
        let shift = self.now();
        for a in &mut self.alerts {
            a.time_sec -= shift;
        }
        self.n48 = 0;
        self.next_report = 0;
        self.last_alert_sec = -1e9;
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::choice(
            "country",
            "Location codes of",
            if self.country == Country::Canada {
                "Canada"
            } else {
                "US"
            },
            &["US", "Canada"],
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "country" => {
                self.country = match value {
                    "US" => Country::Us,
                    "Canada" => Country::Canada,
                    _ => return Err(Error::Format(format!("\"{value}\": not US or Canada"))),
                };
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}
