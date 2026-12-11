// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Mode S uplink receiver (C++ `uplink_rx.cpp`): the interrogations ground radars and ACAS aircraft send on 1030 MHz.
//!
//! Pulses are cut from the envelope (runs over a threshold 3.5 sigma over the noise, short dips merged, edges at half
//! amplitude), then grouped from each candidate P1:
//! * Mode A/C: P3 8 us (A) or 21 us (C) after P1 at the same level; P2 2 us after P1 is the sidelobe suppression
//!   pulse: none or well below P1 is the main beam, P2 at P1 or above a sidelobe. A P4 2 us after P3 makes it an
//!   intermode all-call (1.6 us: A/C/S, 0.8 us: A/C only).
//! * Mode S: P2 2 us after P1 at P1's level, then P6 from 3.5 us, 16.25 or 30.25 us long. The sync phase reversal
//!   1.25 us into P6 is found to a fraction of a sample, every 0.25 us chip after it is compared in phase with the
//!   one before (DPSK, 4 Mchip/s) with the carrier offset taken out (squared chip products), 56 or 112 bits. A P5
//!   over the sync reversal (sidelobe) hides it: counted, not decoded.

use super::msg::{self, Uplink};
use rusty_air_sdr_core::{Complex32, Decode, RxOutput, TableOut, TextOut};
use std::collections::{BTreeMap, VecDeque};

mod events;
mod pulses;
mod tables;

use events::*;

/// Log lines and TCAS entries kept.
pub const LOG_KEEP: usize = 500;
pub const TCAS_KEEP: usize = 200;
/// Aircraft kept (the oldest goes first).
pub const AIRCRAFT_KEEP: usize = 2000;
/// A chip decision below this part of the median is too weak to trust.
const WEAK_CHIP: f32 = 0.12;
/// Signal seconds between table updates.
const TABLE_EVERY: f64 = 0.5;

#[derive(Debug, Clone, Copy, Default)]
struct Pulse {
    /// Fractional sample index in the buffer, at half amplitude.
    lead: f64,
    trail: f64,
    amp: f32,
}

impl Pulse {
    fn width(&self, rate: f64) -> f64 {
        (self.trail - self.lead) / rate * 1e6
    }
}

/// One interrogation (for tests and tools).
#[derive(Debug, Clone, Default)]
pub struct UplinkEvent {
    /// P1 leading edge, signal seconds.
    pub sec: f64,
    /// 0 Mode A/C, 1 intermode all-call, 2 Mode S decoded, 3 Mode S sidelobe (P5), 4 Mode S without sync / bad.
    pub kind: i32,
    pub ac_mode: char,
    /// Mode A/C: P2 at or above P1.
    pub sidelobe: bool,
    /// Intermode: 1 short P4 (A/C only), 2 long (A/C/S).
    pub p4: i32,
    pub level_db: f32,
    pub p2_db: f32,
    pub cfo_hz: f64,
    pub msg: Option<Uplink>,
}

/// A ground interrogator: a Mode S station by its II / SI code, or the Mode A/C (or intermode) interrogations together.
#[derive(Debug, Clone, Default)]
pub struct Interrogator {
    /// 0 a Mode S interrogator, 1 the Mode A/C interrogations, 2 the intermode all-calls.
    pub kind: i32,
    pub ii: i32,
    pub si: i32,
    pub count: u64,
    pub all_calls: u64,
    pub roll_calls: u64,
    pub mode_a: u64,
    pub mode_c: u64,
    pub sidelobe: u64,
    pub intermode: u64,
    /// Antenna rotation from the main-beam bursts, 0 until two bursts.
    pub period_sec: f32,
    pub bursts: u32,
    /// Strongest main-beam level, dBFS.
    pub level_db: f32,
    pub last_sec: f64,
    pub last_burst_sec: f64,
}

#[derive(Debug, Clone, Default)]
struct IntState {
    pub_: Interrogator,
    recent: VecDeque<f64>,
    burst: Vec<f64>,
    centres: VecDeque<f64>,
}

/// An aircraft addressed by interrogations.
#[derive(Debug, Clone, Default)]
pub struct Aircraft {
    pub addr: u32,
    pub count: u64,
    pub uf: [u64; 32],
    /// Comm-B registers asked for ("4,0"), first time order.
    pub registers: Vec<String>,
    /// "II 3, SI 17"
    pub interrogators: String,
    /// Addressed by more than one interrogation (a random bit error gives an address once).
    pub confirmed: bool,
    pub first_sec: f64,
    pub last_sec: f64,
    pub level_db: f32,
    codes: Vec<i32>,
}

/// One ACAS message.
#[derive(Debug, Clone, Default)]
pub struct Tcas {
    pub sec: f64,
    pub uf: i32,
    /// UF16: MID (the ACAS aircraft); UF0: 0.
    pub from: u32,
    pub to: u32,
    pub text: String,
}

/// The counters of the receiver.
#[derive(Debug, Clone, Default)]
pub struct Counts {
    pub pulses: u64,
    pub mode_a: u64,
    pub mode_c: u64,
    pub mode_ac_sidelobe: u64,
    pub intermode_acs: u64,
    pub intermode_ac: u64,
    pub mode_s: u64,
    pub mode_s_sidelobe: u64,
    /// Interrogations decoded (Mode A/C and S).
    pub ok: u64,
    /// Mode S that did not decode (no sync, bad UF11 parity, undefined format).
    pub bad: u64,
    pub uf: [u64; 32],
}

fn db(a: f32) -> f32 {
    20.0 * a.max(1e-10).log10()
}

fn key_text(c: i32) -> String {
    if c < 100 {
        format!("II {c}")
    } else {
        format!("SI {}", c - 100)
    }
}

/// The receiver core: complex samples at `rate` (8 Msps or more) in, decodes and tables out.
pub struct UplinkRx {
    rate: f64,
    buf: Vec<Complex32>,
    mag: Vec<f32>,
    base: i64,
    noise_rms: f32,
    used: VecDeque<i64>,
    ints: BTreeMap<i32, IntState>,
    acs: BTreeMap<u32, Aircraft>,
    tcas: VecDeque<Tcas>,
    log: VecDeque<String>,
    pub counts: Counts,
    last_decode: f64,
    last_pulse: f64,
    cfo_acc: f64,
    cfo_n: u64,
    snr_db: f32,
    next_table: f64,
    /// Every interrogation, when `keep_events` is set (tests).
    pub events: Vec<UplinkEvent>,
    pub keep_events: bool,
    out_decodes: Vec<Decode>,
    out_text: String,
    tables_due: bool,
}

impl UplinkRx {
    pub fn new(rate: f64) -> Self {
        UplinkRx {
            rate: if rate.is_finite() && rate > 0.0 {
                rate
            } else {
                super::RATE
            },
            buf: Vec::new(),
            mag: Vec::new(),
            base: 0,
            noise_rms: 0.0,
            used: VecDeque::new(),
            ints: BTreeMap::new(),
            acs: BTreeMap::new(),
            tcas: VecDeque::new(),
            log: VecDeque::new(),
            counts: Counts::default(),
            last_decode: -1e9,
            last_pulse: -1e9,
            cfo_acc: 0.0,
            cfo_n: 0,
            snr_db: 0.0,
            next_table: TABLE_EVERY,
            events: Vec::new(),
            keep_events: false,
            out_decodes: Vec::new(),
            out_text: String::new(),
            tables_due: false,
        }
    }

    pub fn rate(&self) -> f64 {
        self.rate
    }

    fn us(&self, samples: f64) -> f64 {
        samples / self.rate * 1e6
    }
    fn smp(&self, micro: f64) -> f64 {
        micro * 1e-6 * self.rate
    }
    /// Signal time of the newest sample.
    pub fn time_sec(&self) -> f64 {
        (self.base as f64 + self.buf.len() as f64) / self.rate
    }
    pub fn noise_db(&self) -> f32 {
        db(self.noise_rms)
    }
    pub fn snr_db(&self) -> f32 {
        self.snr_db
    }
    pub fn mean_cfo(&self) -> f64 {
        if self.cfo_n > 0 {
            self.cfo_acc / self.cfo_n as f64
        } else {
            0.0
        }
    }
    /// Interrogations decoded in the last 10 s.
    pub fn locked(&self) -> bool {
        self.time_sec() - self.last_decode < 10.0
    }
    pub fn pulses_seen(&self) -> bool {
        self.time_sec() - self.last_pulse < 10.0
    }

    fn at(&self, i: f64) -> Complex32 {
        let i = if i.is_finite() { i.max(0.0) } else { 0.0 };
        let k = i as usize;
        if k + 1 >= self.buf.len() {
            return self.buf.last().copied().unwrap_or_default();
        }
        let a = (i - k as f64) as f32;
        self.buf[k] * (1.0 - a) + self.buf[k + 1] * a
    }

    /// Mean envelope over buffer indices [a, b).
    fn mean_mag(&self, a: f64, b: f64) -> f32 {
        let a = (a.max(0.0) as usize).min(self.mag.len());
        let b = (b.max(0.0) as usize).min(self.mag.len());
        if b <= a {
            return 0.0;
        }
        self.mag[a..b].iter().sum::<f32>() / (b - a) as f32
    }

    fn is_used(&self, a: i64) -> bool {
        self.used.iter().any(|&u| (u - a).abs() <= 1)
    }
    fn abs_lead(&self, p: &Pulse) -> i64 {
        self.base + p.lead.round() as i64
    }
    fn mark_used(&mut self, p: &Pulse) {
        let a = self.abs_lead(p);
        self.used.push_back(a);
    }

    /// Forget the signal (after a retune), keep the tables.
    pub fn reset_signal(&mut self) {
        self.noise_rms = 0.0;
    }

    /// Empty the tables and counters.
    pub fn clear(&mut self) {
        self.ints.clear();
        self.acs.clear();
        self.tcas.clear();
        self.log.clear();
        self.counts = Counts::default();
        self.cfo_acc = 0.0;
        self.cfo_n = 0;
    }

    /// Feed samples; decodes and tables go to `out`. Any block size gives the same result.
    pub fn feed(&mut self, x: &[Complex32], out: &mut RxOutput) {
        let chunk = self.smp(6000.0).max(1024.0) as usize; // every 6 ms of signal
        let mut pos = 0;
        while pos < x.len() {
            let room = chunk.saturating_sub(self.buf.len()).max(1);
            let take = room.min(x.len() - pos);
            self.buf.extend(x[pos..pos + take].iter().map(|v| {
                if v.re.is_finite() && v.im.is_finite() {
                    *v
                } else {
                    Complex32::default()
                }
            }));
            pos += take;
            if self.buf.len() >= chunk {
                self.process(false);
            }
        }
        self.emit(out);
    }

    /// Process everything fed so far (tests, end of a file).
    pub fn flush(&mut self, out: &mut RxOutput) {
        self.process(true);
        self.tables_due = true;
        self.emit(out);
    }

    fn emit(&mut self, out: &mut RxOutput) {
        out.decodes.append(&mut self.out_decodes);
        if !self.out_text.is_empty() {
            out.text.push(TextOut {
                channel: "log".into(),
                text: std::mem::take(&mut self.out_text),
            });
        }
        if self.tables_due {
            self.tables_due = false;
            self.tables(out);
        }
    }

    /// The interrogators, with their rotation periods worked out up to now.
    pub fn interrogators(&mut self) -> Vec<Interrogator> {
        let now = self.time_sec();
        self.ints
            .values_mut()
            .map(|s| {
                close_burst(s, now);
                s.pub_.clone()
            })
            .collect()
    }

    pub fn aircraft(&self) -> Vec<Aircraft> {
        let mut v: Vec<Aircraft> = self.acs.values().cloned().collect();
        v.sort_by(|a, b| b.last_sec.total_cmp(&a.last_sec));
        v
    }

    pub fn tcas(&self) -> Vec<Tcas> {
        self.tcas.iter().cloned().collect()
    }
}
