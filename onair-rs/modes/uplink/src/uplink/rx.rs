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
use onair_core::{Complex32, Decode, RxOutput, TableOut, TextOut};
use std::collections::{BTreeMap, VecDeque};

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

    fn pulses(&self, n: usize, thr: f32) -> Vec<Pulse> {
        let mag = &self.mag;
        let mut out = Vec::new();
        let gap = self.smp(0.2).max(1.0) as usize;
        let min_len = self.smp(0.3).max(2.0) as usize;
        let mut tmp: Vec<f32> = Vec::new();
        let mut i = 0;
        while i < n {
            if !(mag[i] > thr) {
                i += 1;
                continue;
            }
            let s = i;
            let mut e = i;
            let mut quiet = 0;
            let mut peak = 0f32;
            while i < n {
                peak = peak.max(mag[i]);
                // hysteresis: the phase reversals dip P6
                if mag[i] > (thr * 0.7).max(peak * 0.3) {
                    e = i + 1;
                    quiet = 0;
                } else {
                    quiet += 1;
                    if quiet > gap {
                        break;
                    }
                }
                i += 1;
            }
            if e - s < min_len {
                continue;
            }
            let strong = mag[s..e].iter().filter(|&&v| v > thr).count();
            if strong * 2 < e - s {
                continue; // mostly under the threshold: noise strung together by the hysteresis
            }
            tmp.clear();
            tmp.extend_from_slice(&mag[s..e]);
            let q = tmp.len() * 6 / 10;
            tmp.select_nth_unstable_by(q, |a, b| a.total_cmp(b));
            let amp = tmp[q];
            let half = amp * 0.5;
            let mut a = if s > 3 { s - 3 } else { 1 };
            while a < e && mag[a] < half {
                a += 1;
            }
            let lead =
                (a - 1) as f64 + ((half - mag[a - 1]) / (mag[a] - mag[a - 1]).max(1e-12)) as f64;
            let mut b = (n - 2).min(e + 2);
            while b > a && mag[b] < half {
                b -= 1;
            }
            let trail = b as f64 + ((mag[b] - half) / (mag[b] - mag[b + 1]).max(1e-12)) as f64;
            if !(trail > lead) {
                continue;
            }
            out.push(Pulse { lead, trail, amp });
        }
        out
    }

    fn process(&mut self, all: bool) {
        let n = self.buf.len();
        if n < 64 {
            return;
        }
        let tail = self.smp(40.0) as usize;
        if !all && n < tail * 2 {
            return;
        }
        self.mag.clear();
        self.mag.extend(self.buf.iter().map(|v| v.norm()));
        {
            // noise floor: the mean power of the envelope samples under its median (Rayleigh: 0.614 sigma^2), which an
            // 8-bit radio's quantised noise does not fool the way a low percentile would
            let mut s: Vec<f32> = self.mag.iter().step_by(7).copied().collect();
            let h = s.len() / 2;
            s.select_nth_unstable_by(h, |a, b| a.total_cmp(b));
            let p2: f64 = s[..h].iter().map(|&v| v as f64 * v as f64).sum();
            let rms = (p2 / h.max(1) as f64 / 0.6137).max(1e-14).sqrt() as f32;
            self.noise_rms = if self.noise_rms <= 0.0 || !self.noise_rms.is_finite() {
                rms
            } else {
                0.8 * self.noise_rms + 0.2 * rms
            };
        }
        let thr = (3.5 * self.noise_rms).max(1e-6);
        let mut limit = if all { n } else { n - tail };
        while !all && limit > 0 && self.mag[limit] > thr {
            limit -= 1; // do not cut a pulse in two
        }
        let ps = self.pulses(n, thr);
        let rate = self.rate;
        let width_ok = |p: &Pulse, lo: f64, hi: f64| {
            let w = p.width(rate);
            w >= lo && w <= hi
        };
        for i in 0..ps.len() {
            let p1 = ps[i];
            if p1.lead >= limit as f64 {
                break;
            }
            if !width_ok(&p1, 0.5, 1.15) || self.is_used(self.abs_lead(&p1)) {
                continue;
            }
            self.counts.pulses += 1;
            self.last_pulse = (self.base as f64 + p1.lead) / rate;
            let t1 = self.us(p1.lead);
            let near_by = move |p: &Pulse, t: f64, tol: f64| (p.lead / rate * 1e6 - t).abs() <= tol;
            let mut p2: Option<Pulse> = None;
            let mut p6: Option<Pulse> = None;
            let mut p3: Option<Pulse> = None;
            let mut parts: Vec<Pulse> = Vec::new();
            let mut ac_mode = 'A';
            for j in i + 1..ps.len() {
                let q = ps[j];
                let dt = self.us(q.lead) - t1;
                if dt > 24.0 {
                    break;
                }
                if self.is_used(self.abs_lead(&q)) {
                    continue;
                }
                let rel = db(q.amp) - db(p1.amp);
                if p2.is_none() && near_by(&q, t1 + 2.0, 0.2) && width_ok(&q, 0.5, 1.15) {
                    p2 = Some(q);
                } else if p6.is_none() && near_by(&q, t1 + 3.5, 0.25) && q.width(rate) >= 0.2 {
                    // P6 by its energy (the C++ joined the pieces the phase reversals cut it into, and a run of
                    // reversals that broke it for more than 0.6 us made a 112-bit message read as 56 bits)
                    let start = q.lead;
                    let short = self.mean_mag(start + self.smp(0.5), start + self.smp(15.75));
                    if short > 0.4 * p1.amp {
                        let long = self.mean_mag(start + self.smp(17.0), start + self.smp(29.75));
                        let w = if long > 0.4 * p1.amp { 30.25 } else { 16.25 };
                        let trail = start + self.smp(w);
                        parts.clear();
                        parts.extend(
                            ps[j..]
                                .iter()
                                .take_while(|r| r.lead < trail + self.smp(0.3)),
                        );
                        p6 = Some(Pulse {
                            lead: start,
                            trail,
                            amp: q.amp,
                        });
                    }
                } else if p3.is_none()
                    && rel.abs() <= 4.0
                    && width_ok(&q, 0.5, 1.15)
                    && (near_by(&q, t1 + 8.0, 0.2) || near_by(&q, t1 + 21.0, 0.2))
                {
                    p3 = Some(q);
                    ac_mode = if dt < 14.0 { 'A' } else { 'C' };
                }
            }
            if let (Some(p2), Some(p6)) = (p2, p6)
                && (db(p2.amp) - db(p1.amp)).abs() <= 4.0
            {
                self.mark_used(&p1);
                self.mark_used(&p2);
                for q in &parts {
                    self.mark_used(q);
                }
                self.mode_s(&p1, &p6);
                continue;
            }
            let Some(p3) = p3 else { continue };
            let t3 = self.us(p3.lead);
            let mut p4: Option<Pulse> = None;
            for q in &ps[i + 1..] {
                if self.us(q.lead) - t3 > 3.0 {
                    break;
                }
                if near_by(q, t3 + 2.0, 0.2)
                    && width_ok(q, 0.5, 2.0)
                    && (db(q.amp) - db(p1.amp)).abs() <= 4.0
                    && !self.is_used(self.abs_lead(q))
                {
                    p4 = Some(*q);
                    break;
                }
            }
            self.mark_used(&p1);
            self.mark_used(&p3);
            if let Some(p) = p2 {
                self.mark_used(&p);
            }
            if let Some(p) = p4 {
                self.mark_used(&p);
            }
            let p2_db = p2.map(|p| db(p.amp) - db(p1.amp)).unwrap_or(-99.0);
            let mut e = UplinkEvent {
                sec: (self.base as f64 + p1.lead) / rate,
                ac_mode,
                level_db: db(p1.amp),
                p2_db,
                sidelobe: p2_db >= -1.0,
                ..UplinkEvent::default()
            };
            if let Some(p) = p4 {
                e.kind = 1;
                e.p4 = if p.width(rate) > 1.2 { 2 } else { 1 };
            }
            self.record(e);
        }
        if limit > 0 {
            self.buf.drain(..limit);
            self.base += limit as i64;
            let keep = self.base - self.smp(5.0) as i64;
            while self.used.front().is_some_and(|&u| u < keep) {
                self.used.pop_front();
            }
        }
        let now = self.time_sec();
        if now >= self.next_table {
            self.next_table = now + TABLE_EVERY;
            self.tables_due = true;
        }
    }

    fn mode_s(&mut self, p1: &Pulse, p6: &Pulse) {
        let mut e = UplinkEvent {
            sec: (self.base as f64 + p1.lead) / self.rate,
            level_db: db(p1.amp),
            ..UplinkEvent::default()
        };
        let step = self.smp(0.05);
        let metric = |ts: f64| {
            let mut a = Complex32::default();
            let mut b = Complex32::default();
            for m in 1..=8 {
                a += self.at(ts - m as f64 * step);
                b += self.at(ts + m as f64 * step);
            }
            let d = a.norm() * b.norm();
            if d > 0.0 { -(a * b.conj()).re / d } else { 0.0 }
        };
        let nom = p6.lead + self.smp(1.25);
        let mut best = -2f32;
        let mut m = Vec::with_capacity(31);
        for k in 0..=30 {
            let ts = nom + self.smp(-0.3 + 0.02 * k as f64);
            let v = metric(ts);
            m.push((ts, v));
            best = best.max(v);
        }
        if !(best >= 0.6) {
            e.kind = 3;
            self.record(e);
            return;
        }
        let (mut sum, mut cnt) = (0.0, 0);
        for &(ts, v) in &m {
            if v >= best - 0.03 {
                sum += ts;
                cnt += 1;
            }
        }
        let ts0 = sum / cnt.max(1) as f64;
        let nbits = if p6.width(self.rate) > 23.0 { 112 } else { 56 };
        let chip = self.smp(0.25);
        let w = self.smp(0.05);
        let chip_at = |c: f64| self.at(c - w) + self.at(c) + self.at(c + w); // the middle 0.1 us of the chip
        let mut d = vec![Complex32::default(); nbits];
        let mut best_d = d.clone();
        let (mut phi, mut best_e) = (0f32, -1f32);
        // fine timing: the chip instants that give the clearest decisions
        for o in 0..=30 {
            let ts = ts0 + self.smp(-0.15 + 0.01 * o as f64);
            let mut sq = Complex32::default();
            let mut prev = chip_at(ts + chip + chip / 2.0);
            for k in 1..=nbits {
                let cur = chip_at(ts + chip * (k + 1) as f64 + chip / 2.0);
                let x = cur * prev.conj();
                d[k - 1] = x;
                sq += x * x / x.norm().max(1e-20);
                prev = cur;
            }
            let ph = sq.arg() / 2.0;
            let r = Complex32::from_polar(1.0, -ph);
            let en: f32 = d.iter().map(|x| (x * r).re.abs()).sum();
            if en > best_e {
                best_e = en;
                best_d.copy_from_slice(&d);
                phi = ph;
            }
        }
        let rot = Complex32::from_polar(1.0, -phi);
        let mut b = [0u8; 14];
        for (k, x) in best_d.iter().enumerate() {
            if (x * rot).re < 0.0 {
                b[k / 8] |= 0x80 >> (k % 8);
            }
        }
        e.cfo_hz = phi as f64 / (2.0 * std::f64::consts::PI * 0.25e-6);
        // the address / parity formats carry no check: a chip decided on almost nothing is likely a wrong address,
        // so such a message is counted as not decoded (not in the C++)
        let mut q: Vec<f32> = best_d.iter().map(|x| (x * rot).re.abs()).collect();
        let h = q.len() / 2;
        let (_, med, _) = q.select_nth_unstable_by(h, |a, b| a.total_cmp(b));
        let med = *med;
        if q.iter().any(|&v| v < WEAK_CHIP * med) {
            e.kind = 4;
            self.record(e);
            return;
        }
        match msg::decode(&b, nbits) {
            Some(u) if !(u.uf == 11 && !u.all_call_ok) => {
                e.kind = 2;
                e.msg = Some(u);
            }
            _ => e.kind = 4,
        }
        self.record(e);
    }

    fn hit(&mut self, key: i32, sec: f64, level: f32, main_beam: bool, what: i32) {
        let s = self.ints.entry(key).or_default();
        let p = &mut s.pub_;
        if p.count == 0 {
            p.ii = -1;
            p.si = -1;
            p.level_db = -200.0;
            if (0..100).contains(&key) {
                p.ii = key;
            } else if key >= 100 {
                p.si = key - 100;
            }
            p.kind = match key {
                -1 => 1,
                -3 => 2,
                _ => 0,
            };
            let line = match key {
                -1 => "Mode A/C interrogations".to_owned(),
                -3 => "intermode all-calls".to_owned(),
                _ => format!("interrogator {}", key_text(key)),
            };
            self.out_text.push_str(&format!("{sec:.3} heard {line}\n"));
        }
        p.count += 1;
        match what {
            0 => p.all_calls += 1,
            1 => p.roll_calls += 1,
            2 => p.mode_a += 1,
            3 => p.mode_c += 1,
            _ => p.intermode += 1,
        }
        p.last_sec = sec;
        s.recent.push_back(sec);
        while s.recent.front().is_some_and(|&t| t < sec - 10.0) {
            s.recent.pop_front();
        }
        if !main_beam {
            s.pub_.sidelobe += 1;
            return;
        }
        if level < s.pub_.level_db - 6.0 {
            return; // a roll-call to an aircraft elsewhere, a sidelobe: not our main beam
        }
        s.pub_.level_db = s.pub_.level_db.max(level);
        close_burst(s, sec);
        s.burst.push(sec);
    }

    fn record(&mut self, e: UplinkEvent) {
        if self.keep_events && self.events.len() < 100_000 {
            self.events.push(e.clone());
        }
        let c = &mut self.counts;
        match e.kind {
            3 => {
                c.mode_s_sidelobe += 1;
                c.bad += 1;
                return;
            }
            4 => {
                c.bad += 1;
                return;
            }
            _ => {}
        }
        c.ok += 1;
        self.snr_db = e.level_db - db(self.noise_rms);
        self.last_decode = e.sec;
        if e.kind == 0 || e.kind == 1 {
            if e.kind == 1 {
                if e.p4 == 2 {
                    c.intermode_acs += 1;
                } else {
                    c.intermode_ac += 1;
                }
            } else {
                if e.ac_mode == 'A' {
                    c.mode_a += 1;
                } else {
                    c.mode_c += 1;
                }
                if e.sidelobe {
                    c.mode_ac_sidelobe += 1;
                }
            }
            let what = if e.kind == 1 {
                4
            } else if e.ac_mode == 'A' {
                2
            } else {
                3
            };
            self.hit(
                if e.kind == 1 { -3 } else { -1 },
                e.sec,
                e.level_db,
                !e.sidelobe,
                what,
            );
            return;
        }
        let Some(u) = e.msg else { return };
        c.mode_s += 1;
        c.uf[(u.uf & 31) as usize] += 1;
        self.cfo_acc += e.cfo_hz;
        self.cfo_n += 1;
        let text = msg::describe(&u);
        let key = if u.ii >= 0 {
            u.ii
        } else if u.si >= 0 {
            100 + u.si
        } else {
            -2
        };
        if key != -2 {
            self.hit(key, e.sec, e.level_db, true, if u.uf == 11 { 0 } else { 1 });
        }
        let mut d = Decode::new(
            super::ID,
            if u.uf == 11 {
                format!("UF11 {text}")
            } else {
                format!("UF{} {:06X}: {text}", u.uf, u.addr)
            },
        )
        .field("uf", u.uf)
        .field("time_s", format!("{:.6}", e.sec))
        .field("level_dbfs", format!("{:.1}", e.level_db))
        .field("cfo_hz", format!("{:.0}", e.cfo_hz));
        if u.uf != 11 {
            d = d.field("address", format!("{:06X}", u.addr));
        }
        let ic = msg::ic_text(&u);
        if !ic.is_empty() {
            d = d.field("interrogator", ic);
        }
        if u.bds1 > 0 {
            d = d.field("bds", msg::bds_text(u.bds1, u.bds2));
        }
        if u.ra {
            d = d
                .field("ra_from", format!("{:06X}", u.mid))
                .field("vrc", msg::vrc_text(u.vrc))
                .field("cvc", msg::cvc_text(u.cvc));
        }
        let hex: String = u.b[..u.nbits / 8]
            .iter()
            .map(|b| format!("{b:02X}"))
            .collect();
        d = d.field("hex", hex);
        self.out_decodes.push(d);
        self.push_log(format!("{:.3} UF{} {}", e.sec, u.uf, text));
        if u.uf == 11 {
            return;
        }
        if !self.acs.contains_key(&u.addr)
            && self.acs.len() >= AIRCRAFT_KEEP
            && let Some((&old, _)) = self
                .acs
                .iter()
                .min_by(|a, b| a.1.last_sec.total_cmp(&b.1.last_sec))
        {
            self.acs.remove(&old);
        }
        let p = self.acs.entry(u.addr).or_default();
        if p.count == 0 {
            p.addr = u.addr;
            p.first_sec = e.sec;
        }
        p.count += 1;
        p.confirmed = p.count >= 2;
        p.uf[(u.uf & 31) as usize] += 1;
        p.last_sec = e.sec;
        p.level_db = e.level_db;
        if u.bds1 >= 0 {
            let r = if u.bds1 == 0 {
                "AICB".to_owned()
            } else {
                msg::bds_text(u.bds1, u.bds2)
            };
            if !p.registers.contains(&r) && p.registers.len() < 64 {
                p.registers.push(r);
            }
        }
        if key != -2 && !p.codes.contains(&key) {
            p.codes.push(key);
            p.interrogators = p
                .codes
                .iter()
                .map(|&c| key_text(c))
                .collect::<Vec<_>>()
                .join(", ");
        }
        if u.uf == 0 || u.uf == 16 {
            let text = if u.uf == 0 {
                format!(
                    "ACAS surveillance of {:06X}{}",
                    u.addr,
                    if u.aq != 0 { " (acquisition)" } else { "" }
                )
            } else if u.ra {
                format!(
                    "RA coordination {:06X} -> {:06X}: {}, {}",
                    u.mid,
                    u.addr,
                    msg::vrc_text(u.vrc),
                    msg::cvc_text(u.cvc)
                )
            } else {
                text
            };
            self.tcas.push_back(Tcas {
                sec: e.sec,
                uf: u.uf,
                from: if u.ra { u.mid } else { 0 },
                to: u.addr,
                text,
            });
            if self.tcas.len() > TCAS_KEEP {
                self.tcas.pop_front();
            }
        }
    }

    fn push_log(&mut self, l: String) {
        self.out_text.push_str(&l);
        self.out_text.push('\n');
        self.log.push_back(l);
        if self.log.len() > LOG_KEEP {
            self.log.pop_front();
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

    fn tables(&mut self, out: &mut RxOutput) {
        let now = self.time_sec();
        let ints = self.interrogators();
        let rate_of = |k: i32, ints: &BTreeMap<i32, IntState>| {
            ints.get(&k)
                .map(|s| s.recent.iter().filter(|&&t| t >= now - 10.0).count() as f32 / 10.0)
                .unwrap_or(0.0)
        };
        let keys: Vec<i32> = self.ints.keys().copied().collect();
        let rows = ints
            .iter()
            .zip(keys)
            .map(|(i, k)| {
                let name = match i.kind {
                    1 => "Mode A/C".to_owned(),
                    2 => "intermode all-calls".to_owned(),
                    _ => key_text(k),
                };
                vec![
                    name,
                    match i.kind {
                        0 => "Mode S",
                        1 => "Mode A/C",
                        _ => "Mode A/C/S",
                    }
                    .to_owned(),
                    i.count.to_string(),
                    i.all_calls.to_string(),
                    i.roll_calls.to_string(),
                    i.mode_a.to_string(),
                    i.mode_c.to_string(),
                    i.intermode.to_string(),
                    i.sidelobe.to_string(),
                    format!("{:.1}", rate_of(k, &self.ints)),
                    if i.period_sec > 0.0 {
                        format!("{:.2}", i.period_sec)
                    } else {
                        "-".into()
                    },
                    format!("{:.1}", i.level_db),
                    format!("{:.1}", now - i.last_sec),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "interrogators".into(),
            title: "Interrogators".into(),
            columns: [
                "Interrogator",
                "Type",
                "Count",
                "All-calls",
                "Roll-calls",
                "Mode A",
                "Mode C",
                "Intermode",
                "Sidelobe",
                "Rate /s",
                "Rotation s",
                "Level dBFS",
                "Age s",
            ]
            .map(String::from)
            .to_vec(),
            rows,
        });
        let rows = self
            .aircraft()
            .iter()
            .take(400)
            .map(|a| {
                let ufs: Vec<String> =
                    a.uf.iter()
                        .enumerate()
                        .filter(|x| *x.1 > 0)
                        .map(|(u, n)| format!("UF{u}x{n}"))
                        .collect();
                vec![
                    format!("{:06X}", a.addr),
                    a.count.to_string(),
                    ufs.join(" "),
                    a.registers.join(" "),
                    a.interrogators.clone(),
                    if a.confirmed { "yes" } else { "once" }.to_owned(),
                    format!("{:.1}", a.level_db),
                    format!("{:.1}", now - a.last_sec),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "aircraft".into(),
            title: "Aircraft interrogated".into(),
            columns: [
                "Address",
                "Count",
                "Formats",
                "Registers asked",
                "Interrogators",
                "Confirmed",
                "Level dBFS",
                "Age s",
            ]
            .map(String::from)
            .to_vec(),
            rows,
        });
        let rows = self
            .tcas
            .iter()
            .rev()
            .take(100)
            .map(|t| {
                vec![
                    format!("{:.3}", t.sec),
                    format!("UF{}", t.uf),
                    if t.from != 0 {
                        format!("{:06X}", t.from)
                    } else {
                        String::new()
                    },
                    format!("{:06X}", t.to),
                    t.text.clone(),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "tcas".into(),
            title: "TCAS / ACAS".into(),
            columns: ["Time s", "Format", "From", "To", "Message"]
                .map(String::from)
                .to_vec(),
            rows,
        });
        let c = &self.counts;
        let mut rows = vec![
            vec!["Mode S decoded".into(), c.mode_s.to_string()],
            vec!["Mode S not decoded".into(), c.bad.to_string()],
            vec!["Mode S sidelobe (P5)".into(), c.mode_s_sidelobe.to_string()],
            vec!["Mode A".into(), c.mode_a.to_string()],
            vec!["Mode C".into(), c.mode_c.to_string()],
            vec![
                "Mode A/C sidelobe (suppressed)".into(),
                c.mode_ac_sidelobe.to_string(),
            ],
            vec!["Intermode A/C/S".into(), c.intermode_acs.to_string()],
            vec!["Intermode A/C only".into(), c.intermode_ac.to_string()],
            vec!["Pulses (P1 candidates)".into(), c.pulses.to_string()],
            vec!["Noise dBFS".into(), format!("{:.1}", self.noise_db())],
            vec![
                "Mean carrier offset Hz".into(),
                format!("{:.0}", self.mean_cfo()),
            ],
        ];
        for (u, n) in c.uf.iter().enumerate() {
            if *n > 0 {
                rows.push(vec![format!("UF{u}"), n.to_string()]);
            }
        }
        out.tables.push(TableOut {
            key: "counts".into(),
            title: "Counts".into(),
            columns: vec!["What".into(), "Count".into()],
            rows,
        });
    }
}

fn close_burst(s: &mut IntState, now: f64) {
    let Some(&last) = s.burst.last() else { return };
    if now - last <= 0.3 {
        return;
    }
    let c = s.burst.iter().sum::<f64>() / s.burst.len() as f64;
    s.centres.push_back(c);
    if s.centres.len() > 24 {
        s.centres.pop_front();
    }
    s.pub_.bursts += 1;
    s.pub_.last_burst_sec = c;
    s.burst.clear();
    let mut dif: Vec<f64> = s
        .centres
        .iter()
        .zip(s.centres.iter().skip(1))
        .map(|(a, b)| b - a)
        .filter(|x| *x > 0.8 && *x < 30.0)
        .collect();
    if !dif.is_empty() {
        let h = dif.len() / 2;
        dif.select_nth_unstable_by(h, |a, b| a.total_cmp(b));
        s.pub_.period_sec = dif[h] as f32;
    }
}
