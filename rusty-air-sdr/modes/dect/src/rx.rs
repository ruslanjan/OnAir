// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DECT monitor: port of `core/src/dect/dect_rx.cpp`. One carrier: low-pass, resampling to 4 samples per bit, FM
//! discriminator, burst detection on the power, the S-field (both sync words) and the A-field CRC at every alignment
//! near the burst start. Base stations are found from their Nt beacons (RFPI); Qt and other tails are given to the
//! base whose bursts sit at the same frame phase. Receive only; the B-field is not decoded.

use crate::proto::*;
use crate::{ID, RATE};
use rusty_air_sdr_core::{Complex32, Decode, Hz, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use std::collections::{HashMap, VecDeque};
use std::f64::consts::PI;

/// Demodulator rate: 4 samples per bit.
const OUT_RATE: f64 = 4.608e6;
const SPS: i64 = 4;
const SYNC_BITS: i64 = 32;
const MEAN: usize = (SYNC_BITS * SPS) as usize;
/// Alignments tried each side of the estimated end of the S-field, samples.
const SEARCH: i64 = 80;
/// Samples after the sync a candidate waits for (the A-field).
const NEED: i64 = (64 + 2) * SPS + 8 + SEARCH;
/// Samples after a candidate's estimate that its latest alignment reads: a candidate waits for all of them (the C++
/// waited for `NEED` only, so the alignments late in the search were tried or not depending on the block size).
const LOOK: i64 = SEARCH + NEED - 8;
const HIST: i64 = SYNC_BITS * SPS + 16 + SEARCH;
const BASE_MAX: usize = 60;
const LOG_MAX: usize = 300;
const CANDS_MAX: usize = 4096;
/// The same A-field content gives a new decode only after this many seconds.
const REPEAT_SEC: f64 = 10.0;
const DEDUP_MAX: usize = 1024;

/// A base station heard on this carrier.
#[derive(Debug, Clone, PartialEq)]
pub struct BaseInfo {
    pub rfpi: Rfpi,
    /// Bit n: a burst in slot n counted from the first one heard (active calls fill more slots).
    pub slots_mask: u32,
    pub rssi: f32,
    /// Beacons with a good CRC.
    pub frames: u64,
    pub nt_seen: u64,
    pub qt_seen: u64,
    /// The last system-information tail.
    pub qt_last: Option<u64>,
    pub first_sec: f64,
    pub last_sec: f64,
    /// Frame phase of its bursts, s.
    phase: Option<f64>,
}

/// One entry of the burst log.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LogEntry {
    pub sec: f64,
    pub from_base: bool,
    pub ta: u8,
    pub tail: u64,
    pub rssi: f32,
}

/// Counters.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Stats {
    /// A-fields with a good CRC.
    pub blocks_ok: u64,
    /// Sync words found whose A-field CRC failed.
    pub blocks_bad: u64,
    pub base_bursts: u64,
    pub handset_bursts: u64,
    pub crc_plain: u64,
    pub crc_inverted: u64,
    /// Carrier offset estimate, Hz.
    pub cfo_hz: f64,
    pub snr_db: f64,
}

#[derive(Clone, Copy)]
struct Cand {
    at: i64,
}

/// The DECT receiver.
pub struct DectReceiver {
    rate: f64,
    // front end: low-pass and linear-interpolation resampler to OUT_RATE
    taps: Vec<f32>,
    hr: Vec<f32>,
    hi: Vec<f32>,
    hp: usize,
    step: f64,
    n_in: i64,
    out_k: i64,
    y_f: Complex32,
    prev_y: Complex32,
    // demodulator
    boxf: [f32; SPS as usize],
    box_pos: usize,
    box_sum: f32,
    pw_buf: [f32; MEAN],
    pw_pos: usize,
    pw_sum: f64,
    noise_floor: f64,
    fb: Vec<f32>,
    pb: Vec<f32>,
    base: i64,
    g: i64,
    skip_until_pkt: i64,
    cands: VecDeque<Cand>,
    burst_on: bool,
    // results
    stats: Stats,
    bases: Vec<BaseInfo>,
    log: VecDeque<LogEntry>,
    seen: HashMap<(u64, Option<u64>), f64>,
    pending: Vec<Decode>,
    tables_due: bool,
    power: f64,
    n_power: u64,
    level_db: f32,
    next_report: f64,
    last_good: f64,
    thr_avg: f64,
    channel_mhz: f64,
    band: Option<(usize, usize)>,
}

impl Default for DectReceiver {
    fn default() -> Self {
        Self::new()
    }
}

mod decode;

mod report;

impl DectReceiver {
    pub fn new() -> Self {
        Self::with_rate(RATE)
    }

    /// A receiver for input at `rate` (4.608 Msps or more; less is taken as 4.608 Msps).
    pub fn with_rate(rate: f64) -> Self {
        let rate = if rate.is_finite() && rate >= OUT_RATE - 1.0 {
            rate.min(100e6)
        } else {
            OUT_RATE
        };
        let mut r = DectReceiver {
            rate,
            taps: Vec::new(),
            hr: Vec::new(),
            hi: Vec::new(),
            hp: 0,
            step: 1.0,
            n_in: 0,
            out_k: 0,
            y_f: Complex32::default(),
            prev_y: Complex32::default(),
            boxf: [0.0; SPS as usize],
            box_pos: 0,
            box_sum: 0.0,
            pw_buf: [0.0; MEAN],
            pw_pos: 0,
            pw_sum: 0.0,
            noise_floor: 1e30,
            fb: Vec::new(),
            pb: Vec::new(),
            base: 0,
            g: -1,
            skip_until_pkt: 0,
            cands: VecDeque::new(),
            burst_on: false,
            stats: Stats::default(),
            bases: Vec::new(),
            log: VecDeque::new(),
            seen: HashMap::new(),
            pending: Vec::new(),
            tables_due: false,
            power: 0.0,
            n_power: 0,
            level_db: -200.0,
            next_report: 0.0,
            last_good: -100.0,
            thr_avg: 0.0,
            channel_mhz: 0.0,
            band: None,
        };
        r.init_front();
        r.reset_demod();
        r
    }

    fn init_front(&mut self) {
        let rate = self.rate;
        self.step = rate / OUT_RATE;
        let l = ((13.0 * rate / 1e6).ceil() as usize).max(15) | 1;
        let fc = 650e3 / rate; // the GFSK main lobe (about +-0.7 MHz) passes
        let mut taps = vec![0f32; l];
        let mut sum = 0.0;
        for (i, t) in taps.iter_mut().enumerate() {
            let m = i as f64 - (l - 1) as f64 / 2.0;
            let s = if m == 0.0 {
                2.0 * fc
            } else {
                (2.0 * PI * fc * m).sin() / (PI * m)
            };
            let w = 0.54 - 0.46 * (2.0 * PI * i as f64 / (l - 1) as f64).cos();
            *t = (s * w) as f32;
            sum += s * w;
        }
        for t in taps.iter_mut() {
            *t = (f64::from(*t) / sum) as f32;
        }
        taps.reverse();
        self.taps = taps;
        self.hr = vec![0.0; 2 * l];
        self.hi = vec![0.0; 2 * l];
        self.hp = 0;
        self.out_k = 0;
        self.n_in = 0;
        self.y_f = Complex32::default();
        self.prev_y = Complex32::default();
    }

    fn reset_demod(&mut self) {
        self.boxf = [0.0; SPS as usize];
        self.box_pos = 0;
        self.box_sum = 0.0;
        self.pw_buf = [0.0; MEAN];
        self.pw_pos = 0;
        self.pw_sum = 0.0;
        self.noise_floor = 1e30;
        self.fb.clear();
        self.pb.clear();
        self.base = 0;
        self.g = -1;
        self.skip_until_pkt = 0;
        self.cands.clear();
        self.burst_on = false;
    }

    /// Counters.
    pub fn stats(&self) -> Stats {
        self.stats
    }

    /// Base stations, most recently heard first.
    pub fn bases(&self) -> Vec<BaseInfo> {
        let mut v = self.bases.clone();
        v.sort_by(|a, b| b.last_sec.total_cmp(&a.last_sec));
        v
    }

    /// The burst log, newest first.
    pub fn log(&self) -> impl Iterator<Item = &LogEntry> {
        self.log.iter()
    }

    fn sig_sec(&self) -> f64 {
        self.n_in as f64 / self.rate
    }

    #[inline]
    fn input(&mut self, v: Complex32) {
        let l = self.taps.len();
        self.hr[self.hp] = v.re;
        self.hr[self.hp + l] = v.re;
        self.hi[self.hp] = v.im;
        self.hi[self.hp + l] = v.im;
        self.hp = if self.hp + 1 == l { 0 } else { self.hp + 1 };
        let i = self.n_in;
        let t = self.out_k as f64 * self.step;
        let f = t.floor() as i64;
        if i != f && i != f + 1 {
            return;
        }
        let (mut re, mut im) = (0f32, 0f32);
        let hr = &self.hr[self.hp..self.hp + l];
        let hi = &self.hi[self.hp..self.hp + l];
        for ((&t, &a), &b) in self.taps.iter().zip(hr).zip(hi) {
            re += t * a;
            im += t * b;
        }
        let y = Complex32::new(re, im);
        loop {
            let t = self.out_k as f64 * self.step;
            let f = t.floor() as i64;
            let fr = (t - f as f64) as f32;
            if i == f {
                self.y_f = y;
                if fr < 1e-6 {
                    self.out_k += 1;
                    self.demod(y);
                    continue;
                }
                break;
            }
            if i == f + 1 {
                self.out_k += 1;
                let yi = self.y_f * (1.0 - fr) + y * fr;
                self.demod(yi);
                continue;
            }
            break;
        }
    }

    #[inline]
    fn demod(&mut self, y: Complex32) {
        let z = y * self.prev_y.conj();
        self.prev_y = y;
        let f_hz = (z.im.atan2(z.re) as f64 * (OUT_RATE / (2.0 * PI))) as f32;
        self.box_sum += f_hz - self.boxf[self.box_pos];
        self.boxf[self.box_pos] = f_hz;
        self.box_pos = (self.box_pos + 1) % SPS as usize;
        let s = self.box_sum / SPS as f32;
        let pw = y.norm_sqr();
        self.pw_sum += f64::from(pw) - f64::from(self.pw_buf[self.pw_pos]);
        self.pw_buf[self.pw_pos] = pw;
        self.pw_pos = (self.pw_pos + 1) % MEAN;
        if self.pw_pos == 0 {
            // the running sums drift: recompute them once per window
            self.pw_sum = self.pw_buf.iter().map(|&v| f64::from(v)).sum();
            self.box_sum = self.boxf.iter().sum();
        }
        let p_avg = (self.pw_sum / MEAN as f64).max(1e-12);
        if self.g >= MEAN as i64 {
            if p_avg < self.noise_floor {
                self.noise_floor = p_avg;
            } else {
                self.noise_floor += (p_avg - self.noise_floor) * 2e-7;
            }
        }
        self.fb.push(s);
        self.pb.push(pw);
        self.g += 1;
        // a burst: the power over 32 bits rises well above the floor. The S-field ends about 22 bits after that
        // point (it depends on the signal level), so the decoder tries every alignment within +-20 bits of it.
        if self.g >= MEAN as i64 {
            if !self.burst_on && p_avg > 6.0 * self.noise_floor {
                self.burst_on = true;
                if self.cands.len() < CANDS_MAX {
                    self.cands.push_back(Cand {
                        at: self.g + 22 * SPS,
                    });
                }
            } else if self.burst_on && p_avg < 3.0 * self.noise_floor {
                self.burst_on = false;
            }
        }
    }

    fn at(&self, k: i64) -> f32 {
        self.fb[(k - self.base) as usize]
    }

    fn run_cands(&mut self) {
        let end = self.base + self.fb.len() as i64;
        while let Some(&c) = self.cands.front() {
            if c.at + LOOK > end {
                break;
            }
            self.cands.pop_front();
            if c.at < self.skip_until_pkt {
                continue;
            }
            if !self.decode_dir(c, true) {
                self.decode_dir(c, false);
            }
        }
        let keep_from = self.cands.front().map_or(end, |c| c.at) - HIST;
        if keep_from - self.base > 65536 {
            let drop = (keep_from - self.base) as usize;
            self.fb.drain(..drop);
            self.pb.drain(..drop);
            self.base += drop as i64;
        }
    }
}

impl Receiver for DectReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let period = 0.25 * self.rate;
        for &x in iq {
            let ok = |v: f32| v.is_finite() && v.abs() < 1e6;
            let v = if ok(x.re) && ok(x.im) {
                x
            } else {
                Complex32::default()
            };
            self.power += f64::from(v.re) * f64::from(v.re) + f64::from(v.im) * f64::from(v.im);
            self.n_power += 1;
            self.input(v);
            self.n_in += 1;
            if self.n_in as f64 >= self.next_report {
                self.run_cands();
                self.next_report += period;
                self.report();
            }
        }
        self.run_cands();
        out.decodes.append(&mut self.pending);
        if self.tables_due {
            self.tables_due = false;
            self.tables(out);
        }
    }

    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.sig_sec() - self.last_good < 5.0,
            level_db: self.level_db,
            snr_db: (self.stats.blocks_ok > 0).then_some(self.stats.snr_db as f32),
            text: self.summary(),
            decodes: self.stats.blocks_ok,
        }
    }

    fn reset(&mut self) {
        self.init_front();
        self.reset_demod();
        self.power = 0.0;
        self.n_power = 0;
        self.next_report = 0.0;
        self.last_good = -100.0;
        self.pending.clear();
        // a new start of the sample clock: the frame phases and times of the bases no longer hold
        for b in &mut self.bases {
            b.first_sec = 0.0;
            b.last_sec = 0.0;
            b.phase = None;
        }
        self.seen.clear();
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let c = center + offset;
        if c.is_finite() && c > 0.0 {
            self.channel_mhz = c / 1e6;
            self.band = band_of(self.channel_mhz);
        } else {
            self.channel_mhz = 0.0;
            self.band = None;
        }
    }
}
