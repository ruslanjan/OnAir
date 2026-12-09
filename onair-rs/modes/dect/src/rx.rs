// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DECT monitor: port of `core/src/dect/dect_rx.cpp`. One carrier: low-pass, resampling to 4 samples per bit, FM
//! discriminator, burst detection on the power, the S-field (both sync words) and the A-field CRC at every alignment
//! near the burst start. Base stations are found from their Nt beacons (RFPI); Qt and other tails are given to the
//! base whose bursts sit at the same frame phase. Receive only; the B-field is not decoded.

use crate::proto::*;
use crate::{ID, RATE};
use onair_core::{Complex32, Decode, Hz, ModeId, Receiver, RxOutput, RxStatus, TableOut};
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

    fn decode_dir(&mut self, cd: Cand, from_base: bool) -> bool {
        let known = if from_base { SYNC_RFP } else { SYNC_PP };
        let kbit = |k: i64| (known >> (SYNC_BITS - 1 - k)) & 1 != 0;
        struct Ph {
            c: i64,
            eye: f64,
            m1: f64,
            m0: f64,
            errs: u32,
        }
        let end = self.base + self.fb.len() as i64;
        let mut ph = Vec::with_capacity((2 * SEARCH + 1) as usize);
        // the sync correlation is flat near its peak (Gaussian filtering): try the offsets around it too
        for d in -SEARCH..=SEARCH {
            let c = cd.at + d;
            if c - (SYNC_BITS - 1) * SPS < self.base || c + NEED - 8 > end {
                continue;
            }
            let (mut m1, mut m0, mut n1, mut n0) = (0f64, 0f64, 0, 0);
            for k in 0..SYNC_BITS {
                let v = f64::from(self.at(c - (SYNC_BITS - 1 - k) * SPS));
                if kbit(k) {
                    m1 += v;
                    n1 += 1;
                } else {
                    m0 += v;
                    n0 += 1;
                }
            }
            m1 /= f64::from(n1);
            m0 /= f64::from(n0);
            let thr = (m1 + m0) / 2.0;
            let errs = (0..SYNC_BITS)
                .filter(|&k| (f64::from(self.at(c - (SYNC_BITS - 1 - k) * SPS)) > thr) != kbit(k))
                .count() as u32;
            ph.push(Ph {
                c,
                eye: m1 - m0,
                m1,
                m0,
                errs,
            });
        }
        if ph.is_empty() {
            return false;
        }
        ph.sort_by(|a, b| b.eye.total_cmp(&a.eye));
        let best_errs = ph.iter().map(|p| p.errs).min().unwrap_or(99);
        for p in &ph {
            // the S-field at this alignment must be the pattern too (a CRC alone passes by chance 1 in 30000)
            if p.errs > 3 {
                continue;
            }
            let thr = (p.m1 + p.m0) / 2.0;
            let mut raw = 0u64;
            for j in 0..64 {
                raw = (raw << 1) | u64::from(f64::from(self.at(p.c + (j + 1) * SPS)) > thr);
            }
            let a = parse_afield(raw);
            if !a.crc_ok {
                continue;
            }
            // levels and noise from the 96 known bits (S-field and A-field: their values are now certain)
            let bit_at = |k: i64| {
                if k < SYNC_BITS {
                    kbit(k)
                } else {
                    (raw >> (63 - (k - SYNC_BITS))) & 1 != 0
                }
            };
            let n = SYNC_BITS + 64;
            let (mut h1, mut h0, mut c1, mut c0) = (0f64, 0f64, 0u32, 0u32);
            for k in 0..n {
                let v = f64::from(self.at(p.c - (SYNC_BITS - 1 - k) * SPS));
                if bit_at(k) {
                    h1 += v;
                    c1 += 1;
                } else {
                    h0 += v;
                    c0 += 1;
                }
            }
            h1 /= f64::from(c1.max(1));
            h0 /= f64::from(c0.max(1));
            let mut var = 0f64;
            for k in 0..n {
                let v = f64::from(self.at(p.c - (SYNC_BITS - 1 - k) * SPS));
                let e = v - if bit_at(k) { h1 } else { h0 };
                var += e * e;
            }
            var /= n as f64;
            let p_end = p.c + 65 * SPS;
            self.skip_until_pkt = p_end;
            let lo = (p.c - SYNC_BITS * SPS).max(self.base);
            let hi = p_end.min(end);
            let (mut pw, mut np) = (0f64, 0u32);
            for k in lo..hi {
                pw += f64::from(self.pb[(k - self.base) as usize]);
                np += 1;
            }
            let rssi = (10.0 * (pw / f64::from(np.max(1)) + 1e-20).log10()) as f32;
            let dev = (h1 - h0) / 2.0;
            let snr = if var > 0.0 {
                10.0 * (dev * dev / var).log10()
            } else {
                40.0
            };
            let first = self.stats.blocks_ok == 0;
            self.stats.snr_db = if first {
                snr
            } else {
                0.8 * self.stats.snr_db + 0.2 * snr
            };
            self.thr_avg = if first {
                thr
            } else {
                0.9 * self.thr_avg + 0.1 * thr
            };
            self.stats.cfo_hz = self.thr_avg;
            let sec = (p.c - SYNC_BITS * SPS) as f64 / OUT_RATE;
            self.accept(a, from_base, rssi, sec);
            return true;
        }
        // no alignment gave a good CRC: a sync-like pattern in noise, or a damaged burst
        if best_errs <= 1 {
            if from_base {
                self.stats.base_bursts += 1;
            } else {
                self.stats.handset_bursts += 1;
            }
            self.stats.blocks_bad += 1;
            return true;
        }
        false
    }

    fn accept(&mut self, a: AField, from_base: bool, rssi: f32, sec: f64) {
        let st = &mut self.stats;
        st.blocks_ok += 1;
        if from_base {
            st.base_bursts += 1;
        } else {
            st.handset_bursts += 1;
        }
        if a.crc_inverted {
            st.crc_inverted += 1;
        } else {
            st.crc_plain += 1;
        }
        self.last_good = self.sig_sec();
        self.log.push_front(LogEntry {
            sec,
            from_base,
            ta: a.ta,
            tail: a.tail,
            rssi,
        });
        self.log.truncate(LOG_MAX);
        let frame_ph = sec.rem_euclid(FRAME_SEC);
        let mut bi = None;
        let mut new_base = false;
        if from_base {
            if a.ta == TA_NT || a.ta == TA_NT_CL {
                let r = rfpi_of(a.tail);
                bi = self.bases.iter().position(|b| b.rfpi.value == r.value);
                if bi.is_none() {
                    if self.bases.len() >= BASE_MAX {
                        // the C++ dropped the newest entry; drop the one heard longest ago
                        if let Some(old) = (0..self.bases.len()).min_by(|&x, &y| {
                            self.bases[x].last_sec.total_cmp(&self.bases[y].last_sec)
                        }) {
                            self.bases.remove(old);
                        }
                    }
                    self.bases.push(BaseInfo {
                        rfpi: r,
                        slots_mask: 0,
                        rssi,
                        frames: 0,
                        nt_seen: 0,
                        qt_seen: 0,
                        qt_last: None,
                        first_sec: sec,
                        last_sec: sec,
                        phase: Some(frame_ph),
                    });
                    bi = Some(self.bases.len() - 1);
                    new_base = true;
                    log::info!("DECT: new base station {}", hex40(r.value));
                }
                if let Some(i) = bi {
                    self.bases[i].nt_seen += 1;
                    self.bases[i].phase = Some(frame_ph);
                }
            } else {
                // the other tails belong to the base station that sends in this slot of the frame
                bi = self.bases.iter().position(|b| {
                    b.phase.is_some_and(|p| {
                        let d = (frame_ph - p).abs();
                        d.min(FRAME_SEC - d) < 150e-6
                    })
                });
                if let Some(i) = bi.filter(|_| a.ta == TA_QT) {
                    self.bases[i].qt_seen += 1;
                    self.bases[i].qt_last = Some(a.tail);
                }
            }
        }
        let mut slot = None;
        if let Some(i) = bi {
            let b = &mut self.bases[i];
            b.frames += 1;
            b.rssi = rssi;
            b.last_sec = sec;
            let slot_len = FRAME_SEC / SLOTS as f64;
            let rel =
                ((sec - b.first_sec).max(0.0) + slot_len * 0.5).rem_euclid(FRAME_SEC) / slot_len;
            let s = (rel as usize) % SLOTS;
            b.slots_mask |= 1 << s;
            slot = Some(s);
        }
        self.emit(a, from_base, rssi, sec, bi, slot, new_base);
    }

    #[allow(clippy::too_many_arguments)]
    fn emit(
        &mut self,
        a: AField,
        from_base: bool,
        rssi: f32,
        sec: f64,
        bi: Option<usize>,
        slot: Option<usize>,
        new_base: bool,
    ) {
        let key = (
            a.tail | (u64::from(a.ta) << 40) | (u64::from(from_base) << 43),
            bi.map(|i| self.bases[i].rfpi.value),
        );
        if self
            .seen
            .get(&key)
            .is_some_and(|&t| sec >= t && sec - t < REPEAT_SEC)
        {
            return;
        }
        if self.seen.len() >= DEDUP_MAX {
            self.seen.retain(|_, t| sec - *t < REPEAT_SEC);
            if self.seen.len() >= DEDUP_MAX {
                self.seen.clear();
            }
        }
        self.seen.insert(key, sec);
        let who = if from_base { "base" } else { "handset" };
        let mut summary = format!("{who} {}: {}", tail_name(a.ta), hex40(a.tail));
        let mut d = Decode::new(ID, "")
            .field("from", who)
            .field("tail type", tail_name(a.ta))
            .field("tail", hex40(a.tail))
            .field("q1", a.q1)
            .field("ba", a.ba)
            .field("q2", a.q2)
            .field(
                "crc",
                if a.crc_inverted {
                    "complemented"
                } else {
                    "plain"
                },
            )
            .field("dBFS", format!("{rssi:.1}"))
            .field("time s", format!("{sec:.6}"));
        if from_base && (a.ta == TA_NT || a.ta == TA_NT_CL) {
            let r = rfpi_of(a.tail);
            summary = format!(
                "{}base station RFPI {} (class {}{})",
                if new_base { "new " } else { "" },
                hex40(r.value),
                arc_name(r.arc),
                r.emc
                    .map_or(String::new(), |e| format!(", manufacturer code {e}"))
            );
            d = d
                .field("rfpi", hex40(r.value))
                .field("access rights class", arc_name(r.arc));
            if let (Some(emc), Some(fpn), Some(rpn)) = (r.emc, r.fpn, r.rpn) {
                d = d.field("emc", emc).field("fpn", fpn).field("rpn", rpn);
            }
        } else if let Some(i) = bi {
            let r = hex40(self.bases[i].rfpi.value);
            summary.push_str(&format!(" (base {r})"));
            d = d.field("base rfpi", r);
        }
        if let Some(s) = slot {
            d = d.field("slot", s);
        }
        if let Some((b, n)) = self.band {
            d = d.field(
                "carrier",
                format!("{n} ({:.3} MHz, {})", self.channel_mhz, BANDS[b].name),
            );
        }
        d.summary = summary;
        self.pending.push(d);
    }

    fn report(&mut self) {
        self.level_db = if self.n_power > 0 {
            (10.0 * (self.power / self.n_power as f64 + 1e-20).log10()) as f32
        } else {
            -200.0
        };
        self.power = 0.0;
        self.n_power = 0;
        self.tables_due = true;
    }

    fn summary(&self) -> String {
        let s = &self.stats;
        let mut t = if s.blocks_ok == 0 && s.base_bursts + s.handset_bursts == 0 {
            "listening for DECT on the carrier".to_string()
        } else {
            format!(
                "{} base stations, {} base / {} handset bursts",
                self.bases.len(),
                s.base_bursts,
                s.handset_bursts
            )
        };
        if let Some((b, n)) = self.band {
            t.push_str(&format!(
                ", carrier {n} ({:.3} MHz, {})",
                self.channel_mhz, BANDS[b].id
            ));
        }
        t
    }

    fn tables(&self, out: &mut RxOutput) {
        let now = self.sig_sec();
        let rows = self
            .bases()
            .into_iter()
            .map(|b| {
                let slots: Vec<String> = (0..SLOTS)
                    .filter(|s| b.slots_mask >> s & 1 != 0)
                    .map(|s| s.to_string())
                    .collect();
                vec![
                    hex40(b.rfpi.value),
                    arc_name(b.rfpi.arc).to_string(),
                    b.rfpi.emc.map_or(String::new(), |v| v.to_string()),
                    b.rfpi.fpn.map_or(String::new(), |v| v.to_string()),
                    format!("{:.0}", b.rssi),
                    slots.join(", "),
                    b.frames.to_string(),
                    b.nt_seen.to_string(),
                    b.qt_seen.to_string(),
                    b.qt_last.map_or(String::new(), hex40),
                    format!("{:.1} s ago", (now - b.last_sec).max(0.0)),
                ]
            })
            .collect();
        let cols = |c: &[&str]| c.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        out.tables.push(TableOut {
            key: "bases".into(),
            title: "Base stations".into(),
            columns: cols(&[
                "RFPI",
                "Class",
                "EMC",
                "FPN",
                "dBFS",
                "Slots",
                "Bursts",
                "Nt",
                "Qt",
                "System info",
                "Heard",
            ]),
            rows,
        });
        out.tables.push(TableOut {
            key: "log".into(),
            title: "Burst log".into(),
            columns: cols(&["Time s", "From", "dBFS", "Tail", "Content"]),
            rows: self
                .log
                .iter()
                .map(|l| {
                    vec![
                        format!("{:.6}", l.sec),
                        if l.from_base { "base" } else { "handset" }.to_string(),
                        format!("{:.0}", l.rssi),
                        tail_name(l.ta).to_string(),
                        hex40(l.tail),
                    ]
                })
                .collect(),
        });
        let s = &self.stats;
        let kv = |k: &str, v: String| vec![k.to_string(), v];
        out.tables.push(TableOut {
            key: "channel".into(),
            title: "Channel".into(),
            columns: cols(&["Item", "Value"]),
            rows: vec![
                kv(
                    "carrier",
                    self.band.map_or("-".into(), |(b, n)| {
                        format!("{n} ({:.3} MHz, {})", self.channel_mhz, BANDS[b].name)
                    }),
                ),
                kv("A-fields good", s.blocks_ok.to_string()),
                kv("A-fields bad CRC", s.blocks_bad.to_string()),
                kv("base bursts", s.base_bursts.to_string()),
                kv("handset bursts", s.handset_bursts.to_string()),
                kv(
                    "CRC plain / complemented",
                    format!("{} / {}", s.crc_plain, s.crc_inverted),
                ),
                kv("carrier offset", format!("{:.1} kHz", s.cfo_hz / 1e3)),
                kv("SNR", format!("{:.1} dB", s.snr_db)),
            ],
        });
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
