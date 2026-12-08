// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! COSPAS-SARSAT 406 MHz receiver (port of `SarsatReceiver` in `core/src/sarsat/sarsat_rx.cpp`).
//!
//! Burst finder: the input is averaged down to 128 kHz and cut into blocks of 4096 samples (32 ms); a Hann-windowed FFT of each
//! block is searched for one line that stands out from the median bin (the 160 ms unmodulated preamble) and that was not already
//! there a moment ago. A weaker line is found on the sum of the last 4 spectra, and near the carrier of a beacon heard before (its
//! next burst is expected) a lower threshold applies. A burst runs at least 0.62 s from its first line. Its carrier is the median
//! of the first lines; the burst is mixed to 0 Hz, averaged to 32 kHz and demodulated (`demod.rs`). Bursts that fail are kept and
//! summed with the next bursts of the same beacon (repeat combining, 47.5 - 52.5 s apart); a message that needed more than one
//! repaired bit is held until a later burst confirms its identification. Second-generation bursts are found by the SGB detector on
//! a 153.6 kHz stream mixed from 406.050 MHz.

use super::demod::{REPAIR_COST_PER_BIT, SoftBurst, decode_combined, demod_burst};
use super::proto::Beacon;
use super::sgb::{FS as SGB_FS, OFFSET_HZ, SgbDetector};
use crate::util::{Averager, FftBox, nth, parabolic};
use onair_core::{
    Complex32, Decode, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};

const DET: f64 = 128_000.0;
const RING: usize = 262_144;
const BLOCK: usize = 4096;
const LOG_MAX: usize = 200;

/// One reported beacon.
#[derive(Clone, Debug)]
pub struct Entry {
    pub time_sec: f64,
    pub b: Beacon,
    pub snr_db: f32,
    pub level_db: f32,
    pub cfo_hz: f32,
    pub confirmed_by_repeat: bool,
    pub combined: i32,
}

struct Kept {
    t: f64,
    carrier: f64,
    cands: Vec<Vec<f32>>,
}

struct Held {
    t: f64,
    carrier: f64,
    hex_id: String,
}

pub struct SarsatReceiver {
    mode: ModeId,
    front: Averager,
    sgb_mix: Averager,
    sgb: SgbDetector,
    sgb_on: bool,
    ring: Vec<Complex32>,
    n32: u64,
    win: Vec<f32>,
    fft: FftBox,
    buf: Vec<Complex32>,
    bg: Vec<f32>,
    warm: u32,
    active: bool,
    miss: u32,
    dets: u32,
    false_bank: f64,
    bank_t: f64,
    false_limit: f64,
    false_skipped: u64,
    first_block_start: u64,
    last_det_end: u64,
    line_pow: Vec<f32>,
    peaks: Vec<f64>,
    peak_snr: f32,
    peak_level: f32,
    last_decode_sec: f64,
    kept: Vec<Kept>,
    held: Vec<Held>,
    held_bursts: u64,
    expect: Vec<(f64, f64)>,
    combine_on: bool,
    coherent_on: bool,
    cost_per_bit: f64,
    last4: Vec<Vec<f32>>,
    last4i: usize,
    last4n: u32,
    weak_burst: bool,
    per_min: f64,
    per_max: f64,
    // results
    log: Vec<Entry>,
    blocks_ok: u64,
    blocks_bad: u64,
    bursts: u64,
    cfo_hz: f64,
    snr_db: f32,
    level_db: f32,
    table_dirty: bool,
}

impl SarsatReceiver {
    pub fn new(mode: ModeId, rate: f64) -> Self {
        let win = (0..BLOCK)
            .map(|i| {
                (0.5 - 0.5 * (2.0 * std::f64::consts::PI * i as f64 / BLOCK as f64).cos()) as f32
            })
            .collect();
        SarsatReceiver {
            mode,
            front: Averager::new(rate, DET, 0.0),
            sgb_mix: Averager::new(rate, SGB_FS, OFFSET_HZ),
            sgb: SgbDetector::new(),
            sgb_on: rate >= 153_000.0,
            ring: vec![Complex32::default(); RING],
            n32: 0,
            win,
            fft: FftBox::new(BLOCK),
            buf: vec![Complex32::default(); BLOCK],
            bg: vec![0.0; BLOCK],
            warm: 0,
            active: false,
            miss: 0,
            dets: 0,
            false_bank: 0.0,
            bank_t: 0.0,
            false_limit: 1.0,
            false_skipped: 0,
            first_block_start: 0,
            last_det_end: 0,
            line_pow: Vec::new(),
            peaks: Vec::new(),
            peak_snr: -200.0,
            peak_level: -200.0,
            last_decode_sec: -1e9,
            kept: Vec::new(),
            held: Vec::new(),
            held_bursts: 0,
            expect: Vec::new(),
            combine_on: true,
            coherent_on: true,
            cost_per_bit: REPAIR_COST_PER_BIT,
            last4: Vec::new(),
            last4i: 0,
            last4n: 0,
            weak_burst: false,
            per_min: 47.5,
            per_max: 52.5,
            log: Vec::new(),
            blocks_ok: 0,
            blocks_bad: 0,
            bursts: 0,
            cfo_hz: 0.0,
            snr_db: 0.0,
            level_db: -200.0,
            table_dirty: false,
        }
    }

    fn time_sec(&self) -> f64 {
        self.n32 as f64 / DET
    }

    /// The decoded log, newest first.
    pub fn log(&self) -> &[Entry] {
        &self.log
    }

    /// Repeat combining interval (seconds): tests use a shorter one.
    pub fn set_repeat_period(&mut self, min: f64, max: f64) {
        self.per_min = min.max(1.0);
        self.per_max = max.max(self.per_min);
    }

    fn reset_state(&mut self) {
        self.front.reset();
        self.sgb_mix.reset();
        self.sgb.reset();
        self.n32 = 0;
        self.bg.fill(0.0);
        self.warm = 0;
        self.active = false;
        self.miss = 0;
        self.dets = 0;
        self.peaks.clear();
        self.line_pow.clear();
        self.last_decode_sec = -1e9;
        self.kept.clear();
        self.expect.clear();
        self.held.clear();
        self.last4.clear();
        self.last4i = 0;
        self.last4n = 0;
        self.weak_burst = false;
        self.false_bank = 0.0;
        self.bank_t = 0.0;
    }

    fn corr(a: &[f32], b: &[f32]) -> f64 {
        let (mut ab, mut aa, mut bb) = (0.0f64, 0.0f64, 0.0f64);
        for (x, y) in a.iter().zip(b) {
            ab += *x as f64 * *y as f64;
            aa += *x as f64 * *x as f64;
            bb += *y as f64 * *y as f64;
        }
        if aa > 0.0 && bb > 0.0 {
            ab / (aa * bb).sqrt()
        } else {
            0.0
        }
    }

    /// A failed burst: summed with the kept bursts of the same beacon. Returns the bursts in the sum that decoded (0: kept).
    fn combine(&mut self, t: f64, carrier: f64, mine: Vec<Vec<f32>>) -> (i32, Option<Beacon>) {
        let keep_for = 4.0 * self.per_max + 2.0;
        self.kept.retain(|k| t - k.t <= keep_for);
        let (pmin, pmax) = (self.per_min, self.per_max);
        let periodic =
            |dt: f64| (1..=4).any(|m| dt >= m as f64 * pmin - 0.5 && dt <= m as f64 * pmax + 0.5);
        let mut matched: Vec<usize> = (0..self.kept.len())
            .filter(|&i| {
                (self.kept[i].carrier - carrier).abs() <= 150.0 && periodic(t - self.kept[i].t)
            })
            .collect();
        matched.sort_by(|&a, &b| self.kept[b].t.total_cmp(&self.kept[a].t));
        matched.truncate(3);
        const MIN_CORR: f64 = 0.3;
        let mut bi = 0;
        let mut best_tot = -1.0;
        for (i, m_i) in mine.iter().enumerate() {
            let mut tot = 0.0;
            for &m in &matched {
                let best = self.kept[m]
                    .cands
                    .iter()
                    .map(|kc| Self::corr(m_i, kc))
                    .fold(0.0, f64::max);
                if best >= MIN_CORR {
                    tot += best;
                }
            }
            if tot > best_tot {
                best_tot = tot;
                bi = i;
            }
        }
        if !mine.is_empty() && !matched.is_empty() {
            let mut sum = mine[bi].clone();
            let mut used = Vec::new();
            for &m in &matched {
                let (bj, best) = self.kept[m]
                    .cands
                    .iter()
                    .enumerate()
                    .map(|(j, kc)| (j, Self::corr(&mine[bi], kc)))
                    .fold((0, -1.0), |a, b| if b.1 > a.1 { b } else { a });
                if best < MIN_CORR {
                    continue;
                }
                let o = &self.kept[m].cands[bj];
                for (k, v) in sum.iter_mut().enumerate() {
                    *v += o.get(k).copied().unwrap_or(0.0);
                }
                used.push(m);
                if let Some(b) = decode_combined(&sum, self.cost_per_bit) {
                    used.sort_unstable_by(|a, b| b.cmp(a));
                    let n = used.len() as i32 + 1;
                    for u in used {
                        self.kept.remove(u);
                    }
                    return (n, Some(b));
                }
            }
        }
        self.kept.push(Kept {
            t,
            carrier,
            cands: mine,
        });
        if self.kept.len() > 16 {
            self.kept.remove(0);
        }
        (0, None)
    }

    fn report(&mut self, e: Entry, out: &mut RxOutput) {
        let b = &e.b;
        let mut summary = format!("Beacon {} {}", b.hex_id, b.beacon_type);
        if !b.country.is_empty() {
            summary += &format!(", {}", b.country);
        }
        if b.has_pos {
            summary += &format!(" at {:.4}, {:.4}", b.lat, b.lon);
        }
        let mut d = Decode::new(self.mode, summary)
            .field(
                "generation",
                if b.second {
                    "second (C/S T.018)"
                } else {
                    "first (C/S T.001)"
                },
            )
            .field("hex_id", &b.hex_id)
            .field("protocol", &b.proto_name)
            .field("type", &b.beacon_type)
            .field("country", format!("{} ({})", b.country, b.mid))
            .field("identification", &b.id_text);
        if !b.second {
            d = d
                .field(
                    "message",
                    if b.long_msg {
                        "long (144 bits)"
                    } else {
                        "short (112 bits)"
                    },
                )
                .field(
                    "bch2",
                    if !b.bch2_present {
                        "-"
                    } else if b.bch2_ok {
                        "good"
                    } else {
                        "failed"
                    },
                );
        }
        if b.has_pos {
            d = d
                .field("position", format!("{:.5}, {:.5}", b.lat, b.lon))
                .field("precision_deg", format!("{:.5}", b.pos_precision_deg))
                .at(b.lat, b.lon);
        }
        d = d
            .field("homing_121_5", b.homing)
            .field("self_test", b.self_test)
            .field("bits_repaired", b.corrected)
            .field("snr_db", format!("{:.1}", e.snr_db))
            .field("carrier_hz", format!("{:+.0}", e.cfo_hz));
        if e.combined > 0 {
            d = d.field("combined_bursts", e.combined);
        }
        if e.confirmed_by_repeat {
            d = d.field("confirmed_by_repeat", true);
        }
        if b.second {
            d = d.field("rotating_field", b.rot_id).field("rls", b.rls);
        }
        d = d.field("raw_hex", &b.raw_hex);
        if !b.fixed_bits.is_empty() {
            d = d.field("rx_hex", &b.rx_hex).field(
                "fixed_bits",
                b.fixed_bits
                    .iter()
                    .map(|v| v.to_string())
                    .collect::<Vec<_>>()
                    .join(" "),
            );
        }
        out.decodes.push(d);
        self.log.insert(0, e);
        self.log.truncate(LOG_MAX);
        self.blocks_ok += 1;
        self.last_decode_sec = self.time_sec();
        self.table_dirty = true;
    }

    fn finish_burst(&mut self, out: &mut RxOutput) {
        self.active = false;
        let weak = self.weak_burst;
        self.weak_burst = false;
        if self.dets >= 4 && (self.peak_snr >= 10.0 || weak) && !self.peaks.is_empty() {
            let mut plausible = self.last_det_end > self.first_block_start
                && (self.last_det_end - self.first_block_start) as f64 >= 0.30 * DET
                && self.line_pow.len() >= 8;
            if plausible {
                let mx = self.peaks.iter().copied().fold(f64::MIN, f64::max);
                let mn = self.peaks.iter().copied().fold(f64::MAX, f64::min);
                plausible = mx - mn <= 600.0;
            }
            if plausible {
                let mut pre = self.line_pow[..5].to_vec();
                let mut post = self.line_pow[5..].to_vec();
                let a = nth(&mut pre, 2);
                let k = post.len() / 2;
                let b = nth(&mut post, k);
                plausible = b <= 0.7 * a;
            }
            // CPU guard: a burst that does not look like a beacon is charged a fixed search time, paid back 0.08 s per second
            let now = self.time_sec();
            self.false_bank = (self.false_bank - 0.08 * (now - self.bank_t)).max(0.0);
            self.bank_t = now;
            if !plausible && self.false_bank > self.false_limit {
                self.false_skipped += 1;
                self.clear_burst();
                return;
            }
            let start = self.first_block_start.saturating_sub(8192);
            let from = if self.n32 > (RING - 4096) as u64 && start < self.n32 - (RING - 4096) as u64
            {
                self.n32 - (RING - 4096) as u64
            } else {
                start
            };
            let mut pk: Vec<f64> = self.peaks.iter().take(4).copied().collect();
            pk.sort_by(|a, b| a.total_cmp(b));
            let carrier = pk[pk.len() / 2];
            // mix the carrier to 0 and average 4:1 to 32 kHz
            let mut y = Vec::with_capacity(((self.n32 - from) / 4 + 1) as usize);
            {
                let w = -2.0 * std::f64::consts::PI * carrier / DET;
                let mut ph = 0.0f64;
                let mut acc = Complex32::default();
                for (j, i) in (from..self.n32).enumerate() {
                    let (s, c) = ph.sin_cos();
                    acc +=
                        self.ring[(i % RING as u64) as usize] * Complex32::new(c as f32, s as f32);
                    ph += w;
                    if ph.abs() > 1e4 {
                        ph %= 2.0 * std::f64::consts::PI;
                    }
                    if j & 3 == 3 {
                        y.push(acc * 0.25);
                        acc = Complex32::default();
                    }
                }
            }
            let mut sb = SoftBurst::default();
            let combine_on = self.combine_on;
            let mut got = demod_burst(
                &y,
                0.0,
                if combine_on { Some(&mut sb) } else { None },
                self.coherent_on,
                self.cost_per_bit,
            );
            let mut combined = 0;
            let t_burst = self.first_block_start as f64 / DET;
            let horizon = 4.0 * self.per_max + 2.0;
            if combine_on {
                self.expect
                    .retain(|e| !(t_burst - e.1 > horizon || (e.0 - carrier).abs() <= 60.0));
            }
            let had_soft = !sb.soft.is_empty();
            if got.is_some() && combine_on {
                self.kept
                    .retain(|k| !((k.carrier - carrier).abs() <= 150.0 && t_burst - k.t < horizon));
            } else if combine_on && had_soft {
                let mut mine = vec![std::mem::take(&mut sb.soft)];
                mine.append(&mut sb.alt);
                let (n, b) = self.combine(t_burst, carrier, mine);
                combined = n;
                got = b;
            }
            if combine_on && (got.is_some() || had_soft) {
                self.expect.push((carrier, t_burst));
                if self.expect.len() > 8 {
                    self.expect.remove(0);
                }
            }
            if got.is_some() || plausible || combined > 0 {
                self.bursts += 1;
            }
            // confirmation by repeat: a message that needed more than one repaired bit is held for a second burst
            let mut held = false;
            let mut confirmed = false;
            if let (Some(b), true) = (&got, self.coherent_on) {
                let sure = b.corrected == 0 || (b.corrected == 1 && (!b.long_msg || b.bch2_ok));
                self.held.retain(|q| t_burst - q.t <= horizon);
                if let Some(i) = self
                    .held
                    .iter()
                    .position(|q| q.hex_id == b.hex_id && (q.carrier - carrier).abs() <= 150.0)
                {
                    confirmed = true;
                    self.held.remove(i);
                } else if !sure {
                    self.held.push(Held {
                        t: t_burst,
                        carrier,
                        hex_id: b.hex_id.clone(),
                    });
                    if self.held.len() > 16 {
                        self.held.remove(0);
                    }
                    held = true;
                }
                if sure && !confirmed {
                    self.held.retain(|q| (q.carrier - carrier).abs() > 150.0);
                }
            }
            if got.is_some() && held {
                self.held_bursts += 1;
            }
            match got {
                Some(b) if !held => {
                    let e = Entry {
                        time_sec: self.time_sec(),
                        b,
                        snr_db: self.peak_snr,
                        level_db: self.peak_level,
                        cfo_hz: carrier as f32,
                        confirmed_by_repeat: confirmed,
                        combined,
                    };
                    self.report(e, out);
                }
                _ => {
                    if plausible {
                        self.blocks_bad += 1;
                    }
                }
            }
            if !plausible {
                self.false_bank += 0.3;
            }
            self.cfo_hz = carrier;
            self.snr_db = self.peak_snr;
        }
        self.clear_burst();
    }

    fn clear_burst(&mut self) {
        self.peaks.clear();
        self.line_pow.clear();
        self.dets = 0;
        self.peak_snr = -200.0;
        self.peak_level = -200.0;
    }

    fn block(&mut self, out: &mut RxOutput) {
        let base = self.n32 - BLOCK as u64;
        let mut pw = 0.0f64;
        for i in 0..BLOCK {
            let v = self.ring[((base + i as u64) % RING as u64) as usize];
            pw += v.norm_sqr() as f64;
            self.buf[i] = v * self.win[i];
        }
        self.fft.forward(&mut self.buf);
        let p: Vec<f32> = self.buf.iter().map(|v| v.norm_sqr()).collect();
        let kmax = (46_000.0 / DET * BLOCK as f64) as usize;
        let allowed = |k: usize| k <= kmax || k >= BLOCK - kmax;
        let mut sel: Vec<f32> = (0..BLOCK).filter(|&k| allowed(k)).map(|k| p[k]).collect();
        let sl = sel.len() / 2;
        let med = nth(&mut sel, sl).max(1e-20);
        let level = 10.0 * ((pw / BLOCK as f64) as f32 + 1e-12).log10();
        let mut pk = 0;
        let mut pmax = 0.0f32;
        for k in 0..BLOCK {
            if allowed(k) && p[k] > pmax && p[k] > 6.0 * self.bg[k] {
                pmax = p[k];
                pk = k;
            }
        }
        let det = self.warm >= 12 && pmax >= 30.0 * med && pmax.is_finite();
        let bin_of = |k: usize| {
            if k < BLOCK / 2 {
                k as f64
            } else {
                k as f64 - BLOCK as f64
            }
        };
        // the sum of the last 4 spectra finds a line about 4 dB weaker
        let mut weak_det = false;
        let (mut f_w, mut q_w, mut snr_w) = (0.0f64, 0.0f32, -200.0f32);
        if self.last4.is_empty() {
            self.last4 = vec![vec![0.0; BLOCK]; 4];
        }
        self.last4[self.last4i].copy_from_slice(&p);
        self.last4i = (self.last4i + 1) % 4;
        if self.last4n < 4 {
            self.last4n += 1;
        }
        // (fix) a single noisy block over the strong threshold used to start a burst that then ended with too few lines and kept
        // the 4-block search from seeing the weak burst: the 4-block search now also runs while such a start has under 4 lines
        let open = !self.active || (self.dets < 4 && !self.weak_burst);
        if open && !det && self.warm >= 12 && self.last4n == 4 {
            let q: Vec<f32> = (0..BLOCK)
                .map(|k| self.last4[0][k] + self.last4[1][k] + self.last4[2][k] + self.last4[3][k])
                .collect();
            let mut sq: Vec<f32> = (0..BLOCK).filter(|&k| allowed(k)).map(|k| q[k]).collect();
            let sl = sq.len() / 2;
            let med4 = nth(&mut sq, sl).max(1e-20);
            let mut qk = 0;
            for k in 0..BLOCK {
                if allowed(k) && q[k] > q_w && q[k] > 24.0 * self.bg[k] {
                    q_w = q[k];
                    qk = k;
                }
            }
            let mut hit = q_w >= 8.5 * med4;
            if !hit && self.combine_on {
                for e in &self.expect {
                    let c0 = (e.0 / DET * BLOCK as f64).round() as i64;
                    for dk in -3..=3 {
                        let k = (c0 + dk).rem_euclid(BLOCK as i64) as usize;
                        if allowed(k)
                            && q[k] >= 5.5 * med4
                            && q[k] > 24.0 * self.bg[k]
                            && q[k] > if hit { q[qk] } else { 0.0 }
                        {
                            qk = k;
                            hit = true;
                        }
                    }
                }
            }
            if hit {
                q_w = q[qk];
                weak_det = true;
                let a = (qk + BLOCK - 1) % BLOCK;
                let c = (qk + 1) % BLOCK;
                let delta = parabolic(q[a] as f64, q[qk] as f64, q[c] as f64, 1.0);
                f_w = (bin_of(qk) + delta) * DET / BLOCK as f64;
                let nm = med4 / 3.672;
                snr_w = 10.0
                    * ((q[a] + q[qk] + q[c] - 3.0 * nm) / (1.5 * nm))
                        .max(1e-3)
                        .log10();
            }
        }
        let mut snr = -200.0f32;
        let mut f = 0.0;
        if det {
            let a = (pk + BLOCK - 1) % BLOCK;
            let c = (pk + 1) % BLOCK;
            f = (bin_of(pk) + parabolic(p[a] as f64, p[pk] as f64, p[c] as f64, 1.0)) * DET
                / BLOCK as f64;
            let nm = med / std::f32::consts::LN_2;
            snr = 10.0
                * ((p[a] + p[pk] + p[c] - 3.0 * nm) / (1.5 * nm))
                    .max(1e-3)
                    .log10();
        }
        if det {
            if !self.active {
                self.active = true;
                self.first_block_start = base;
                self.miss = 0;
                self.clear_burst();
            }
            self.miss = 0;
            self.dets += 1;
            self.last_det_end = self.n32;
            self.line_pow.push(pmax);
            self.peaks.push(f);
            self.peak_snr = self.peak_snr.max(snr);
            self.peak_level = self.peak_level.max(level);
        } else if weak_det {
            self.active = true;
            self.weak_burst = true;
            self.first_block_start = base.saturating_sub(3 * BLOCK as u64);
            self.miss = 0;
            self.dets = 4;
            self.last_det_end = self.n32;
            self.peaks = vec![f_w];
            self.line_pow = vec![q_w / 4.0];
            self.peak_snr = snr_w;
            self.peak_level = level;
            self.last4n = 0;
        } else if self.active {
            self.miss += 1;
        }
        let long_enough = self.n32 - self.first_block_start >= (0.62 * DET) as u64;
        if self.active
            && ((self.miss >= 6 && long_enough)
                || self.n32 - self.first_block_start > (0.9 * DET) as u64)
        {
            self.finish_burst(out);
        }
        if !self.active && !det {
            let cap = 4.0 * med;
            for k in 0..BLOCK {
                let v = p[k].min(cap);
                self.bg[k] = if self.warm == 0 {
                    v
                } else {
                    self.bg[k] * 0.98 + v * 0.02
                };
                if !self.bg[k].is_finite() {
                    self.bg[k] = 0.0;
                }
            }
            if self.warm < 1000 {
                self.warm += 1;
            }
        }
        if !self.active {
            self.level_db = level;
        }
    }

    fn table(&self) -> TableOut {
        TableOut {
            key: "sarsat_beacons".into(),
            title: "COSPAS-SARSAT beacons".into(),
            columns: [
                "Time s",
                "Hex ID",
                "Type",
                "Country",
                "Protocol",
                "Position",
                "Carrier Hz",
                "SNR dB",
                "Repaired",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .log
                .iter()
                .take(50)
                .map(|e| {
                    vec![
                        format!("{:.1}", e.time_sec),
                        e.b.hex_id.clone(),
                        e.b.beacon_type.clone(),
                        e.b.country.clone(),
                        e.b.proto_name.clone(),
                        if e.b.has_pos {
                            format!("{:.4}, {:.4}", e.b.lat, e.b.lon)
                        } else {
                            "-".into()
                        },
                        format!("{:+.0}", e.cfo_hz),
                        format!("{:.1}", e.snr_db),
                        e.b.corrected.to_string(),
                    ]
                })
                .collect(),
        }
    }
}

impl Receiver for SarsatReceiver {
    fn mode(&self) -> ModeId {
        self.mode
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            if let Some(v) = self.front.push(x) {
                self.ring[(self.n32 % RING as u64) as usize] = v;
                self.n32 += 1;
                if self.n32.is_multiple_of(BLOCK as u64) {
                    self.block(out);
                }
            }
            if self.sgb_on {
                if let Some(v) = self.sgb_mix.push(x) {
                    self.sgb.push(v);
                }
            }
        }
        if self.sgb_on {
            for h in self.sgb.take() {
                let e = Entry {
                    time_sec: self.time_sec(),
                    b: h.b,
                    snr_db: h.snr_db,
                    level_db: self.level_db,
                    cfo_hz: (h.cfo_hz + OFFSET_HZ) as f32,
                    confirmed_by_repeat: false,
                    combined: 0,
                };
                self.cfo_hz = e.cfo_hz as f64;
                self.bursts += 1;
                self.report(e, out);
            }
        }
        if self.table_dirty {
            self.table_dirty = false;
            out.tables.push(self.table());
        }
    }

    fn status(&self) -> RxStatus {
        let text = if let Some(e) = self.log.first() {
            let mut s = format!("Beacon {} {}", e.b.hex_id, e.b.beacon_type);
            if !e.b.country.is_empty() {
                s += &format!(", {}", e.b.country);
            }
            s
        } else if self.bursts > 0 {
            format!("COSPAS-SARSAT: {} bursts heard, none decoded", self.bursts)
        } else {
            format!("COSPAS-SARSAT: listening ({:.0} dBFS)", self.level_db)
        };
        RxStatus {
            locked: self.time_sec() - self.last_decode_sec < 300.0,
            level_db: self.level_db,
            snr_db: if self.bursts > 0 {
                Some(self.snr_db)
            } else {
                None
            },
            text,
            decodes: self.blocks_ok,
        }
    }

    fn reset(&mut self) {
        self.reset_state();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::bool(
                "repeat_combining",
                "Combine repeated bursts",
                self.combine_on,
            ),
            Param::bool("coherent", "Coherent bit detection", self.coherent_on),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let v = match value {
            "true" => true,
            "false" => false,
            _ => {
                return Err(onair_core::Error::Format(format!(
                    "\"{value}\": not true or false"
                )));
            }
        };
        match key {
            "repeat_combining" => {
                self.combine_on = v;
                if !v {
                    self.kept.clear();
                }
            }
            "coherent" => self.coherent_on = v,
            _ => {
                return Err(onair_core::Error::Unsupported(format!(
                    "no setting \"{key}\""
                )));
            }
        }
        Ok(())
    }
}
