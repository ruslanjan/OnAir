// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Airband AM voice, 118-137 MHz (25 kHz and 8.33 kHz channels) and the military UHF air band 225-400 MHz (port of
//! `core/src/airband/airband_rx.cpp` and `airband_gen.cpp`, with a simpler band watch than `airband_auto.cpp` /
//! `airband_seen.cpp`).
//!
//! Every channel of the list (or found by the band watch) is mixed to 0 Hz and decimated to 48 kHz, filtered to its
//! spacing (8.33 kHz: pass 3.4 kHz; 25 kHz: pass 5 kHz) and decimated to 16 kHz, and demodulated with a Costas-type
//! synchronous AM loop that falls back to the envelope where it does not hold. The squelch runs every 128 samples on a
//! 256-point spectrum: the carrier must stand `squelch` dB over the channel's noise floor (median of the pass band) and
//! out of its neighbouring bins, twice in a row; it closes after the hang time. Open channels are mixed to 48 kHz audio
//! 60 ms late, so the squelch has decided before a sample plays. Each transmission is one decode (channel, start, length,
//! SNR, two carriers at once). The radio's tuning error is the median carrier offset of the open channels.

use crate::common::*;
use onair_core::{
    AudioBlock, Decode, Error, Generator, ModeId, Param, ParamKind, Receiver, Result, RxOutput,
    RxStatus, TableOut,
};
use std::collections::VecDeque;

pub const ID: ModeId = ModeId("airband");
pub const RATE: f64 = 1_200_000.0;
pub const DEFAULT_DIAL: f64 = 118.700e6;
pub const CH833: f64 = 25_000.0 / 3.0;
const MID: f64 = 48_000.0;
const FC: f64 = 16_000.0;
const AUD: f64 = 8000.0;
const BLOCK: usize = 256;
const HOP: i64 = 128;
const DELAY_SEC: f64 = 0.06;
const MAX_CH: usize = 32;
const MAX_AUTO: usize = 12;

#[derive(Clone, Copy, Debug)]
struct Spacing {
    pass: f64,
    stop: f64,
    window: f64,
    noise_bw: f64,
}
const SP833: Spacing = Spacing {
    pass: 3400.0,
    stop: 4900.0,
    window: 1000.0,
    noise_bw: 6800.0,
};
const SP25: Spacing = Spacing {
    pass: 5000.0,
    stop: 8000.0,
    window: 2500.0,
    noise_bw: 10000.0,
};

/// The channel name of a frequency ("118.705" for the 8.33 kHz channel at 118.7000 MHz).
pub fn channel_name(f: f64, is833: bool) -> String {
    let khz: i64 = if !is833 {
        (f / 25_000.0).round() as i64 * 25
    } else {
        let k = (f / CH833).round() as i64;
        (k / 3) * 25 + 5 * (k % 3 + 1)
    };
    format!("{}.{:03}", khz / 1000, khz % 1000)
}

/// A channel from its name or frequency (MHz or Hz): (frequency in Hz, 8.33 kHz channel).
pub fn parse_channel(text: &str) -> Option<(f64, bool)> {
    let s: String = text.chars().filter(|c| !c.is_whitespace()).collect();
    let v: f64 = s.parse().ok()?;
    if !v.is_finite() || v <= 0.0 {
        return None;
    }
    let mhz = if v > 1e6 { v / 1e6 } else { v };
    let khz = mhz * 1000.0;
    let (f, n833) = if (khz - khz.round()).abs() < 1e-4 {
        let n = khz.round() as i64;
        let r = n % 25;
        if r == 0 {
            (n as f64 * 1000.0, false)
        } else if r == 5 || r == 10 || r == 15 {
            ((n - r) as f64 * 1000.0 + (r / 5 - 1) as f64 * CH833, true)
        } else {
            return None;
        }
    } else {
        let f = mhz * 1e6;
        let k = (f / CH833).round();
        if (f - k * CH833).abs() > 50.0 {
            return None;
        }
        (k * CH833, true)
    };
    if f > 224e6 {
        if n833 || !(225e6 - 1.0..=399.975e6 + 1.0).contains(&f) {
            return None;
        }
        return Some(((f / 25_000.0).round() * 25_000.0, false));
    }
    if !(118e6 - 1.0..=136.991_667e6 + 1.0).contains(&f) || (!n833 && f > 136.975e6 + 1.0) {
        return None;
    }
    Some((f, n833))
}

#[derive(Clone, Debug)]
pub struct ChannelCfg {
    pub freq: f64,
    pub is833: bool,
    pub label: String,
}

struct Chan {
    cfg: ChannelCfg,
    sp: Spacing,
    auto: bool,
    in_band: bool,
    osc: C64,
    rot: C64,
    renorm: u32,
    d1: DecimFir,
    d2: DecimFir,
    fine_ph: f64,
    fine_step: f64,
    ring: Vec<C64>,
    n_ch: i64,
    pll_ph: f64,
    pll_f: f64,
    lock_i: f64,
    lock_q: f64,
    car_sign: f64,
    hp: Bq,
    lp1: Bq,
    lp2: Bq,
    aud: VecDeque<f32>,
    aud_base: i64,
    floor: f64,
    prev_det: bool,
    prev_k: i32,
    car_k: i32,
    active: bool,
    t_open: f64,
    last_det: f64,
    amp: f64,
    done: VecDeque<(f64, f64)>,
    snr: f32,
    peak_snr: f32,
    lev_acc: f64,
    lev_n: u32,
    het: bool,
    het_n: u32,
    gate: f32,
    tx: u64,
    car_hz: f64,
    last_end: f64,
}

impl Chan {
    fn new(cfg: ChannelCfg, auto: bool, dial: f64, tune_err: f64, aud_base: i64) -> Chan {
        let sp = if cfg.is833 { SP833 } else { SP25 };
        let pos = cfg.freq - dial;
        let n2 = ((5.5 * MID / (sp.stop - sp.pass)).ceil() as usize).clamp(31, 401) | 1;
        let mut c = Chan {
            sp,
            auto,
            in_band: pos.abs() + 12_500.0 + 12_000.0 < 0.45 * RATE,
            osc: C64::new(1.0, 0.0),
            rot: C64::from_polar(1.0, -TWO_PI * pos / RATE),
            renorm: 0,
            d1: DecimFir::new(lowpass(16_000.0 / RATE, 207), 25),
            d2: DecimFir::new(lowpass((sp.pass + sp.stop) / 2.0 / MID, n2), 3),
            fine_ph: 0.0,
            fine_step: -TWO_PI * tune_err / MID,
            ring: vec![C64::new(0.0, 0.0); BLOCK],
            n_ch: 0,
            pll_ph: 0.0,
            pll_f: 0.0,
            lock_i: 0.0,
            lock_q: 0.0,
            car_sign: 1.0,
            hp: Bq::highpass(300.0, std::f64::consts::FRAC_1_SQRT_2, FC),
            lp1: Bq::lowpass(3000.0, 0.5412, FC),
            lp2: Bq::lowpass(3000.0, 1.3066, FC),
            aud: VecDeque::new(),
            aud_base,
            floor: -1.0,
            prev_det: false,
            prev_k: 0,
            car_k: 0,
            active: false,
            t_open: 0.0,
            last_det: 0.0,
            amp: 0.0,
            done: VecDeque::new(),
            snr: -99.0,
            peak_snr: 0.0,
            lev_acc: 0.0,
            lev_n: 0,
            het: false,
            het_n: 0,
            gate: 0.0,
            tx: 0,
            car_hz: 0.0,
            last_end: -1.0,
            cfg,
        };
        // the channel's own clock starts where the audio of the others is (a channel added while running)
        c.n_ch = (aud_base as f64 * FC / AUD).round() as i64;
        c
    }
    fn name(&self) -> String {
        channel_name(self.cfg.freq, self.cfg.is833)
    }
}

pub struct AirbandRx {
    dial: f64,
    list: Vec<ChannelCfg>,
    ch: Vec<Chan>,
    born: Vec<i64>,
    sql: f64,
    hang: f64,
    auto: bool,
    tune_err: f64,
    n_in: i64,
    n_out8: i64,
    // band watch
    watch_buf: Vec<C64>,
    watch_acc: Vec<f64>,
    watch_n: u32,
    watch_next: i64,
    to48: ToAudio,
    pending: Vec<Decode>,
    decodes: u64,
    power: f64,
    npow: u64,
    level: f32,
    next_table: i64,
}

impl Default for AirbandRx {
    fn default() -> Self {
        AirbandRx::new()
    }
}

const WATCH_N: usize = 4096;

impl AirbandRx {
    pub fn new() -> AirbandRx {
        AirbandRx {
            dial: DEFAULT_DIAL,
            list: Vec::new(),
            ch: Vec::new(),
            born: Vec::new(),
            sql: 6.0,
            hang: 0.5,
            auto: true,
            tune_err: 0.0,
            n_in: 0,
            n_out8: 0,
            watch_buf: Vec::new(),
            watch_acc: vec![0.0; WATCH_N],
            watch_n: 0,
            watch_next: (0.05 * RATE) as i64,
            to48: ToAudio::default(),
            pending: Vec::new(),
            decodes: 0,
            power: 0.0,
            npow: 0,
            level: -200.0,
            next_table: 0,
        }
    }

    fn head(&self) -> i64 {
        let mut h = self.n_out8;
        for c in &self.ch {
            if c.in_band {
                h = h.max(c.aud_base + c.aud.len() as i64);
            }
        }
        h
    }

    fn rebuild(&mut self) {
        let list = self.list.clone();
        self.ch.clear();
        self.born.clear();
        for c in list {
            self.add(c, false);
        }
    }

    fn add(&mut self, cfg: ChannelCfg, auto: bool) {
        if self.ch.len() >= MAX_CH {
            return;
        }
        let head = self.head();
        let c = Chan::new(cfg, auto, self.dial, self.tune_err, head);
        self.born.push(c.n_ch);
        self.ch.push(c);
    }

    /// The channels now (user's list first, then the ones the band watch opened).
    pub fn channels(&self) -> Vec<(String, bool, u64)> {
        self.ch.iter().map(|c| (c.name(), c.active, c.tx)).collect()
    }

    fn run_channel(&mut self, idx: usize, x: C64) {
        let c = &mut self.ch[idx];
        let z = x * c.osc;
        c.osc *= c.rot;
        c.renorm += 1;
        if c.renorm >= 1024 {
            c.renorm = 0;
            c.osc /= c.osc.norm();
        }
        let Some(w) = c.d1.push(z) else { return };
        let w = w * C64::from_polar(1.0, c.fine_ph);
        c.fine_ph = (c.fine_ph + c.fine_step) % TWO_PI;
        let Some(y) = c.d2.push(w) else { return };
        self.channel_sample(idx, y);
    }

    fn channel_sample(&mut self, idx: usize, z: C64) {
        let born = self.born[idx];
        let (sql, hang) = (self.sql, self.hang);
        let c = &mut self.ch[idx];
        c.ring[(c.n_ch as usize) % BLOCK] = z;
        c.n_ch += 1;
        let r = z * C64::from_polar(1.0, -c.pll_ph);
        let (i, q) = (r.re, r.im);
        let e = if i.abs() > 1e-12 { (q / i).atan() } else { 0.0 };
        let wn = TWO_PI * 25.0 / FC;
        c.pll_f = (c.pll_f + wn * wn * e).clamp(-TWO_PI * 3000.0 / FC, TWO_PI * 3000.0 / FC);
        c.pll_ph = (c.pll_ph + c.pll_f + 1.41 * wn * e) % TWO_PI;
        let a = 1.0 / (0.02 * FC);
        c.lock_i += a * (i * i - c.lock_i);
        c.lock_q += a * (q * q - c.lock_q);
        c.car_sign += a * (if i >= 0.0 { 1.0 } else { -1.0 } - c.car_sign);
        let lq = (c.lock_i - c.lock_q) / (c.lock_i + c.lock_q + 1e-30);
        let wgt = ((lq - 0.3) / 0.4).clamp(0.0, 1.0);
        let demod = wgt * i * if c.car_sign >= 0.0 { 1.0 } else { -1.0 } + (1.0 - wgt) * z.norm();
        let au = c.lp2.run(c.lp1.run(c.hp.run(demod)));
        // 16 kHz -> 8 kHz: every second sample (the audio is low-passed at 3 kHz)
        if c.n_ch % 2 == 0 {
            let j = c.aud_base + c.aud.len() as i64;
            if (j as f64 * FC / AUD) as i64 <= c.n_ch && c.aud.len() < (4.0 * AUD) as usize {
                c.aud.push_back(au as f32);
            }
        }
        if c.n_ch - born >= BLOCK as i64
            && c.n_ch % HOP == 0
            && let Some(ev) = block(c, sql, hang)
        {
            let d = self.tx_decode(idx, ev);
            self.pending.push(d);
        }
    }

    fn tx_decode(
        &self,
        idx: usize,
        (start, dur, snr, lev, het): (f64, f64, f32, f32, bool),
    ) -> Decode {
        let c = &self.ch[idx];
        let name = c.name();
        let label = if c.cfg.label.is_empty() {
            String::new()
        } else {
            format!(" {}", c.cfg.label)
        };
        let mut d = Decode::new(
            ID,
            format!(
                "{name}{label}: {dur:.1} s, SNR {snr:.0} dB{}",
                if het { ", two carriers" } else { "" }
            ),
        )
        .field("channel", &name)
        .field("frequency_mhz", format!("{:.4}", c.cfg.freq / 1e6))
        .field("start_s", format!("{start:.2}"))
        .field("duration_s", format!("{dur:.2}"))
        .field("snr_db", format!("{snr:.1}"))
        .field("level_db", format!("{lev:.1}"))
        .field(
            "carrier_offset_hz",
            format!("{:.0}", c.car_hz + self.tune_err),
        );
        if !c.cfg.label.is_empty() {
            d = d.field("label", &c.cfg.label);
        }
        if c.auto {
            d = d.field("found_by", "band watch");
        }
        if het {
            d = d.field("heterodyne", "two stations at once");
        }
        d
    }

    fn output(&mut self, out: &mut Vec<f32>) {
        let mut avail = i64::MAX;
        for c in &self.ch {
            if c.in_band {
                avail = avail.min(c.aud_base + c.aud.len() as i64);
            }
        }
        if avail == i64::MAX {
            return;
        }
        let upto = avail - (DELAY_SEC * AUD) as i64;
        if upto <= self.n_out8 {
            return;
        }
        let n = (upto - self.n_out8) as usize;
        let mut mix = vec![0f32; n];
        let hang = self.hang;
        for c in self.ch.iter_mut().filter(|c| c.in_band) {
            let g = (0.7 / c.amp.max(1e-9)) as f32;
            for j in 0..n {
                let jj = self.n_out8 + j as i64;
                let s = if jj >= c.aud_base && ((jj - c.aud_base) as usize) < c.aud.len() {
                    c.aud[(jj - c.aud_base) as usize]
                } else {
                    0.0
                };
                let t = jj as f64 * FC / AUD;
                let open = (c.active && t >= c.t_open && t <= c.last_det + hang * FC)
                    || c.done.iter().any(|&(a, b)| t >= a && t <= b);
                c.gate += (if open { 1.0 } else { 0.0 } - c.gate) * 0.1;
                if c.gate > 1e-3 {
                    mix[j] += (s * g * c.gate).clamp(-1.5, 1.5);
                }
            }
            let drop = upto - c.aud_base;
            for _ in 0..drop.max(0) {
                if c.aud.pop_front().is_none() {
                    break;
                }
            }
            c.aud_base = upto;
        }
        for v in mix.iter_mut() {
            *v = v.tanh();
        }
        self.n_out8 = upto;
        self.to48.push(&mix, AUD, false, out);
    }

    fn estimate_tune(&mut self) {
        let mut v: Vec<f64> = self
            .ch
            .iter()
            .filter(|c| c.active)
            .map(|c| c.car_hz)
            .collect();
        if v.is_empty() {
            return;
        }
        let m = median(&v);
        v.clear();
        // the channels' own loops follow a few hundred Hz; a larger common offset moves every channel's mixer
        if m.abs() > 300.0 && (self.tune_err + m).abs() < 12_000.0 {
            self.tune_err += 0.7 * m;
            let fs = -TWO_PI * self.tune_err / MID;
            let shift = 0.7 * m;
            let kb = (shift / (FC / BLOCK as f64)).round() as i32;
            for c in self.ch.iter_mut() {
                c.fine_step = fs;
                c.car_hz -= shift;
                // an open channel keeps its carrier where it moves to
                c.car_k -= kb;
                c.prev_k -= kb;
                c.pll_f -= TWO_PI * shift / FC;
            }
        }
    }

    /// The band watch: an averaged 4096-point spectrum of the whole input; a carrier on the 25 kHz or 8.33 kHz raster
    /// that stands out opens a channel.
    fn watch(&mut self, x: C64) {
        if !self.auto {
            return;
        }
        if self.n_in < self.watch_next {
            return;
        }
        self.watch_buf.push(x);
        if self.watch_buf.len() < WATCH_N {
            return;
        }
        let mut a = std::mem::take(&mut self.watch_buf);
        for (i, v) in a.iter_mut().enumerate() {
            *v *= 0.5 - 0.5 * (TWO_PI * i as f64 / WATCH_N as f64).cos();
        }
        fft(&mut a);
        for (acc, v) in self.watch_acc.iter_mut().zip(a.iter()) {
            *acc += v.norm_sqr();
        }
        self.watch_n += 1;
        self.watch_next = self.n_in + (0.05 * RATE) as i64;
        if self.watch_n < 20 {
            return;
        }
        let acc = std::mem::replace(&mut self.watch_acc, vec![0.0; WATCH_N]);
        self.watch_n = 0;
        let bin = RATE / WATCH_N as f64;
        let usable = (0.45 * RATE - 25_000.0) / bin;
        let med = median(&acc).max(1e-30);
        let at = |k: i64| acc[k.rem_euclid(WATCH_N as i64) as usize];
        let mut found = Vec::new();
        for k in -(usable as i64)..=(usable as i64) {
            let p = at(k);
            if p < 30.0 * med || p < at(k - 1) || p < at(k + 1) || p < at(k - 2) || p < at(k + 2) {
                continue;
            }
            let side: f64 = (6..=14).map(|d| at(k - d) + at(k + d)).sum::<f64>() / 18.0;
            if p < 10.0 * side {
                continue;
            }
            let f = self.dial + k as f64 * bin - self.tune_err;
            if (k as f64 * bin).abs() < 2000.0 {
                continue; // the radio's DC spike
            }
            found.push((p, f));
        }
        found.sort_by(|a, b| b.0.total_cmp(&a.0));
        for (_, f) in found.into_iter().take(MAX_AUTO) {
            let f25 = (f / 25_000.0).round() * 25_000.0;
            let f8 = (f / CH833).round() * CH833;
            let (freq, is833) = if (f - f25).abs() < 1200.0 {
                (f25, false)
            } else if (f - f8).abs() < 700.0 {
                (f8, true)
            } else {
                continue;
            };
            let name = channel_name(freq, is833);
            if parse_channel(&name).is_none() {
                continue;
            }
            if self.ch.iter().any(|c| (c.cfg.freq - freq).abs() < 600.0) {
                continue;
            }
            if self.ch.iter().filter(|c| c.auto).count() >= MAX_AUTO {
                break;
            }
            self.add(
                ChannelCfg {
                    freq,
                    is833,
                    label: String::new(),
                },
                true,
            );
        }
    }

    fn table(&self) -> TableOut {
        TableOut {
            key: "airband".into(),
            title: format!(
                "Airband around {:.3} MHz (tuning error {:+.0} Hz)",
                self.dial / 1e6,
                self.tune_err
            ),
            columns: [
                "Channel",
                "Label",
                "State",
                "SNR dB",
                "Transmissions",
                "Source",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .ch
                .iter()
                .map(|c| {
                    vec![
                        c.name(),
                        c.cfg.label.clone(),
                        if !c.in_band {
                            "outside the band".into()
                        } else if c.active {
                            "open".into()
                        } else {
                            "closed".into()
                        },
                        format!("{:.0}", c.snr),
                        c.tx.to_string(),
                        if c.auto {
                            "band watch".into()
                        } else {
                            "list".into()
                        },
                    ]
                })
                .collect(),
        }
    }
}

/// The squelch of one hop; Some((start s, length s, peak SNR, level dB, two carriers)) when a transmission ended.
fn block(c: &mut Chan, sql: f64, hang: f64) -> Option<(f64, f64, f32, f32, bool)> {
    let mut b: Vec<C64> = (0..BLOCK)
        .map(|i| {
            c.ring[(c.n_ch as usize + i) % BLOCK]
                * (0.5 - 0.5 * (TWO_PI * i as f64 / BLOCK as f64).cos())
        })
        .collect();
    fft(&mut b);
    let win_pow = 0.375 * BLOCK as f64;
    let bin = FC / BLOCK as f64;
    let p = |k: i32| b[k.rem_euclid(BLOCK as i32) as usize].norm_sqr() / win_pow;
    let kp = (c.sp.pass / bin) as i32;
    let kw = (c.sp.window / bin) as i32;
    let pb: Vec<f64> = (-kp..=kp).map(p).collect();
    let med = median(&pb) / 0.693;
    if !med.is_finite() {
        return None;
    }
    if c.floor < 0.0 {
        c.floor = med;
    } else if med < c.floor {
        c.floor += 0.3 * (med - c.floor);
    } else if !c.active {
        c.floor += 0.004 * (med - c.floor);
    }
    let nb0 = c.floor.max(1e-30);
    let (mut best, mut bp) = (0i32, -1.0);
    for k in -kw..=kw {
        if p(k) > bp {
            bp = p(k);
            best = k;
        }
    }
    let csnr = |k: i32| -> (f64, f64) {
        let s3 = p(k - 1) + p(k) + p(k + 1);
        let a2 = ((s3 - 3.0 * nb0) / BLOCK as f64).max(0.0);
        (10.0 * (a2 / (nb0 * c.sp.noise_bw / FC) + 1e-12).log10(), a2)
    };
    let (snr, a2) = csnr(best);
    let mut het = false;
    for k in -kw..=kw {
        if (k - best).abs() < 4 || p(k) < p(k - 1) || p(k) < p(k + 1) {
            continue;
        }
        // AM sidebands come in pairs around the carrier; a second carrier stands alone
        let m = 2 * best - k;
        if p(m - 1).max(p(m)).max(p(m + 1)) > 0.25 * p(k) {
            continue;
        }
        let (s2, _) = csnr(k);
        if s2 > sql && s2 > snr - 20.0 {
            het = true;
            break;
        }
    }
    c.snr = snr as f32;
    let thr = if c.active { sql - 3.0 } else { sql };
    let prom = (p(best - 1) + p(best) + p(best + 1)) / (3.0 * med.max(1e-30));
    let det = snr >= thr && prom >= 8.0 && (!c.active || (best - c.car_k).abs() <= 2);
    let s0 = (c.n_ch - BLOCK as i64) as f64;
    let mut ended = None;
    if det {
        let confirm = c.active || (c.prev_det && (best - c.prev_k).abs() <= 2);
        if confirm {
            if !c.active {
                c.active = true;
                c.t_open = s0 - HOP as f64 + BLOCK as f64 / 4.0;
                c.amp = a2.sqrt();
                c.peak_snr = snr as f32;
                c.lev_acc = 0.0;
                c.lev_n = 0;
                c.het = false;
                c.het_n = 0;
            } else {
                c.amp += 0.3 * (a2.sqrt() - c.amp);
            }
            c.last_det = s0 + 0.75 * BLOCK as f64;
            c.peak_snr = c.peak_snr.max(snr as f32);
            c.lev_acc += a2;
            c.lev_n += 1;
            if het {
                c.het_n += 1;
            }
            c.het = c.het_n >= 3 && c.het_n * 5 >= c.lev_n;
            let (y0, y1, y2) = (p(best - 1), p(best), p(best + 1));
            let dn = y0 - 2.0 * y1 + y2;
            let fk = (best as f64
                + if dn.abs() > 0.0 {
                    0.5 * (y0 - y2) / dn
                } else {
                    0.0
                })
                * bin;
            c.car_hz = fk;
            if (c.pll_f * FC / TWO_PI - fk).abs() > 0.5 * bin {
                c.pll_f = TWO_PI * fk / FC;
            }
        }
        c.prev_det = true;
        c.prev_k = best;
        if c.active {
            c.car_k = best;
        }
    } else {
        c.prev_det = false;
        if c.active && c.n_ch as f64 - c.last_det > hang * FC {
            c.active = false;
            c.done.push_back((c.t_open, c.last_det + hang * FC));
            c.tx += 1;
            c.last_end = c.last_det / FC;
            let lev = if c.lev_n > 0 {
                db(c.lev_acc / c.lev_n as f64) as f32
            } else {
                -200.0
            };
            ended = Some((
                (c.t_open / FC).max(0.0),
                ((c.last_det - c.t_open) / FC).max(0.0),
                c.peak_snr,
                lev,
                c.het,
            ));
        }
    }
    while c
        .done
        .front()
        .is_some_and(|d| d.1 < c.n_ch as f64 - 3.0 * FC)
    {
        c.done.pop_front();
    }
    if c.done.len() > 64 {
        c.done.pop_front();
    }
    ended
}

impl Receiver for AirbandRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[C32], out: &mut RxOutput) {
        let mut pcm = Vec::new();
        for (i, &x) in iq.iter().enumerate() {
            let x = clean(x, 1e3);
            let x = C64::new(x.re as f64, x.im as f64);
            self.power += x.norm_sqr();
            self.npow += 1;
            self.n_in += 1;
            self.watch(x);
            for k in 0..self.ch.len() {
                if self.ch[k].in_band {
                    self.run_channel(k, x);
                }
            }
            if self.n_in % 4800 == 0 {
                self.output(&mut pcm);
            }
            if self.n_in % (RATE as i64 / 2) == 0 {
                self.estimate_tune();
            }
            let _ = i;
        }
        if self.npow > 0 && !iq.is_empty() {
            self.level = db(self.power / self.npow as f64) as f32;
            self.power = 0.0;
            self.npow = 0;
        }
        if !pcm.is_empty() {
            out.audio = Some(AudioBlock {
                rate: 48_000,
                channels: 1,
                samples: pcm,
            });
        }
        out.decodes.append(&mut self.pending);
        self.decodes += out.decodes.len() as u64;
        if self.n_in >= self.next_table {
            self.next_table = self.n_in + RATE as i64 / 2;
            out.tables.push(self.table());
        }
    }

    fn status(&self) -> RxStatus {
        let open: Vec<String> = self
            .ch
            .iter()
            .filter(|c| c.active)
            .map(|c| c.name())
            .collect();
        RxStatus {
            locked: !open.is_empty(),
            level_db: self.level,
            snr_db: self
                .ch
                .iter()
                .filter(|c| c.active)
                .map(|c| c.snr)
                .reduce(f32::max),
            text: format!(
                "{} channels, open: {}",
                self.ch.len(),
                if open.is_empty() {
                    "none".into()
                } else {
                    open.join(" ")
                }
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let mut n = AirbandRx::new();
        n.dial = self.dial;
        n.list = std::mem::take(&mut self.list);
        n.sql = self.sql;
        n.hang = self.hang;
        n.auto = self.auto;
        n.decodes = self.decodes;
        *self = n;
        self.rebuild();
    }

    fn params(&self) -> Vec<Param> {
        let list: Vec<String> = self
            .list
            .iter()
            .map(|c| {
                if c.label.is_empty() {
                    channel_name(c.freq, c.is833)
                } else {
                    format!("{} {}", channel_name(c.freq, c.is833), c.label)
                }
            })
            .collect();
        vec![
            Param::text(
                "channels",
                "Channels (name or MHz and a label, comma separated)",
                &list.join(", "),
            ),
            Param::float(
                "squelch",
                "Squelch, dB over the noise",
                self.sql,
                -5.0,
                45.0,
            ),
            Param::float("hang", "Squelch hang, s", self.hang, 0.0, 5.0),
            Param::bool("auto", "Open channels the band watch finds", self.auto),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "channels" => {
                let mut l = Vec::new();
                for item in value.split([',', ';', '\n']) {
                    let item = item.trim();
                    if item.is_empty() {
                        continue;
                    }
                    let (f, label) = match item.split_once(char::is_whitespace) {
                        Some((a, b)) => (a, b.trim()),
                        None => (item, ""),
                    };
                    let (freq, is833) = parse_channel(f)
                        .ok_or_else(|| Error::Format(format!("\"{f}\": not an airband channel")))?;
                    if l.len() < MAX_CH {
                        l.push(ChannelCfg {
                            freq,
                            is833,
                            label: label.chars().take(32).collect(),
                        });
                    }
                }
                self.list = l;
                self.rebuild();
                Ok(())
            }
            "squelch" | "hang" => {
                let (lo, hi) = if key == "squelch" {
                    (-5.0, 45.0)
                } else {
                    (0.0, 5.0)
                };
                ParamKind::Float { min: lo, max: hi }.check(value)?;
                let v: f64 = value
                    .trim()
                    .parse()
                    .map_err(|_| Error::Format(value.into()))?;
                if key == "squelch" {
                    self.sql = v;
                } else {
                    self.hang = v;
                }
                Ok(())
            }
            "auto" => {
                ParamKind::Bool.check(value)?;
                self.auto = value == "true";
                if !self.auto {
                    let keep: Vec<bool> = self.ch.iter().map(|c| !c.auto).collect();
                    let mut i = 0;
                    self.ch.retain(|_| {
                        i += 1;
                        keep[i - 1]
                    });
                    let mut i = 0;
                    self.born.retain(|_| {
                        i += 1;
                        keep[i - 1]
                    });
                }
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let d = center + offset;
        let d = if d.is_finite() && d > 0.0 {
            d
        } else {
            DEFAULT_DIAL
        };
        if (d - self.dial).abs() > 0.5 {
            self.dial = d;
            self.tune_err = 0.0;
            self.rebuild();
        }
    }
}

// ------------------------------------------------------------------ generator

#[derive(Clone, Debug)]
pub struct GenChannel {
    pub offset_hz: f64,
    pub is833: bool,
    pub label: String,
    pub level_db: f64,
    pub cfo_hz: f64,
    pub mod_depth: f64,
    /// 0 voice-like, 1 a 1 kHz tone, 2 carrier only.
    pub audio: u8,
    pub continuous: bool,
    pub period: f64,
    pub on: f64,
    pub phase: f64,
}

impl Default for GenChannel {
    fn default() -> Self {
        GenChannel {
            offset_hz: 0.0,
            is833: false,
            label: String::new(),
            level_db: 0.0,
            cfo_hz: 0.0,
            mod_depth: 0.8,
            audio: 0,
            continuous: false,
            period: 6.0,
            on: 2.0,
            phase: 0.0,
        }
    }
}

impl GenChannel {
    fn keyed(&self, t: f64) -> bool {
        self.continuous || (t >= self.phase && (t - self.phase) % self.period < self.on)
    }
}

/// The layout of the C++ test signal: tower, approach (8.33), ground, ATIS (continuous) and a tone channel.
pub fn test_layout() -> Vec<GenChannel> {
    vec![
        GenChannel {
            label: "Tower".into(),
            cfo_hz: 120.0,
            period: 6.0,
            on: 2.5,
            phase: 0.5,
            ..Default::default()
        },
        GenChannel {
            offset_hz: CH833,
            is833: true,
            label: "Approach".into(),
            level_db: -6.0,
            cfo_hz: -250.0,
            period: 5.0,
            on: 1.8,
            phase: 2.0,
            ..Default::default()
        },
        GenChannel {
            offset_hz: 250e3,
            label: "Ground".into(),
            level_db: 3.0,
            cfo_hz: 60.0,
            period: 7.0,
            on: 2.0,
            phase: 4.0,
            ..Default::default()
        },
        GenChannel {
            offset_hz: -300e3,
            label: "ATIS".into(),
            level_db: -3.0,
            continuous: true,
            mod_depth: 0.6,
            ..Default::default()
        },
        GenChannel {
            offset_hz: 191_666.666_666_7,
            is833: true,
            label: "Tone".into(),
            audio: 1,
            cfo_hz: 300.0,
            period: 4.0,
            on: 1.0,
            phase: 1.0,
            ..Default::default()
        },
    ]
}

/// The channel list of a layout around a dial frequency, as the `channels` setting.
pub fn layout_channels(layout: &[GenChannel], dial: f64) -> String {
    layout
        .iter()
        .map(|g| format!("{} {}", channel_name(dial + g.offset_hz, g.is833), g.label))
        .collect::<Vec<_>>()
        .join(", ")
}

struct GState {
    amp: f64,
    ph: f64,
    step: f64,
    rng: Noise,
    hp: Bq,
    lp1: Bq,
    lp2: Bq,
    prev: f64,
    next: f64,
    a_idx: i64,
}

pub struct AirbandGen {
    layout: Vec<GenChannel>,
    st: Vec<GState>,
    n: i64,
    sigma: f64,
    noise: Noise,
}

impl AirbandGen {
    /// `snr_db`: the carrier of a 0 dB channel over the noise in 6.8 kHz; `cfo_hz`: the radio's tuning error.
    pub fn new(layout: Vec<GenChannel>, snr_db: f64, cfo_hz: f64, seed: u64) -> AirbandGen {
        let amp = 0.05;
        let sigma = if snr_db < 99.0 {
            (amp * amp / 10f64.powf(snr_db / 10.0) * RATE / 6800.0 / 2.0).sqrt()
        } else {
            0.0
        };
        let st = layout
            .iter()
            .enumerate()
            .map(|(i, g)| GState {
                amp: amp * 10f64.powf(g.level_db / 20.0),
                ph: 0.0,
                step: TWO_PI * (g.offset_hz + g.cfo_hz + cfo_hz) / RATE,
                rng: Noise::new(seed * 7919 + 13 + i as u64),
                hp: Bq::highpass(300.0, std::f64::consts::FRAC_1_SQRT_2, 16_000.0),
                lp1: Bq::lowpass(2800.0, 0.5412, 16_000.0),
                lp2: Bq::lowpass(2800.0, 1.3066, 16_000.0),
                prev: 0.0,
                next: 0.0,
                a_idx: 0,
            })
            .collect();
        AirbandGen {
            layout,
            st,
            n: 0,
            sigma,
            noise: Noise::new(seed),
        }
    }
}

impl Generator for AirbandGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [C32]) {
        const RAMP: f64 = 0.002;
        for (i, o) in out.iter_mut().enumerate() {
            let t = (self.n + i as i64) as f64 / RATE;
            let mut s = C64::new(0.0, 0.0);
            for (g, st) in self.layout.iter().zip(self.st.iter_mut()) {
                let at = t * 16_000.0;
                while st.a_idx as f64 <= at {
                    st.prev = st.next;
                    let ta = (st.a_idx + 1) as f64 / 16_000.0;
                    st.next = match g.audio {
                        1 => (TWO_PI * 1000.0 * ta).sin(),
                        0 => {
                            let v = st.lp2.run(st.lp1.run(st.hp.run(st.rng.gauss())));
                            let syl = 0.35 + 0.65 * (TWO_PI * 2.7 * ta).sin().abs();
                            (2.2 * v * syl).clamp(-1.0, 1.0)
                        }
                        _ => 0.0,
                    };
                    st.a_idx += 1;
                }
                let a = st.prev + (st.next - st.prev) * (at - (st.a_idx - 1) as f64);
                let env = if g.continuous {
                    1.0
                } else {
                    let (on, ona, onb) = (g.keyed(t), g.keyed(t - RAMP), g.keyed(t + RAMP));
                    if on != ona || on != onb {
                        (0..=20)
                            .filter(|&k| g.keyed(t - RAMP + k as f64 * RAMP / 10.0))
                            .count() as f64
                            / 21.0
                    } else if on {
                        1.0
                    } else {
                        0.0
                    }
                };
                if env > 0.0 {
                    let e = (1.0 + g.mod_depth * a).max(0.0);
                    s += C64::from_polar(st.amp * env * e, st.ph);
                }
                st.ph = (st.ph + st.step) % TWO_PI;
            }
            if self.sigma > 0.0 {
                s += self.noise.cgauss(self.sigma);
            }
            *o = C32::new(s.re as f32, s.im as f32);
        }
        self.n += out.len() as i64;
    }
}

pub fn test_gen() -> AirbandGen {
    AirbandGen::new(test_layout(), 30.0, 0.0, 1)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(
        rx: &mut AirbandRx,
        g: &mut AirbandGen,
        secs: f64,
        block: usize,
    ) -> (Vec<Decode>, usize) {
        let mut out = RxOutput::default();
        let mut v = Vec::new();
        let mut buf = vec![C32::default(); block];
        let mut done = 0;
        let mut audio = 0;
        while done < (secs * RATE) as usize {
            g.generate(&mut buf);
            out.clear();
            rx.process(&buf, &mut out);
            v.append(&mut out.decodes);
            if let Some(a) = &out.audio {
                audio += a.samples.len();
            }
            done += block;
        }
        (v, audio)
    }

    #[test]
    fn names_and_parsing() {
        assert_eq!(channel_name(118.7e6, false), "118.700");
        assert_eq!(channel_name(118.7e6 + CH833, true), "118.710");
        assert_eq!(parse_channel("118.705"), Some((118.7e6, true)));
        assert_eq!(parse_channel("118.700"), Some((118.7e6, false)));
        assert_eq!(parse_channel("243.000"), Some((243e6, false)));
        assert_eq!(parse_channel("118.720"), None);
        assert_eq!(parse_channel("150.0"), None);
        assert_eq!(parse_channel("nan"), None);
        assert!(parse_channel("118.70833").is_some());
    }

    fn count(d: &[Decode], ch: &str) -> usize {
        d.iter()
            .filter(|x| x.fields.iter().any(|f| f.0 == "channel" && f.1 == ch))
            .count()
    }

    #[test]
    fn listed_channels_open_and_close() {
        for (snr, cfo) in [(25.0, 0.0), (12.0, 2500.0)] {
            let layout = test_layout();
            let mut g = AirbandGen::new(layout.clone(), snr, cfo, 2);
            let mut rx = AirbandRx::new();
            rx.set_param("auto", "false").unwrap();
            rx.set_param("channels", &layout_channels(&layout, DEFAULT_DIAL))
                .unwrap();
            let (d, audio) = run(&mut rx, &mut g, 12.5, 8192);
            // tower: on at 0.5, 6.5 (ends 3.0, 9.0); approach 2.0, 7.0 (ends 3.8, 8.8); ground 4.0, 11.0 (ends 6.0);
            // tone 1.0, 5.0, 9.0 (ends 2, 6, 10)
            let s: Vec<&String> = d.iter().map(|x| &x.summary).collect();
            assert_eq!(count(&d, "118.700"), 2, "snr {snr} cfo {cfo}: {s:?}");
            assert_eq!(count(&d, "118.710"), 2, "snr {snr} cfo {cfo}: {s:?}");
            assert_eq!(count(&d, "118.950"), 1, "snr {snr} cfo {cfo}: {s:?}");
            assert_eq!(count(&d, "118.890"), 3, "snr {snr} cfo {cfo}: {s:?}");
            assert_eq!(count(&d, "118.400"), 0, "ATIS never closes: {s:?}");
            let tower = d.iter().find(|x| x.summary.starts_with("118.700")).unwrap();
            let dur: f64 = tower
                .fields
                .iter()
                .find(|f| f.0 == "duration_s")
                .unwrap()
                .1
                .parse()
                .unwrap();
            assert!((dur - 2.5).abs() < 0.3, "tower length {dur}");
            assert!(audio > (10.0 * 48_000.0) as usize, "audio {audio}");
        }
    }

    #[test]
    fn band_watch_finds_carriers() {
        let mut g = AirbandGen::new(test_layout(), 25.0, 0.0, 3);
        let mut rx = AirbandRx::new();
        let (d, _) = run(&mut rx, &mut g, 12.5, 8192);
        let names: Vec<String> = rx.channels().into_iter().map(|c| c.0).collect();
        for want in ["118.400", "118.950"] {
            assert!(
                names.iter().any(|n| n == want),
                "{want} not found: {names:?}"
            );
        }
        assert!(
            count(&d, "118.950") >= 1,
            "{:?}",
            d.iter().map(|x| &x.summary).collect::<Vec<_>>()
        );
    }

    #[test]
    fn two_carriers_flagged() {
        let layout = vec![
            GenChannel {
                period: 4.0,
                on: 2.0,
                phase: 0.3,
                ..Default::default()
            },
            GenChannel {
                cfo_hz: 1500.0,
                level_db: -3.0,
                period: 4.0,
                on: 1.5,
                phase: 0.6,
                ..Default::default()
            },
        ];
        let mut g = AirbandGen::new(layout, 25.0, 0.0, 5);
        let mut rx = AirbandRx::new();
        rx.set_param("auto", "false").unwrap();
        rx.set_param("channels", "118.700").unwrap();
        let (d, _) = run(&mut rx, &mut g, 3.0, 8192);
        assert_eq!(d.len(), 1);
        assert!(d[0].summary.contains("two carriers"), "{}", d[0].summary);
    }

    #[test]
    fn block_sizes_agree() {
        let mut res = Vec::new();
        for b in [1usize, 37, 4096] {
            let layout = vec![GenChannel {
                period: 2.0,
                on: 0.8,
                phase: 0.2,
                ..Default::default()
            }];
            let mut g = AirbandGen::new(layout.clone(), 25.0, 0.0, 1);
            let mut rx = AirbandRx::new();
            rx.set_param("auto", "false").unwrap();
            rx.set_param("channels", "118.700").unwrap();
            let (d, _) = run(&mut rx, &mut g, 2.5, b);
            res.push(d.iter().map(|x| x.summary.clone()).collect::<Vec<_>>());
        }
        assert_eq!(res[0].len(), 1, "{:?}", res[0]);
        assert_eq!(res[0], res[1]);
        assert_eq!(res[0], res[2]);
    }

    #[test]
    fn noise_and_bad_input() {
        let mut rx = AirbandRx::new();
        rx.set_param("channels", "118.700, 118.725 Tower").unwrap();
        assert!(rx.set_param("channels", "99.1").is_err());
        assert!(rx.set_param("squelch", "100").is_err());
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        rx.process(&vec![C32::new(f32::NAN, f32::INFINITY); 5000], &mut out);
        let mut n = Noise::new(4);
        let v: Vec<C32> = (0..(2.0 * RATE) as usize)
            .map(|_| C32::new(n.gauss() as f32 * 0.01, n.gauss() as f32 * 0.01))
            .collect();
        rx.process(&v, &mut out);
        assert!(out.decodes.is_empty());
        assert!(rx.channels().iter().all(|c| !c.1), "noise opened a channel");
    }
}
