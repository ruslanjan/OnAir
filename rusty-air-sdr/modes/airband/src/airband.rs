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
use rusty_air_sdr_core::{
    AudioBlock, Decode, Error, Generator, ModeId, Param, ParamKind, Receiver, Result, RxOutput,
    RxStatus, TableOut,
};
use std::collections::VecDeque;

mod channel;
mod generator;
mod receiver;
mod watch;

pub use channel::*;
pub use generator::*;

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
}

#[cfg(test)]
mod tests;
