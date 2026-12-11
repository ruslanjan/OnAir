// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Modulation quality (MER / EVM) meter for a blind M-PSK carrier (port of `core/src/x40/x40_evm.cpp` and `mer_const.h`).
//! Every 2 s: the symbol rate from the lines of the squared envelope (the strongest three are tried), the order M and the
//! carrier from the M-th power line (smallest of 2, 4, 8 with a clear line), a root-raised-cosine matched filter (roll-off
//! 0.2, 0.35, 0.5: the best reading is kept), Gardner timing and a decision-directed phase loop; MER is the symbol power
//! over the error power against the nearest ideal points, EVM the same as a percentage. Hard decisions flatter the reading
//! below about 8 dB. QAM, APSK, FSK and OFDM are not measured. The constellation is shown as a picture.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ImageOut, ModeId, Receiver};
use std::cell::Cell;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("mer");
pub const RATE: f64 = 100_000.0;

const WORK: f64 = 100_000.0;
const CUT: f64 = 45_000.0;
const MIN_BAUD: f64 = 300.0;
const BLOCK_SEC: f64 = 2.0;
const RATE_RATIO: f32 = 8.0;
const MIN_MER: f64 = 4.0;
const MER_SYMBOLS: usize = 2000;
const IMG: usize = 200;

#[derive(Default)]
pub struct EvmDec {
    dec: Decimator,
    rate: f64,
    t: f64,
    last_log_t: f64,
    last_mer: f64,
    block_n: usize,
    nf: usize,
    skip: usize,
    buf: Vec<C32>,
    have: bool,
    locked: bool,
    last_m: i32,
    meas: Meas,
    seq: u64,
    sent: Cell<u64>,
}

impl EvmDec {
    pub fn new() -> Self {
        EvmDec::default()
    }
    fn bin_hz(&self) -> f64 {
        self.rate / self.nf as f64
    }
    fn wrap(&self, mut f: f64) -> f64 {
        f = f.rem_euclid(self.rate);
        if f > self.rate / 2.0 {
            f -= self.rate;
        }
        f
    }
    fn spectrum(&self, z: &[C32]) -> Vec<f32> {
        let n = z.len();
        let mut a = vec![C32::default(); self.nf];
        for (i, v) in z.iter().enumerate() {
            a[i] = v * (0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos()) as f32;
        }
        fftx(&mut a);
        a.iter().map(|v| v.norm_sqr()).collect()
    }
    fn analyse(&mut self, out: &mut Sink) {
        self.have = true;
        let n = self.buf.len();
        let mut x = std::mem::take(&mut self.buf);
        let pw = x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / n as f64;
        if !(pw >= 1e-14) {
            self.locked = false;
            out.bad();
            return;
        }
        let sc = (1.0 / pw.sqrt()) as f32;
        x.iter_mut().for_each(|v| *v *= sc);
        out.energy();
        let nf = self.nf;
        let bh = self.bin_hz();
        let fof = |k: usize| if k < nf / 2 { k as f64 } else { k as f64 - nf as f64 } * bh;
        // 1. the spectral centroid (a rough carrier)
        let p = self.spectrum(&x);
        let med = median(&p) as f64;
        let (mut sw, mut sf) = (0.0, 0.0);
        {
            let w = 64usize;
            let mut cs = vec![0f64; nf + 1];
            for k in 0..nf {
                cs[k + 1] = cs[k] + p[k] as f64;
            }
            for k in 0..nf {
                let a = k.saturating_sub(w / 2);
                let b = nf.min(k + w / 2);
                let wt = ((cs[b] - cs[a]) / (b - a) as f64 - 1.5 * med).max(0.0);
                if wt <= 0.0 {
                    continue;
                }
                sw += wt;
                sf += wt * fof(k);
            }
        }
        if sw <= 0.0 {
            self.locked = false;
            out.bad();
            return;
        }
        let fc0 = sf / sw;
        // 2. symbol rate candidates: the lines of the squared envelope
        let me = x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / n as f64;
        let e: Vec<C32> = x
            .iter()
            .map(|v| C32::new((v.norm_sqr() as f64 - me) as f32, 0.0))
            .collect();
        let es = self.spectrum(&e);
        let k_lo = ((MIN_BAUD / bh) as usize).max(2);
        let k_hi = ((self.rate / 3.0 / bh) as usize).min(nf / 2);
        if k_hi <= k_lo + 2 {
            return;
        }
        let med_e = median(&es[k_lo..k_hi]);
        let mut cand: Vec<usize> = Vec::new();
        for _ in 0..3 {
            let mut kb: Option<usize> = None;
            for k in k_lo..k_hi {
                let close = cand.iter().any(|&c| (k as i64 - c as i64).abs() < 20);
                if !close && kb.is_none_or(|b| es[k] > es[b]) {
                    kb = Some(k);
                }
            }
            match kb {
                Some(k) if es[k] >= RATE_RATIO * med_e => cand.push(k),
                _ => break,
            }
        }
        if cand.is_empty() {
            self.locked = false;
            out.bad();
            return;
        }
        // 3. the M-th power spectra
        let ms = [2, 4, 8];
        let zs: Vec<Vec<f32>> = ms
            .iter()
            .map(|&m| {
                let z: Vec<C32> = x.iter().map(|v| cpow(*v, m)).collect();
                self.spectrum(&z)
            })
            .collect();
        let mut best = Meas {
            mer: -1e9,
            ..Default::default()
        };
        let nfi = nf as i64;
        for &kc in &cand {
            let baud = refine(&es, kc) * bh;
            let (mut m_found, mut fc) = (0, 0.0);
            for (mi, &m) in ms.iter().enumerate() {
                let z = &zs[mi];
                let ex = self.wrap(m as f64 * fc0);
                let ek = (((if ex < 0.0 { ex + self.rate } else { ex }) / bh).round()) as i64;
                let hw = ((m as f64 * 0.12 * baud / bh) as i64).max(4);
                let (mut kp, mut pk) = (-1i64, 0f32);
                for d in -hw..=hw {
                    let k = ((ek + d) % nfi + nfi) % nfi;
                    if z[k as usize] > pk {
                        pk = z[k as usize];
                        kp = k;
                    }
                }
                let (mut nb, mut nn) = (0.0f64, 0);
                if kp >= 0 {
                    for d in -hw..=hw {
                        if (d + ek - kp).abs() <= 5 {
                            continue;
                        }
                        nb += z[(((ek + d) % nfi + nfi) % nfi) as usize] as f64;
                        nn += 1;
                    }
                }
                if kp >= 0 && nn > 0 && pk as f64 > 25.0 * nb / nn as f64 {
                    m_found = m;
                    let mut fl = refine(z, kp as usize) * bh;
                    if fl > self.rate / 2.0 {
                        fl -= self.rate;
                    }
                    fc = fc0 + self.wrap(fl - ex) / m as f64;
                    break;
                }
            }
            if m_found == 0 {
                continue;
            }
            // an unmodulated carrier has a line at every "rate": a modulated one spreads its power over a symbol rate
            let (mut inner, mut outer) = (0.0, 0.0);
            for k in 0..nf {
                let f = self.wrap(fof(k) - fc).abs();
                let w = (p[k] as f64 - med).max(0.0);
                if f < baud {
                    outer += w;
                    if f < 0.2 * baud {
                        inner += w;
                    }
                }
            }
            if outer <= 0.0 || inner > 0.7 * outer {
                continue;
            }
            // 4. mix down, bring the rate to about 8 samples per symbol
            let mut y = Vec::with_capacity(n);
            let dp = -2.0 * PI * fc / self.rate;
            let mut ph = 0.0f64;
            for v in &x {
                y.push(v * C32::new(ph.cos() as f32, ph.sin() as f32));
                ph = (ph + dp) % (2.0 * PI);
            }
            let q = ((self.rate / (8.0 * baud)).floor() as usize).max(1);
            let r: Vec<C32> = y
                .chunks_exact(q)
                .map(|c| c.iter().sum::<C32>() / q as f32)
                .collect();
            let sps = self.rate / q as f64 / baud;
            for al in [0.2, 0.35, 0.5] {
                let mm = measure(&r, sps, al, m_found);
                if mm.ok && mm.mer > best.mer {
                    best = mm;
                    best.alpha = al;
                    best.m = m_found;
                    best.baud = baud;
                    best.fc = fc;
                }
            }
        }
        if !best.ok || best.mer < MIN_MER {
            self.locked = false;
            out.bad();
            return;
        }
        self.meas = best;
        self.seq += 1;
        self.locked = true;
        let b = &self.meas;
        out.good(b.mer as f32, b.fc);
        let changed = b.m != self.last_m
            || (b.mer - self.last_mer).abs() > 3.0
            || self.t - self.last_log_t > 30.0;
        if changed {
            out.row_with(
                "MER",
                name(b.m),
                format!(
                    "MER {:.1} dB, EVM {:.1} %, {:.2} kBd, carrier {:+.1} Hz",
                    b.mer,
                    b.evm,
                    b.baud / 1000.0,
                    b.fc
                ),
                to_db(pw as f32),
                vec![
                    ("mer_db".into(), format!("{:.1}", b.mer)),
                    ("baud".into(), format!("{:.1}", b.baud)),
                ],
            );
            self.last_log_t = self.t;
            self.last_mer = b.mer;
            self.last_m = b.m;
        }
    }
    fn constellation(&self) -> ImageOut {
        let mut rgba = vec![0u8; IMG * IMG * 4];
        for px in rgba.chunks_exact_mut(4) {
            px.copy_from_slice(&[16, 18, 24, 255]);
        }
        let scale = IMG as f32 / 3.0;
        let put = |rgba: &mut Vec<u8>, x: i64, y: i64, c: [u8; 4]| {
            if x >= 0 && y >= 0 && (x as usize) < IMG && (y as usize) < IMG {
                let o = (y as usize * IMG + x as usize) * 4;
                rgba[o..o + 4].copy_from_slice(&c);
            }
        };
        let h = IMG as i64 / 2;
        for i in 0..IMG as i64 {
            put(&mut rgba, i, h, [60, 60, 70, 255]);
            put(&mut rgba, h, i, [60, 60, 70, 255]);
        }
        for s in &self.meas.syms {
            let x = (h as f32 + s.re * scale).round() as i64;
            let y = (h as f32 - s.im * scale).round() as i64;
            put(&mut rgba, x, y, [120, 200, 255, 255]);
        }
        for k in 0..self.meas.m.max(1) {
            let a = 2.0 * PI * k as f64 / self.meas.m.max(1) as f64;
            let cx = (h as f64 + a.cos() * scale as f64).round() as i64;
            let cy = (h as f64 - a.sin() * scale as f64).round() as i64;
            for d in -3..=3 {
                put(&mut rgba, cx + d, cy, [255, 120, 80, 255]);
                put(&mut rgba, cx, cy + d, [255, 120, 80, 255]);
            }
        }
        ImageOut {
            key: "constellation".into(),
            title: format!("{} constellation", name(self.meas.m)),
            width: IMG as u32,
            height: IMG as u32,
            rgba,
            partial: false,
        }
    }
}

impl Decoder for EvmDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.block_n = (BLOCK_SEC * self.rate) as usize;
        self.nf = self.block_n.next_power_of_two();
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.buf.clear();
        self.skip = (0.1 * self.rate) as usize;
        self.have = false;
        self.locked = false;
        self.last_log_t = -1e9;
        self.last_mer = -99.0;
        self.last_m = 0;
        self.t = 0.0;
        self.meas = Meas::default();
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec.push(s) else { continue };
            self.t += 1.0 / self.rate;
            if self.skip > 0 {
                self.skip -= 1;
                continue;
            }
            self.buf.push(a);
            if self.buf.len() >= self.block_n {
                self.analyse(out);
                self.buf.clear();
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have {
            t.headline = "waiting for data".into();
            return;
        }
        if !self.locked {
            t.headline = "no PSK carrier found (needs a carrier with a clear symbol rate)".into();
            return;
        }
        let m = &self.meas;
        t.headline = format!(
            "{} {:.2} kBd: MER {:.1} dB, EVM {:.1} %",
            name(m.m),
            m.baud / 1000.0,
            m.mer,
            m.evm
        );
        if self.sent.get() != self.seq {
            self.sent.set(self.seq);
            t.images.push(self.constellation());
        }
        t.fact(
            "modulation",
            format!("{} (M-th power line of order {})", name(m.m), m.m),
        );
        t.fact("MER", format!("{:.1} dB", m.mer));
        t.fact("EVM", format!("{:.1} % of the RMS amplitude", m.evm));
        t.fact("symbol rate", format!("{:.2} Bd", m.baud));
        t.fact(
            "carrier offset",
            format!("{:+.1} Hz from the tuned frequency", m.fc),
        );
        t.fact(
            "filter roll-off",
            format!("{:.2} (the best of 0.20, 0.35, 0.50)", m.alpha),
        );
        t.fact(
            "symbols measured",
            format!("{} in the last {BLOCK_SEC:.0} s", m.n_sym),
        );
        t.fact(
            "note",
            "hard decisions: below about 8 dB the reading is too good",
        );
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(ID, Kind::Measure, RATE, Box::new(EvmDec::new())))
}

mod generator;
mod measure;
pub use generator::*;
pub use measure::*;

#[cfg(test)]
mod tests;
