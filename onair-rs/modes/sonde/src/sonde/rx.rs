// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The radiosonde receiver. Every 0.5 s a spectrum of the input (256 bins, 32 blocks) gives the noise floor (its median) and the
//! strongest carrier; one channel follows it: mixer, decimation to 96 kHz through a 10 kHz filter (and a 4.5 kHz one for the
//! +-2.4 kHz types), carrier presence against the noise floor, FM discriminator with a slow AFC, and one symbol slicer per
//! (rate, slicer kind, filter) that feeds the decoders of every type until one locks. Above 1 GHz (LMS6-1680) the channel stays
//! at 192 kHz with an 85 kHz filter.
//! Outputs: one decode per good frame (with its position), a table of the sondes heard with their last position and ascent
//! rate, and the status.

use super::bits::{BitDecoder, Fix};
use super::dsp::{SymbolChain, kaiser_lowpass};
use super::geo::fmt_utc;
use super::{ID, Kind, RATE};
use crate::util::clean;
use onair_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use onair_dsp::{FirDecimator, Mixer};
use rustfft::{Fft, FftPlanner};
use std::collections::VecDeque;
use std::sync::Arc;

const FFT_N: usize = 256;
const SEARCH_BLOCKS: usize = 32;
const SEARCH_PERIOD_S: f64 = 0.5;
const MAX_SONDES: usize = 16;
const CHAN_NOISE_BW: f64 = 20000.0;
const NARROW_CUT: f64 = 4500.0;
const NARROW_NOISE_BW: f64 = 2.0 * NARROW_CUT;

fn tone_dev_for(baud: f64) -> f64 {
    if (baud - 4800.0).abs() < 1.0 || (baud - 2500.0).abs() < 1.0 {
        2400.0
    } else if (baud - 9615.0).abs() < 1.0 || (baud - 9600.0).abs() < 1.0 {
        4800.0
    } else {
        0.0
    }
}

struct Dec {
    d: Box<dyn BitDecoder>,
    kind: Kind,
    chain: usize,
}

struct Channel {
    lband: bool,
    fs2: f64,
    freq: f64,
    freq0: f64,
    mixer: Mixer,
    dec_w: FirDecimator<Complex32>,
    dec_n: Option<FirDecimator<Complex32>>,
    b_mix: Vec<Complex32>,
    b_w: Vec<Complex32>,
    b_n: Vec<Complex32>,
    prev_y: Complex32,
    prev_yn: Complex32,
    p_avg: f32,
    p_avg_n: f32,
    pn: f64,
    pn_n: f64,
    present: bool,
    dc: f32,
    dc_cnt: f64,
    dcn: f32,
    dcn_cnt: f64,
    dc_tau: f64,
    a_p: f32,
    afc_sum: f64,
    afc_cnt: usize,
    afc_len: usize,
    last_present_t: f64,
    decs: Vec<Dec>,
    chains: Vec<SymbolChain>,
    chain_narrow: Vec<bool>,
    chain_soft: Vec<bool>,
    syms: Vec<Vec<u8>>,
    softs: Vec<Vec<f32>>,
    sym_t: Vec<f64>,
    locked: Option<Kind>,
    last_fix_t: f64,
    created_t: f64,
    key: String,
}

impl Channel {
    fn new(lband: bool, freq: f64, t: f64, only: Option<Kind>, tones: bool) -> Channel {
        let (r, cut) = if lband { (1, 85000.0) } else { (2, 10000.0) };
        let fs2 = RATE / r as f64;
        let taps = if lband { 33 } else { 53 };
        let dec_w = FirDecimator::with_taps(r, kaiser_lowpass(taps, cut / RATE, 7.0));
        let dec_n = (!lband)
            .then(|| FirDecimator::with_taps(r, kaiser_lowpass(taps, NARROW_CUT / RATE, 7.0)));
        let mut ch = Channel {
            lband,
            fs2,
            freq,
            freq0: freq,
            mixer: Mixer::new(RATE, -freq),
            dec_w,
            dec_n,
            b_mix: Vec::new(),
            b_w: Vec::new(),
            b_n: Vec::new(),
            prev_y: Complex32::new(1.0, 0.0),
            prev_yn: Complex32::new(1.0, 0.0),
            p_avg: 0.0,
            p_avg_n: 0.0,
            pn: 0.0,
            pn_n: 0.0,
            present: false,
            dc: 0.0,
            dc_cnt: 0.0,
            dcn: 0.0,
            dcn_cnt: 0.0,
            dc_tau: 0.08 * fs2,
            a_p: (1.0 / (0.001 * fs2)) as f32,
            afc_sum: 0.0,
            afc_cnt: 0,
            afc_len: (0.1 * fs2) as usize,
            last_present_t: -1.0,
            decs: Vec::new(),
            chains: Vec::new(),
            chain_narrow: Vec::new(),
            chain_soft: Vec::new(),
            syms: Vec::new(),
            softs: Vec::new(),
            sym_t: Vec::new(),
            locked: None,
            last_fix_t: -1.0,
            created_t: t,
            key: String::new(),
        };
        let kinds: Vec<Kind> = Kind::ALL
            .iter()
            .copied()
            .filter(|&k| only.is_none_or(|o| o == k))
            .filter(|&k| match k {
                Kind::Lms6 => lband,
                Kind::Imet | Kind::Imet54 | Kind::Mrz | Kind::Meisei | Kind::Gth => !lband,
                _ => true,
            })
            .collect();
        for k in kinds {
            let d = k.decoder();
            let baud = d.symbol_rate();
            let mid = d.midpoint();
            let nar = ch.dec_n.is_some() && d.narrow();
            let ci = match (0..ch.chains.len()).find(|&i| {
                (ch.chains[i].baud() - baud).abs() < 1e-6
                    && ch.chains[i].midpoint() == mid
                    && ch.chain_narrow[i] == nar
            }) {
                Some(i) => i,
                None => {
                    let dev = if tones && !mid {
                        tone_dev_for(baud)
                    } else {
                        0.0
                    };
                    ch.chains
                        .push(SymbolChain::new(fs2, baud, d.afsk(), mid, dev));
                    ch.chain_narrow.push(nar);
                    ch.chain_soft.push(false);
                    ch.chains.len() - 1
                }
            };
            if d.wants_soft() {
                ch.chain_soft[ci] = true;
            }
            ch.decs.push(Dec {
                d,
                kind: k,
                chain: ci,
            });
        }
        let n = ch.chains.len();
        ch.syms = vec![Vec::new(); n];
        ch.softs = vec![Vec::new(); n];
        ch.sym_t = vec![0.0; n];
        ch
    }

    fn set_noise(&mut self, noise_var: f64) {
        self.pn = noise_var * CHAN_NOISE_BW / RATE;
        self.pn_n = noise_var * NARROW_NOISE_BW / RATE;
    }

    fn retune(&mut self, f: f64) {
        self.freq = f;
        self.mixer.set_shift(-f);
    }

    fn chain_active(&self, c: usize) -> bool {
        self.decs
            .iter()
            .any(|e| e.chain == c && self.locked.is_none_or(|k| k == e.kind))
    }

    /// Process `x` (at RATE) that starts at stream time `t0`; frames go to `fixes` as (kind, fix, announced Hz).
    fn process(&mut self, x: &[Complex32], t0: f64, fixes: &mut Vec<(Kind, Fix, f64)>) {
        self.mixer.process(x, &mut self.b_mix);
        self.dec_w.process(&self.b_mix, &mut self.b_w);
        if let Some(d) = self.dec_n.as_mut() {
            d.process(&self.b_mix, &mut self.b_n);
        }
        let dt2 = 1.0 / self.fs2;
        let scale = (self.fs2 / (2.0 * std::f64::consts::PI)) as f32;
        let have_noise = self.pn > 0.0;
        for i in 0..self.b_w.len() {
            let y = self.b_w[i];
            self.p_avg += (y.norm_sqr() - self.p_avg) * self.a_p;
            let mut yn = y;
            let mut narrow_pres = false;
            if let Some(&v) = self.b_n.get(i).filter(|_| self.dec_n.is_some()) {
                yn = v;
                self.p_avg_n += (yn.norm_sqr() - self.p_avg_n) * self.a_p;
                let k = if self.present { 1.8 } else { 2.6 };
                narrow_pres = f64::from(self.p_avg_n) > k * self.pn_n;
            }
            let k = if self.present { 1.8 } else { 2.6 };
            let pres =
                self.lband || (have_noise && (narrow_pres || f64::from(self.p_avg) > k * self.pn));
            let t_here = t0 + i as f64 * dt2;
            if pres != self.present {
                if !pres {
                    self.flush(t_here, fixes);
                }
                let long_gap =
                    pres && (self.last_present_t < 0.0 || t_here - self.last_present_t > 0.15);
                self.present = pres;
                for c in self.chains.iter_mut() {
                    c.reset();
                }
                if long_gap {
                    for e in self.decs.iter_mut() {
                        e.d.reset();
                    }
                }
                self.dc = 0.0;
                self.dc_cnt = 0.0;
                self.dcn = 0.0;
                self.dcn_cnt = 0.0;
                self.afc_sum = 0.0;
                self.afc_cnt = 0;
            }
            let cp = y * self.prev_y.conj();
            self.prev_y = y;
            let cpn = yn * self.prev_yn.conj();
            self.prev_yn = yn;
            if !self.present {
                continue;
            }
            self.last_present_t = t_here;
            let d = cp.im.atan2(cp.re) * scale;
            if self.dc_cnt < self.dc_tau {
                self.dc_cnt += 1.0;
                self.dc += (d - self.dc) / self.dc_cnt as f32;
            } else {
                self.dc += (d - self.dc) * (1.0 / self.dc_tau) as f32;
            }
            self.afc_sum += f64::from(d);
            self.afc_cnt += 1;
            let mut dn = d;
            if self.dec_n.is_some() {
                dn = cpn.im.atan2(cpn.re) * scale;
                if self.dcn_cnt < self.dc_tau {
                    self.dcn_cnt += 1.0;
                    self.dcn += (dn - self.dcn) / self.dcn_cnt as f32;
                } else {
                    self.dcn += (dn - self.dcn) * (1.0 / self.dc_tau) as f32;
                }
            }
            for c in 0..self.chains.len() {
                if !self.chain_active(c) {
                    continue;
                }
                let before = self.syms[c].len();
                let soft = if self.chain_soft[c] {
                    Some(&mut self.softs[c])
                } else {
                    None
                };
                let ch = &mut self.chains[c];
                if self.chain_narrow[c] {
                    if ch.tone_on() {
                        ch.push_tone(yn, self.dcn);
                    }
                    ch.step(dn, self.dcn, &mut self.syms[c], soft);
                } else {
                    if ch.tone_on() {
                        ch.push_tone(y, self.dc);
                    }
                    ch.step(d, self.dc, &mut self.syms[c], soft);
                }
                if before == 0 && !self.syms[c].is_empty() {
                    self.sym_t[c] = t_here;
                }
            }
            if self.afc_cnt >= self.afc_len {
                let mean = self.afc_sum / self.afc_cnt as f64;
                self.afc_sum = 0.0;
                self.afc_cnt = 0;
                if mean.abs() > 40.0 && mean.is_finite() {
                    let step = (0.7 * mean).clamp(-2000.0, 2000.0);
                    self.retune(self.freq + step);
                    self.dc -= step as f32;
                    self.dcn -= step as f32;
                }
            }
        }
        self.flush(t0 + x.len() as f64 / RATE, fixes);
    }

    fn flush(&mut self, t_now: f64, fixes: &mut Vec<(Kind, Fix, f64)>) {
        let mut out = Vec::new();
        for c in 0..self.chains.len() {
            if self.syms[c].is_empty() {
                continue;
            }
            for e in self.decs.iter_mut() {
                if e.chain != c || self.locked.is_some_and(|k| k != e.kind) {
                    continue;
                }
                out.clear();
                let soft = (self.chain_soft[c]
                    && e.d.wants_soft()
                    && self.softs[c].len() == self.syms[c].len())
                .then_some(&self.softs[c][..]);
                e.d.push(&self.syms[c], soft, self.sym_t[c], &mut out);
                for f in out.drain(..) {
                    if f.crc_ok {
                        self.locked = Some(e.kind);
                        self.last_fix_t = t_now;
                    }
                    fixes.push((e.kind, f, e.d.announced_hz()));
                }
            }
            self.syms[c].clear();
            self.softs[c].clear();
        }
        if self.locked.is_some() && self.last_fix_t >= 0.0 && t_now - self.last_fix_t > 20.0 {
            self.locked = None;
        }
    }
}

#[derive(Clone, Debug, Default)]
struct SondeRec {
    key: String,
    typ: String,
    subtype: String,
    serial: String,
    frames_ok: u64,
    frames_bad: u64,
    last_t: f64,
    pos: Option<(f64, f64, f64)>,
    max_alt: f64,
    ascent: Option<f64>,
    h_speed: Option<f64>,
    heading: Option<f64>,
    prev_alt: Option<(f64, f64)>,
    temp: Option<f64>,
    rh: Option<f64>,
    pressure: Option<f64>,
    batt: Option<f64>,
    sats: i32,
    freq_hz: f64,
    utc: Option<f64>,
    note: String,
}

pub struct SondeRx {
    center: f64,
    lband: bool,
    only: Option<Kind>,
    tones: bool,
    n: u64,
    fft: Arc<dyn Fft<f32>>,
    win: Vec<f32>,
    win_sq: f64,
    blk: Vec<Complex32>,
    fill: usize,
    acc: Vec<f64>,
    blocks_left: usize,
    capturing: bool,
    next_search_at: u64,
    noise_var: f64,
    snr_db: f32,
    level_db: f32,
    ch: Channel,
    sondes: Vec<SondeRec>,
    frames_ok: u64,
    frames_bad: u64,
    last_decode_t: f64,
    last_text: String,
    work: Vec<Complex32>,
    fixes: Vec<(Kind, Fix, f64)>,
    recent: VecDeque<String>,
}

impl Default for SondeRx {
    fn default() -> Self {
        Self::new()
    }
}

impl SondeRx {
    pub fn new() -> SondeRx {
        let fft = FftPlanner::new().plan_fft_forward(FFT_N);
        let win: Vec<f32> = (0..FFT_N)
            .map(|i| {
                (0.5 - 0.5 * (2.0 * std::f64::consts::PI * (i as f64 + 0.5) / FFT_N as f64).cos())
                    as f32
            })
            .collect();
        let win_sq = win.iter().map(|&w| f64::from(w) * f64::from(w)).sum();
        SondeRx {
            center: 0.0,
            lband: false,
            only: None,
            tones: true,
            n: 0,
            fft,
            win,
            win_sq,
            blk: vec![Complex32::new(0.0, 0.0); FFT_N],
            fill: 0,
            acc: vec![0.0; FFT_N],
            blocks_left: 0,
            capturing: false,
            next_search_at: (0.05 * RATE) as u64,
            noise_var: 0.0,
            snr_db: 0.0,
            level_db: -150.0,
            ch: Channel::new(false, 0.0, 0.0, None, true),
            sondes: Vec::new(),
            frames_ok: 0,
            frames_bad: 0,
            last_decode_t: -1e9,
            last_text: String::new(),
            work: Vec::new(),
            fixes: Vec::new(),
            recent: VecDeque::new(),
        }
    }

    fn t(&self) -> f64 {
        self.n as f64 / RATE
    }

    fn new_channel(&mut self, freq: f64) {
        let t = self.t();
        self.ch = Channel::new(self.lband, freq, t, self.only, self.tones);
        if self.noise_var > 0.0 {
            self.ch.set_noise(self.noise_var);
        }
    }

    fn feed_search(&mut self, x: &[Complex32]) {
        let mut i = 0;
        while i < x.len() {
            let pos = self.n + i as u64;
            if !self.capturing {
                if pos < self.next_search_at {
                    i += ((self.next_search_at - pos) as usize).min(x.len() - i);
                    continue;
                }
                self.capturing = true;
                self.blocks_left = SEARCH_BLOCKS;
                self.fill = 0;
                self.acc.fill(0.0);
            }
            let seg = (x.len() - i).min(FFT_N - self.fill);
            self.blk[self.fill..self.fill + seg].copy_from_slice(&x[i..i + seg]);
            self.fill += seg;
            i += seg;
            if self.fill == FFT_N {
                self.fill = 0;
                for (b, &w) in self.blk.iter_mut().zip(&self.win) {
                    *b *= w;
                }
                self.fft.process(&mut self.blk);
                for (a, b) in self.acc.iter_mut().zip(&self.blk) {
                    *a += f64::from(b.norm_sqr());
                }
                self.blocks_left -= 1;
                if self.blocks_left == 0 {
                    self.capturing = false;
                    self.next_search_at = self.n + i as u64 + (SEARCH_PERIOD_S * RATE) as u64;
                    self.analyze();
                }
            }
        }
    }

    fn analyze(&mut self) {
        let n = FFT_N;
        let bin = RATE / n as f64;
        let mut p: Vec<f64> = (0..n)
            .map(|j| self.acc[(j + n / 2) % n] / SEARCH_BLOCKS as f64)
            .collect();
        let c = n / 2;
        let rep = 0.5 * (p[c - 3] + p[c + 3]);
        for v in p.iter_mut().take(c + 2).skip(c - 1) {
            *v = rep;
        }
        let (lo, hi) = (n / 10, n * 9 / 10);
        let mut tmp = p[lo..hi].to_vec();
        tmp.sort_by(|a, b| a.total_cmp(b));
        let floor = tmp[tmp.len() / 2];
        if !(floor > 0.0) || !floor.is_finite() {
            return;
        }
        self.noise_var = floor / self.win_sq;
        self.ch.set_noise(self.noise_var);
        let total: f64 = p.iter().sum::<f64>() / self.win_sq / n as f64;
        self.level_db = (10.0 * total.max(1e-15).log10()) as f32;
        // the strongest carrier: box sum over +-4 kHz
        let w = (4000.0 / bin).round() as usize;
        let mut cum = vec![0.0; n + 1];
        for j in 0..n {
            cum[j + 1] = cum[j] + p[j];
        }
        let box_r = |j: usize| {
            let (a, b) = (j.saturating_sub(w), (j + w).min(n - 1));
            (cum[b + 1] - cum[a]) / ((b - a + 1) as f64 * floor)
        };
        let mut best: Option<(f64, usize)> = None;
        for j in lo + w..hi - w {
            let r = box_r(j);
            if r >= 10f64.powf(0.6) && best.is_none_or(|(br, _)| r > br) {
                best = Some((r, j));
            }
        }
        let Some((_, j)) = best else {
            return;
        };
        let cw = (6000.0 / bin).round() as usize;
        let (mut sw, mut sf, mut mx, mut sum, mut cnt) = (0.0, 0.0, 0.0f64, 0.0, 0);
        for k in j.saturating_sub(cw)..=(j + cw).min(n - 1) {
            sum += p[k];
            mx = mx.max(p[k]);
            cnt += 1;
            let s = (p[k] - floor).max(0.0);
            sw += s;
            sf += s * (k as f64 - (n / 2) as f64) * bin;
        }
        if mx > 7.0 * sum / cnt as f64 || sw <= 0.0 {
            return; // a spur
        }
        let off = sf / sw;
        let (mut sig, mut nb) = (0.0, 0);
        for k in j.saturating_sub(cw / 2 + 1)..=(j + cw / 2 + 1).min(n - 1) {
            sig += (p[k] - floor).max(0.0);
            nb += 1;
        }
        let level = (10.0 * (sig / (floor * nb as f64)).max(1e-3).log10()) as f32;
        let t = self.t();
        let fresh = self.ch.last_fix_t >= 0.0 && t - self.ch.last_fix_t < 10.0;
        if (self.ch.freq - off).abs() < 7500.0 || !fresh {
            self.snr_db = level;
        }
        if !fresh && level >= 6.0 && (self.ch.freq - off).abs() > 300.0 && !self.lband {
            if (self.ch.freq - off).abs() > 7500.0 {
                self.new_channel(off);
            } else {
                self.ch.retune(off);
            }
        }
        // a channel that drifted away without a sonde starts again
        if !fresh && (self.ch.freq - self.ch.freq0).abs() > 12000.0 && t - self.ch.created_t > 15.0
        {
            self.new_channel(off);
        }
    }

    fn handle_fix(&mut self, kind: Kind, f: Fix, announced: f64, out: &mut RxOutput) {
        let t = self.t();
        if !f.crc_ok {
            self.frames_bad += 1;
            if let Some(r) = self.sondes.iter_mut().find(|s| s.key == self.ch.key) {
                r.frames_bad += 1;
            }
            return;
        }
        self.frames_ok += 1;
        self.last_decode_t = t;
        let freq_hz = if self.center > 0.0 {
            self.center + self.ch.freq
        } else {
            announced
        };
        let mut serial = f.serial.clone();
        if serial.is_empty() && kind == Kind::Imet {
            serial = format!("iMet-{:.0}", freq_hz / 1000.0);
        }
        let key = if !serial.is_empty() {
            format!("{}:{}", f.typ, serial)
        } else if !self.ch.key.is_empty() {
            self.ch.key.clone()
        } else {
            return;
        };
        self.ch.key = key.clone();
        let idx = match self.sondes.iter().position(|s| s.key == key) {
            Some(i) => i,
            None => {
                if self.sondes.len() >= MAX_SONDES {
                    let old = (0..self.sondes.len())
                        .min_by(|&a, &b| self.sondes[a].last_t.total_cmp(&self.sondes[b].last_t))
                        .unwrap_or(0);
                    self.sondes.remove(old);
                }
                self.sondes.push(SondeRec {
                    key: key.clone(),
                    typ: f.typ.into(),
                    serial: serial.clone(),
                    sats: -1,
                    ..SondeRec::default()
                });
                self.sondes.len() - 1
            }
        };
        let r = &mut self.sondes[idx];
        r.frames_ok += 1;
        r.last_t = t;
        if !f.subtype.is_empty() {
            r.subtype = f.subtype.clone();
        }
        if !serial.is_empty() {
            r.serial = serial.clone();
        }
        r.freq_hz = freq_hz;
        if let Some((lat, lon, alt)) = f.pos {
            r.pos = Some((lat, lon, alt));
            r.max_alt = r.max_alt.max(alt);
            let ft = f.time.unwrap_or(t);
            match f.vel {
                Some((vu, _, _)) => r.ascent = Some(vu),
                None => {
                    if let Some((pa, pt)) = r.prev_alt {
                        let dt = ft - pt;
                        if (0.5..600.0).contains(&dt) {
                            let v = (alt - pa) / dt;
                            r.ascent = Some(r.ascent.map_or(v, |a| 0.7 * a + 0.3 * v));
                        }
                    }
                }
            }
            r.prev_alt = Some((alt, ft));
        }
        if let Some((_, hs, hd)) = f.vel {
            r.h_speed = Some(hs);
            r.heading = Some(hd);
        }
        if f.sats >= 0 {
            r.sats = f.sats;
        }
        r.temp = f.temp_c.or(r.temp);
        r.rh = f.humidity.or(r.rh);
        r.pressure = f.pressure_hpa.or(r.pressure);
        r.batt = f.battery_v.or(r.batt);
        r.utc = f.time.or(r.utc);
        r.note = f.note.clone();
        let r = r.clone();

        // the decode
        let name = if f.subtype.is_empty() {
            f.typ.to_string()
        } else {
            f.subtype.clone()
        };
        let mut summary = format!("{name} {}", r.serial);
        let mut d = Decode::new(ID, String::new())
            .field("type", f.typ)
            .field("subtype", &name)
            .field("serial", &r.serial);
        if f.frame >= 0 {
            d = d.field("frame", f.frame);
        }
        if let Some((lat, lon, alt)) = f.pos {
            summary += &format!(" {lat:.5} {lon:.5} {alt:.0} m");
            d = d
                .field("lat", format!("{lat:.6}"))
                .field("lon", format!("{lon:.6}"))
                .field("alt_m", format!("{alt:.1}"))
                .at(lat, lon);
        }
        if let Some(a) = r.ascent {
            summary += &format!(" {a:+.1} m/s");
            d = d.field("ascent_ms", format!("{a:.1}"));
        }
        if let Some((_, hs, hd)) = f.vel {
            d = d
                .field("hspeed_ms", format!("{hs:.1}"))
                .field("heading_deg", format!("{hd:.0}"));
        }
        if f.sats >= 0 {
            d = d.field("sats", f.sats);
        }
        if let Some(tc) = f.temp_c {
            summary += &format!(" {tc:.1} C");
            d = d.field("temp_c", format!("{tc:.1}"));
        }
        if let Some(h) = f.humidity {
            summary += &format!(" {h:.0} %");
            d = d.field("rh_pct", format!("{h:.1}"));
        }
        if let Some(p) = f.pressure_hpa {
            d = d.field("pressure_hpa", format!("{p:.1}"));
        }
        if let Some(b) = f.battery_v {
            d = d.field("battery_v", format!("{b:.2}"));
        }
        if let Some(k) = f.burst_kill_s {
            d = d.field("burst_kill_s", k);
        }
        if let Some(ut) = f.time {
            d = d.field("utc", fmt_utc(ut));
        }
        if freq_hz > 0.0 {
            d = d.field("freq_mhz", format!("{:.3}", freq_hz / 1e6));
        }
        if announced > 0.0 {
            d = d.field("announced_mhz", format!("{:.3}", announced / 1e6));
        }
        if f.corrected > 0 {
            d = d.field("corrected", f.corrected);
        }
        if !f.note.is_empty() {
            d = d.field("note", &f.note);
        }
        d.summary = summary.clone();
        out.decodes.push(d);
        self.last_text = summary;
        self.recent.push_back(r.key.clone());
        if self.recent.len() > 4 {
            self.recent.pop_front();
        }
        out.tables.push(self.table());
    }

    fn table(&self) -> TableOut {
        let t = self.t();
        let mut ord: Vec<&SondeRec> = self.sondes.iter().collect();
        ord.sort_by(|a, b| b.last_t.total_cmp(&a.last_t));
        let opt = |v: Option<f64>, p: usize| v.map_or(String::new(), |x| format!("{x:.p$}"));
        TableOut {
            key: "sondes".into(),
            title: "Radiosondes".into(),
            columns: [
                "Serial",
                "Type",
                "Lat",
                "Lon",
                "Alt (m)",
                "Max alt (m)",
                "Ascent (m/s)",
                "Speed (m/s)",
                "Heading",
                "Temp (C)",
                "RH (%)",
                "Sats",
                "Battery (V)",
                "Frames",
                "Bad",
                "Last heard (s)",
                "Freq (MHz)",
                "Note",
            ]
            .iter()
            .map(|s| (*s).to_string())
            .collect(),
            rows: ord
                .iter()
                .map(|r| {
                    vec![
                        r.serial.clone(),
                        if r.subtype.is_empty() {
                            r.typ.clone()
                        } else {
                            r.subtype.clone()
                        },
                        opt(r.pos.map(|p| p.0), 5),
                        opt(r.pos.map(|p| p.1), 5),
                        opt(r.pos.map(|p| p.2), 0),
                        if r.pos.is_some() {
                            format!("{:.0}", r.max_alt)
                        } else {
                            String::new()
                        },
                        opt(r.ascent, 1),
                        opt(r.h_speed, 1),
                        opt(r.heading, 0),
                        opt(r.temp, 1),
                        opt(r.rh, 0),
                        if r.sats >= 0 {
                            r.sats.to_string()
                        } else {
                            String::new()
                        },
                        opt(r.batt, 2),
                        r.frames_ok.to_string(),
                        r.frames_bad.to_string(),
                        format!("{:.0}", (t - r.last_t).max(0.0)),
                        if r.freq_hz > 0.0 {
                            format!("{:.3}", r.freq_hz / 1e6)
                        } else {
                            String::new()
                        },
                        r.note.clone(),
                    ]
                })
                .collect(),
        }
    }
}

impl Receiver for SondeRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for part in iq.chunks(8192) {
            self.work.clear();
            self.work.extend(part.iter().map(|&x| clean(x)));
            let work = std::mem::take(&mut self.work);
            self.feed_search(&work);
            let t0 = self.t();
            let mut fixes = std::mem::take(&mut self.fixes);
            fixes.clear();
            self.ch.process(&work, t0, &mut fixes);
            self.n += work.len() as u64;
            for (k, f, a) in fixes.drain(..) {
                self.handle_fix(k, f, a, out);
            }
            self.fixes = fixes;
            self.work = work;
        }
    }

    fn status(&self) -> RxStatus {
        let t = self.t();
        let locked = t - self.last_decode_t < 5.0;
        let text = if locked {
            self.last_text.clone()
        } else if self.ch.present {
            format!("carrier at {:+.1} kHz, searching", self.ch.freq / 1000.0)
        } else {
            "no sonde".into()
        };
        RxStatus {
            locked,
            level_db: self.level_db,
            snr_db: (self.noise_var > 0.0).then_some(self.snr_db),
            text,
            decodes: self.frames_ok,
        }
    }

    fn reset(&mut self) {
        let keep = std::mem::take(&mut self.sondes);
        let (center, lband, only, tones) = (self.center, self.lband, self.only, self.tones);
        *self = SondeRx::new();
        self.sondes = keep;
        self.center = center;
        self.lband = lband;
        self.only = only;
        self.tones = tones;
        self.new_channel(0.0);
    }

    fn params(&self) -> Vec<Param> {
        let mut types = vec!["auto"];
        types.extend(Kind::ALL.iter().map(|k| k.name()));
        vec![
            Param::choice(
                "type",
                "Sonde type",
                self.only.map_or("auto", |k| k.name()),
                &types,
            ),
            Param::bool(
                "tones",
                "Symbols from tone energies (RS41, RS92, DFM, M10, M20)",
                self.tones,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "type" => {
                if value == "auto" {
                    self.only = None;
                } else {
                    self.only = Some(
                        Kind::from_name(value)
                            .ok_or_else(|| Error::Format(format!("unknown type {value}")))?,
                    );
                }
            }
            "tones" => {
                self.tones = match value {
                    "true" => true,
                    "false" => false,
                    _ => return Err(Error::Format(format!("\"{value}\": not true or false"))),
                }
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        let f = self.ch.freq;
        self.new_channel(f);
        Ok(())
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let c = center + offset;
        self.center = if c.is_finite() { c } else { 0.0 };
        let lband = self.center > 1.0e9;
        if lband != self.lband {
            self.lband = lband;
            self.new_channel(0.0);
        }
    }
}
