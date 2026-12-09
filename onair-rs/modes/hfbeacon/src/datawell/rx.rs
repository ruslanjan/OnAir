// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Datawell Waverider buoy HF link monitor, the signal path. Port of core/src/datawell/datawell_rx.cpp.
//!
//! Chain: mix by the signal offset, two integrate-and-dump stages to ~16 kHz, a Hann FFT averaged over a few seconds
//! finds the strongest cluster of energy (centre, width of 90 % of its power); its width tells the format. A narrow
//! chain (mix to the centre, FIR and decimate by 4, low pass of 400 Hz) feeds a frequency discriminator: the mean
//! frequency over a symbol is the tone (continuous phase FSK), a loop over 17 sampling phases tracks the symbol clock,
//! the tones adapt to the signal. 2FSK bits go to the HXV decoder; 4FSK bits to the frame finder.

use super::frames::{self, CrcHit, Sync};
use super::hxv::{BlockDone, HxvDecoder};
use crate::common::{FftPlan, clean};
use onair_core::Complex32;
use std::collections::VecDeque;

pub const BAUD: f64 = 81.92;
pub const SHIFT_2FSK: f64 = 129.0;
pub const SPACING_4FSK: f64 = 78.0;

const FFT_N: usize = 2048;
const HOP: usize = 1024;
const HYP: usize = 17;
const HYP_C: usize = 8;
const BITS_KEEP: usize = 24_000;
const WIN_BITS: usize = 8192;
pub const FRAMES_MAX: usize = 40;

type Cd = num_complex::Complex<f64>;

fn lowpass(taps: usize, cutoff: f64) -> Vec<f32> {
    let mut h: Vec<f64> = (0..taps)
        .map(|i| {
            let x = i as f64 - 0.5 * (taps - 1) as f64;
            let s = if x.abs() < 1e-9 {
                2.0 * cutoff
            } else {
                (std::f64::consts::TAU * cutoff * x).sin() / (std::f64::consts::PI * x)
            };
            s * (0.54 - 0.46 * (std::f64::consts::TAU * i as f64 / (taps - 1) as f64).cos())
        })
        .collect();
    let sum: f64 = h.iter().sum();
    for v in &mut h {
        *v /= sum;
    }
    h.into_iter().map(|v| v as f32).collect()
}

#[derive(Debug, Clone)]
struct Fir {
    h: Vec<f32>,
    hist: Vec<Complex32>,
    idx: usize,
}

impl Fir {
    fn new(h: Vec<f32>) -> Fir {
        let n = h.len();
        Fir {
            h,
            hist: vec![Complex32::default(); n],
            idx: 0,
        }
    }
    fn push(&mut self, v: Complex32) {
        self.idx = if self.idx == 0 {
            self.h.len() - 1
        } else {
            self.idx - 1
        };
        self.hist[self.idx] = v;
    }
    fn out(&self) -> Complex32 {
        let (a, b) = self.hist.split_at(self.idx);
        let mut acc = Complex32::default();
        for (h, v) in self.h.iter().zip(b.iter().chain(a.iter())) {
            acc += v * *h;
        }
        acc
    }
}

/// A frame of the 4FSK bit stream cut at the found period.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct DwFrame {
    pub hex: String,
    pub crc_ok: bool,
}

/// Events of one `process` call.
#[derive(Debug, Default)]
pub struct Events {
    pub blocks: Vec<BlockDone>,
    pub frames: Vec<DwFrame>,
}

/// The format guess from the bandwidth.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Format {
    #[default]
    Tone,
    Fsk2,
    Fsk4,
}

impl Format {
    pub fn name(self) -> &'static str {
        match self {
            Format::Tone => "carrier / narrow tone",
            Format::Fsk2 => "2FSK",
            Format::Fsk4 => "4MFSK",
        }
    }
}

pub struct DwRx {
    pub rate: f64,
    pub offset: f64,
    pub forced: Option<Format>,
    r_a: f64,
    r_b: f64,
    mix_ph: Cd,
    mix_rot: Cd,
    mix_n: u32,
    d_a1: usize,
    d_a2: usize,
    c1: usize,
    c2: usize,
    acc1: Cd,
    acc2: Cd,
    pub n_in: u64,
    n_wide: u64,
    power: f64,
    n_power: u64,
    pub level_db: f32,
    // wide detector
    fft: FftPlan,
    win: Vec<f32>,
    fw: Vec<Complex32>,
    fw_pos: usize,
    fw_new: usize,
    psd: Vec<f32>,
    psd_init: bool,
    fbuf: Vec<Complex32>,
    present: u32,
    absent: u32,
    pub found: bool,
    pub fc: f64,
    pub bw90: f64,
    pub peak_db: f64,
    pub snr100: f64,
    pub cls: Format,
    cur_cls: Option<Format>,
    // narrow chain
    n_ph: Cd,
    fc_used: f64,
    f4: Fir,
    flp: Fir,
    dec4: usize,
    z_prev: Complex32,
    cum: Vec<f64>,
    n_b: i64,
    // symbols
    nl: usize,
    baud_nom: f64,
    pub t_sym: f64,
    t_nom: f64,
    sym_end: f64,
    pub sp: f64,
    lev: [f64; 4],
    err: [f64; HYP],
    kcur: usize,
    q: f64,
    pub locked: bool,
    lock_lost_at: i64,
    pub symbols: u64,
    // bits and frames
    pub hxv: HxvDecoder,
    bits: Vec<u8>,
    abs_base: i64,
    next_analysis: f64,
    pub period: usize,
    pub period_z: f64,
    pub sync: Sync,
    origin_mod: i64,
    next_frame: i64,
    pub hit: CrcHit,
    pub frames_ok: u64,
    pub frames_bad: u64,
    pub frames: VecDeque<DwFrame>,
    next_report: u64,
}

impl DwRx {
    pub fn new(rate: f64) -> DwRx {
        let rate = if rate.is_finite() && rate >= 8000.0 {
            rate
        } else {
            48_000.0
        };
        let da = ((rate / 16_000.0).round() as usize).max(1);
        let d_a1 = ((da as f64).sqrt().ceil() as usize).max(1);
        let d_a2 = ((da as f64 / d_a1 as f64).round() as usize).max(1);
        let r_a = rate / (d_a1 * d_a2) as f64;
        let r_b = r_a / 4.0;
        let win = (0..FFT_N)
            .map(|i| (0.5 - 0.5 * (std::f64::consts::TAU * i as f64 / FFT_N as f64).cos()) as f32)
            .collect();
        let mut r = DwRx {
            rate,
            offset: 0.0,
            forced: None,
            r_a,
            r_b,
            mix_ph: Cd::new(1.0, 0.0),
            mix_rot: Cd::new(1.0, 0.0),
            mix_n: 0,
            d_a1,
            d_a2,
            c1: 0,
            c2: 0,
            acc1: Cd::default(),
            acc2: Cd::default(),
            n_in: 0,
            n_wide: 0,
            power: 0.0,
            n_power: 0,
            level_db: -200.0,
            fft: FftPlan::new(FFT_N),
            win,
            fw: vec![Complex32::default(); FFT_N],
            fw_pos: 0,
            fw_new: 0,
            psd: vec![0.0; FFT_N],
            psd_init: false,
            fbuf: vec![Complex32::default(); FFT_N],
            present: 0,
            absent: 0,
            found: false,
            fc: 0.0,
            bw90: 0.0,
            peak_db: 0.0,
            snr100: 0.0,
            cls: Format::Tone,
            cur_cls: None,
            n_ph: Cd::new(1.0, 0.0),
            fc_used: 0.0,
            f4: Fir::new(lowpass(63, 600.0 / r_a)),
            flp: Fir::new(lowpass(65, 400.0 / r_b)),
            dec4: 0,
            z_prev: Complex32::default(),
            cum: vec![0.0; 8192],
            n_b: 0,
            nl: 2,
            baud_nom: BAUD,
            t_sym: 0.0,
            t_nom: 0.0,
            sym_end: 0.0,
            sp: SHIFT_2FSK,
            lev: [0.0; 4],
            err: [0.25; HYP],
            kcur: HYP_C,
            q: 0.25,
            locked: false,
            lock_lost_at: -1,
            symbols: 0,
            hxv: HxvDecoder::new(),
            bits: Vec::new(),
            abs_base: 0,
            next_analysis: 2.0,
            period: 0,
            period_z: 0.0,
            sync: Sync::default(),
            origin_mod: -1,
            next_frame: -1,
            hit: CrcHit::default(),
            frames_ok: 0,
            frames_bad: 0,
            frames: VecDeque::new(),
            next_report: 0,
        };
        r.set_offset(0.0);
        r
    }

    pub fn set_offset(&mut self, hz: f64) {
        if !hz.is_finite() {
            return;
        }
        self.offset = hz;
        let w = -std::f64::consts::TAU * hz / self.rate;
        self.mix_rot = Cd::new(w.cos(), w.sin());
        self.mix_ph = Cd::new(1.0, 0.0);
    }

    pub fn sig_sec(&self) -> f64 {
        self.n_in as f64 / self.rate
    }
    pub fn n_levels(&self) -> usize {
        self.nl
    }
    pub fn demod_running(&self) -> bool {
        self.cur_cls.is_some()
    }
    pub fn baud_nom(&self) -> f64 {
        self.baud_nom
    }
    pub fn t_nom(&self) -> f64 {
        self.t_nom
    }
    pub fn r_b(&self) -> f64 {
        self.r_b
    }
    /// The last bits ('0' / '1'), oldest first.
    pub fn bits_tail(&self, n: usize) -> String {
        self.bits[self.bits.len().saturating_sub(n)..]
            .iter()
            .map(|&b| if b != 0 { '1' } else { '0' })
            .collect()
    }

    pub fn reset(&mut self) {
        let (rate, off, forced) = (self.rate, self.offset, self.forced);
        *self = DwRx::new(rate);
        self.forced = forced;
        self.set_offset(off);
    }

    fn clear_bits(&mut self) {
        self.bits.clear();
        self.abs_base = 0;
        self.period = 0;
        self.sync = Sync::default();
        self.origin_mod = -1;
        self.next_frame = -1;
        self.hit = CrcHit::default();
    }

    fn start_demod(&mut self, c: Format) {
        self.cur_cls = Some(c);
        let four = c == Format::Fsk4;
        self.nl = if four { 4 } else { 2 };
        self.baud_nom = BAUD;
        self.sp = if four { SPACING_4FSK } else { SHIFT_2FSK };
        self.t_nom = self.r_b / self.baud_nom;
        self.t_sym = self.t_nom;
        self.fc_used = self.fc;
        for i in 0..self.nl {
            self.lev[i] = self.fc + (i as f64 - 0.5 * (self.nl - 1) as f64) * self.sp;
        }
        self.sym_end = self.n_b as f64 + self.t_sym;
        self.err = [0.25; HYP];
        self.kcur = HYP_C;
        self.q = 0.25;
        self.locked = false;
        self.symbols = 0;
        self.clear_bits();
        self.hxv.reset();
    }

    fn wide(&mut self, z: Complex32) {
        self.n_wide += 1;
        self.fw[self.fw_pos] = z;
        self.fw_pos = (self.fw_pos + 1) % FFT_N;
        self.fw_new += 1;
        if self.fw_new >= HOP {
            self.fw_new = 0;
            self.spectrum();
        }
        if !self.found || self.cls == Format::Tone || self.cur_cls.is_none() {
            return;
        }
        // narrow chain: mix to the signal centre, decimate by 4
        let w = -std::f64::consts::TAU * self.fc_used / self.r_a;
        self.n_ph *= Cd::new(w.cos(), w.sin());
        if self.n_wide & 1023 == 0 {
            let a = self.n_ph.norm();
            self.n_ph = if a > 0.0 && a.is_finite() {
                self.n_ph / a
            } else {
                Cd::new(1.0, 0.0)
            };
        }
        let p = Complex32::new(self.n_ph.re as f32, self.n_ph.im as f32);
        self.f4.push(z * p);
        self.dec4 += 1;
        if self.dec4 < 4 {
            return;
        }
        self.dec4 = 0;
        let o = self.f4.out();
        self.narrow(o);
    }

    fn spectrum(&mut self) {
        for i in 0..FFT_N {
            self.fbuf[i] = self.fw[(self.fw_pos + i) % FFT_N] * self.win[i];
        }
        self.fft.run(&mut self.fbuf);
        let a = if self.psd_init { 0.06 } else { 1.0 };
        for (p, v) in self.psd.iter_mut().zip(&self.fbuf) {
            let e = v.norm_sqr() / FFT_N as f32;
            *p += a * (if e.is_finite() { e } else { 0.0 } - *p);
        }
        self.psd_init = true;
    }

    fn narrow(&mut self, z: Complex32) {
        self.flp.push(z);
        let zf = self.flp.out();
        let p = zf * self.z_prev.conj();
        self.z_prev = zf;
        let mut d =
            (p.im as f64).atan2(p.re as f64) * self.r_b / std::f64::consts::TAU + self.fc_used;
        if !d.is_finite() {
            d = self.fc_used;
        }
        let mask = self.cum.len() - 1;
        let prev = self.cum[self.n_b as usize & mask];
        self.cum[(self.n_b + 1) as usize & mask] = prev + d;
        self.n_b += 1;
        while (self.n_b as f64) >= self.sym_end + 0.5 * self.t_sym + 1.0 {
            self.symbol();
        }
    }

    fn nearest(&self, m: f64) -> (usize, f64) {
        let mut bi = 0;
        let mut bd = f64::INFINITY;
        for i in 0..self.nl {
            let d = (m - self.lev[i]).abs();
            if d < bd {
                bd = d;
                bi = i;
            }
        }
        (bi, bd)
    }

    fn symbol(&mut self) {
        let mask = self.cum.len() - 1;
        let step = self.t_sym / 16.0;
        let mut m = [0f64; HYP];
        for k in 0..HYP {
            let e = self.sym_end + (k as f64 - HYP_C as f64) * step;
            let b = e.round() as i64;
            let a = (e - self.t_sym).round() as i64;
            m[k] = if b > a && a >= 0 {
                (self.cum[b as usize & mask] - self.cum[a as usize & mask]) / (b - a) as f64
            } else {
                self.fc_used
            };
            let (_, dist) = self.nearest(m[k]);
            self.err[k] += 0.05 * (dist * dist / (self.sp * self.sp) - self.err[k]);
        }
        let mut kb = self.kcur;
        for k in 0..HYP {
            if self.err[k] < 0.85 * self.err[kb] {
                kb = k;
            }
        }
        self.kcur = kb;
        let (idx, dist) = self.nearest(m[kb]);
        let dn = dist * dist / (self.sp * self.sp);
        self.q += 0.03 * (dn.min(4.0) - self.q);
        if dist < 0.5 * self.sp {
            self.lev[idx] += 0.04 * (m[kb] - self.lev[idx]);
        }
        // the tones may not collapse or run away from the nominal spacing
        let nl = self.nl;
        let s0 = if nl == 4 { SPACING_4FSK } else { SHIFT_2FSK };
        let spm = (self.lev[nl - 1] - self.lev[0]) / (nl - 1) as f64;
        if !(0.6 * s0..=1.5 * s0).contains(&spm) {
            let c0 = 0.5 * (self.lev[0] + self.lev[nl - 1]);
            for i in 0..nl {
                self.lev[i] = c0 + (i as f64 - 0.5 * (nl - 1) as f64) * s0;
            }
        }
        self.sp = (self.lev[nl - 1] - self.lev[0]) / (nl - 1) as f64;
        self.symbols += 1;
        let ctr = 0.5 * (self.lev[0] + self.lev[nl - 1]);
        // clock loop
        let es = (kb as f64 - HYP_C as f64) * step;
        self.sym_end += self.t_sym + 0.02 * es;
        self.t_sym = (self.t_sym + 0.0003 * es).clamp(self.t_nom * 0.98, self.t_nom * 1.02);
        let sh = kb as i64 - HYP_C as i64;
        if sh.abs() >= 4 {
            // far from the middle: move the grid
            self.sym_end += sh as f64 * step;
            let e = self.err;
            for k in 0..HYP {
                self.err[k] = e[(k as i64 + sh).clamp(0, HYP as i64 - 1) as usize];
            }
            self.kcur = HYP_C;
        }
        // lock state
        let r = self.q.sqrt();
        if !self.locked && r < 0.28 && self.symbols > 48 {
            self.locked = true;
        } else if self.locked && r > 0.45 {
            self.locked = false;
        }
        if nl == 2 {
            self.hxv.push_bit(idx as u8); // the parity code of the vectors tells good bits from bad: every symbol goes in
        }
        if self.locked {
            self.lock_lost_at = -1;
            if nl == 2 {
                self.bits.push(idx as u8);
            } else {
                self.bits.push((idx >> 1) as u8);
                self.bits.push((idx & 1) as u8);
            }
            if self.bits.len() > BITS_KEEP {
                let cut = self.bits.len() - BITS_KEEP + 4096;
                self.bits.drain(..cut);
                self.abs_base += cut as i64;
            }
            self.fc_used += 0.002 * (ctr - self.fc_used);
        } else if self.lock_lost_at < 0 {
            self.lock_lost_at = self.n_b;
        } else if (self.n_b - self.lock_lost_at) as f64 > 3.0 * self.r_b && !self.bits.is_empty() {
            // lost for good: the old bits do not continue
            self.abs_base += self.bits.len() as i64;
            self.bits.clear();
            self.period = 0;
            self.sync = Sync::default();
            self.origin_mod = -1;
            self.next_frame = -1;
            self.hit = CrcHit::default();
        }
    }

    fn detect(&mut self) {
        if !self.psd_init {
            self.found = false;
            return;
        }
        let n = FFT_N;
        let mut tmp = self.psd.clone();
        tmp.select_nth_unstable_by(n / 2, f32::total_cmp);
        let floor = (tmp[n / 2] as f64).max(1e-20);
        let bin = self.r_a / n as f64;
        let fq = |k: usize| if k < n / 2 { k as f64 } else { k as f64 - n as f64 } * bin;
        let sm: Vec<f32> = (0..n)
            .map(|k| (self.psd[(k + n - 1) % n] + self.psd[k] + self.psd[(k + 1) % n]) / 3.0)
            .collect();
        let mut kp = 0;
        let mut best = 0f32;
        for k in 0..n {
            if fq(k).abs() < 0.82 * 0.5 * self.r_a && sm[k] > best {
                best = sm[k];
                kp = k;
            }
        }
        let pk = 10.0 * (best as f64 / floor).max(1e-30).log10();
        self.peak_db = pk;
        // the cluster: down to twice the floor, bridging gaps of up to 4 bins (the tones of one signal)
        let thr = 2.0 * floor;
        let (mut lo, mut hi) = (0i64, 0i64);
        for dir in [-1i64, 1] {
            let mut k = kp as i64;
            let (mut gap, mut edge) = (0, 0i64);
            for s in 0..400 {
                k = (k + dir).rem_euclid(n as i64);
                if sm[k as usize] as f64 > thr {
                    edge = s + 1;
                    gap = 0;
                } else {
                    gap += 1;
                    if gap > 4 {
                        break;
                    }
                }
            }
            if dir < 0 {
                lo = -edge;
            } else {
                hi = edge;
            }
        }
        let mut tot = 0.0;
        let mut wf = 0.0;
        let mut w = Vec::new();
        for o in lo..=hi {
            let k = (kp as i64 + o).rem_euclid(n as i64) as usize;
            let e = (self.psd[k] as f64 - floor).max(0.0);
            w.push(e);
            tot += e;
            wf += e * (o as f64 * bin);
        }
        let (mut c5, mut c95, mut acc) = (0.0, 0.0, 0.0);
        for (i, e) in w.iter().enumerate() {
            let prev = acc;
            acc += e;
            let fpos = (lo + i as i64) as f64 * bin;
            if prev < 0.05 * tot && acc >= 0.05 * tot {
                c5 = fpos;
            }
            if prev < 0.95 * tot && acc >= 0.95 * tot {
                c95 = fpos;
            }
        }
        let ok = pk >= 8.0 && tot > 0.0;
        if ok {
            self.present = (self.present + 1).min(100);
            self.absent = 0;
        } else {
            self.absent = (self.absent + 1).min(100);
            self.present = 0;
        }
        if !self.found && self.present >= 3 {
            self.found = true;
        }
        if self.found && self.absent >= 12 {
            self.found = false;
        }
        if !ok {
            if !self.found {
                self.snr100 = 0.0;
            }
            return;
        }
        self.bw90 = (c95 - c5).max(bin);
        let cen = fq(kp) + wf / tot;
        self.snr100 = 10.0 * (tot / (floor * 100.0 / bin)).max(1e-6).log10();
        // measured: the sigidwiki 2FSK recording 161 Hz, 4FSK 248 Hz at 90 % of the power; the synthetic ones about 85 and 280
        let mut c = if self.bw90 < 35.0 {
            Format::Tone
        } else if self.bw90 < 205.0 {
            Format::Fsk2
        } else {
            Format::Fsk4
        };
        if let Some(f) = self.forced {
            c = f;
        }
        self.fc = cen;
        if !self.found {
            self.cls = c;
            return;
        }
        self.cls = c;
        if self.cls == Format::Tone {
            self.cur_cls = None;
            self.locked = false;
            return;
        }
        if self.cur_cls != Some(self.cls) {
            self.start_demod(self.cls);
        }
        if !self.locked && (self.fc_used - self.fc).abs() > 3.0 {
            self.fc_used += 0.3 * (self.fc - self.fc_used); // before the lock, follow the spectrum
        }
    }

    fn cut_frames(win: &[u8], win_abs: i64, org: i64, l: usize, max: usize) -> Vec<Vec<u8>> {
        let li = l as i64;
        let first = win_abs + (org - win_abs).rem_euclid(li);
        let mut v = Vec::new();
        let mut s = first;
        while s + li <= win_abs + win.len() as i64 {
            let a = (s - win_abs) as usize;
            v.push(win[a..a + l].to_vec());
            s += li;
        }
        if v.len() > max {
            v.drain(..v.len() - max);
        }
        v
    }

    fn analyse(&mut self, ev: &mut Events) {
        if self.nl == 2 {
            return; // 2FSK: the HXV decoder knows the format
        }
        let n = self.bits.len();
        if n < 1500 || !self.locked {
            return;
        }
        let w = n.min(WIN_BITS);
        let win: Vec<u8> = self.bits[n - w..].to_vec();
        let win_abs = self.abs_base + (n - w) as i64;
        let p = frames::find_period(&win, 32, 2048);
        if p.lag == 0 || p.z < 9.0 {
            return;
        }
        if p.lag != self.period {
            self.period = p.lag;
            self.sync = Sync::default();
            self.origin_mod = -1;
            self.next_frame = -1;
            self.hit = CrcHit::default();
        }
        self.period_z = p.z;
        let period = self.period as i64;
        let s = frames::find_sync(&win, self.period);
        if !s.found {
            return;
        }
        let org = (win_abs + s.start as i64).rem_euclid(period);
        let slen = s.len;
        self.sync = s;
        if org != self.origin_mod {
            self.origin_mod = org;
            self.next_frame = -1;
            self.hit = CrcHit::default();
        }
        let fr = Self::cut_frames(&win, win_abs, org, self.period, 14);
        let mut h = frames::best_crc(&fr, slen);
        if h.spec.is_none() && self.hit.spec.is_some() {
            let ok = fr
                .iter()
                .filter(|f| frames::frame_crc_ok(f, &self.hit))
                .count();
            if ok >= 3 && ok * 2 >= fr.len() {
                h = self.hit.clone();
                h.pass = ok;
                h.total = fr.len();
            }
        }
        self.hit = h;
        // the frames that completed
        let end_abs = self.abs_base + n as i64;
        if self.next_frame < 0 {
            let base = win_abs.max(end_abs - 6 * period);
            self.next_frame = base + (org - base).rem_euclid(period);
        }
        while self.next_frame < self.abs_base {
            self.next_frame += period;
        }
        while self.next_frame + period <= end_abs {
            let o = (self.next_frame - self.abs_base) as usize;
            let f = &self.bits[o..o + self.period];
            let have = self.hit.spec.is_some();
            let d = DwFrame {
                hex: frames::bits_to_hex(f, have && self.hit.lsb_first, have && self.hit.inverted),
                crc_ok: have && frames::frame_crc_ok(f, &self.hit),
            };
            if have {
                if d.crc_ok {
                    self.frames_ok += 1;
                } else {
                    self.frames_bad += 1;
                }
            }
            ev.frames.push(d.clone());
            self.frames.push_front(d);
            self.frames.truncate(FRAMES_MAX);
            self.next_frame += period;
        }
    }

    fn report(&mut self, ev: &mut Events) {
        self.detect();
        if self.sig_sec() >= self.next_analysis {
            self.next_analysis = self.sig_sec() + 1.5;
            self.analyse(ev);
        }
        self.level_db = if self.n_power > 0 {
            (10.0 * (self.power / self.n_power as f64 + 1e-20).log10()) as f32
        } else {
            -200.0
        };
        self.power = 0.0;
        self.n_power = 0;
    }

    pub fn process(&mut self, x: &[Complex32], ev: &mut Events) {
        for &s in x {
            let s = clean(s);
            self.mix_ph *= self.mix_rot;
            self.mix_n = self.mix_n.wrapping_add(1);
            if self.mix_n & 4095 == 0 {
                let a = self.mix_ph.norm();
                self.mix_ph = if a > 0.0 && a.is_finite() {
                    self.mix_ph / a
                } else {
                    Cd::new(1.0, 0.0)
                };
            }
            let y = Cd::new(s.re as f64, s.im as f64) * self.mix_ph;
            self.power += (s.re as f64).powi(2) + (s.im as f64).powi(2);
            self.n_power += 1;
            self.acc1 += y;
            self.c1 += 1;
            if self.c1 >= self.d_a1 {
                self.c1 = 0;
                self.acc2 += self.acc1 / self.d_a1 as f64;
                self.acc1 = Cd::default();
                self.c2 += 1;
                if self.c2 >= self.d_a2 {
                    self.c2 = 0;
                    let o = self.acc2 / self.d_a2 as f64;
                    self.acc2 = Cd::default();
                    self.wide(Complex32::new(o.re as f32, o.im as f32));
                }
            }
            self.n_in += 1;
            if self.n_in >= self.next_report {
                self.next_report = self.n_in + (0.25 * self.rate) as u64;
                self.report(ev);
            }
        }
        ev.blocks.extend(self.hxv.take_done());
    }
}
