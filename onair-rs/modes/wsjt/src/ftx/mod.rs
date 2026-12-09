// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! FT8 / FT4 / FT2 / WSPR slot decoder. Port of `SlotDecoder` of core/src/hfdig/hfdig_ftx.cpp.
//!
//! Pipeline of one slot: the 12 kHz audio resampled to a rate where a symbol is a power of two samples (FT8 6400 Hz,
//! FT4 / FT2 10667 Hz, WSPR 12000 Hz) -> a spectrogram (one symbol per frame, frames every quarter symbol, bins of half the
//! tone spacing) -> the sync score of every time / frequency (Costas arrays, WSPR's sync vector) -> the best candidates ->
//! each cut out of one large FFT of the slot into a narrow complex baseband -> a fine fit of time and frequency on the sync
//! symbols -> per-symbol tone amplitudes -> soft bits -> LDPC / CRC (FT) or Fano (WSPR) -> the message; each decoded signal is
//! rebuilt and subtracted, and the search runs again. FT8 / FT4 / FT2 then run a deep stage on what is left: coherent
//! two- to four-symbol metrics, ordered-statistics decoding and the a-priori "CQ" hypothesis.

use crate::common::{DecState, FtxDecode, Slot};
use crate::dsp::{self, log_i0};
use crate::ldpc::{self, N as LN};
use crate::msg77::{pack77, unpack77};
use crate::tables::{FT4_COSTAS, FT4_GRAY, FT4_RVEC, FT8_COSTAS, FT8_GRAY, WSPR_SYNC};
use crate::wave::{Mode, Wave, spec};
use crate::wsprmsg;
use num_complex::Complex64 as Cd;
use onair_core::Complex32;
use std::collections::HashSet;
use std::f64::consts::PI;

const SYNC_MIN: f32 = 1.45;
const WSPR_FANO_LIMIT: u64 = 20_000 * 81;
const NUDGES: usize = 5;
const NUDGE_STEP: f64 = 1.0 / 48.0;
const OSD_PAIRS: usize = 40;
const OSD_MIN_SCORE: f32 = 2.5;

struct Layout {
    nsps: usize,
    ndown: usize,
    nt: usize,
    nsym: usize,
    bits: usize,
    rate: f64,
    sp: f64,
    /// (transmission symbol, tone)
    sync: Vec<(usize, usize)>,
    /// Transmission symbols carrying data, in order.
    data: Vec<usize>,
    /// Transmission symbol of tone index 0.
    tone_off: usize,
    max_cand: usize,
    passes: usize,
}

fn layout(mode: Mode) -> Layout {
    let s = spec(mode);
    let mut l = Layout {
        nsps: 0,
        ndown: 0,
        nt: s.tones,
        nsym: s.nn,
        bits: 0,
        rate: 0.0,
        sp: s.spacing,
        sync: Vec::new(),
        data: Vec::new(),
        tone_off: 0,
        max_cand: 100,
        passes: 2,
    };
    match mode {
        Mode::Ft8 => {
            l.rate = 6400.0;
            l.nsps = 1024;
            l.ndown = 32;
            l.bits = 3;
            l.max_cand = 150;
            l.passes = 3;
            for g in [0, 36, 72] {
                for k in 0..7 {
                    l.sync.push((g + k, FT8_COSTAS[k] as usize));
                }
            }
            l.data.extend(7..36);
            l.data.extend(43..72);
        }
        Mode::Ft4 | Mode::Ft2 => {
            l.rate = 12000.0 * 8.0 / 9.0;
            let ft4 = mode == Mode::Ft4;
            l.nsps = if ft4 { 512 } else { 256 };
            l.ndown = if ft4 { 32 } else { 16 };
            l.bits = 2;
            l.tone_off = 1;
            l.max_cand = if ft4 { 100 } else { 60 };
            for (a, g) in [0, 33, 66, 99].into_iter().enumerate() {
                for k in 0..4 {
                    l.sync.push((g + k + 1, FT4_COSTAS[a * 4 + k] as usize));
                }
            }
            l.data.extend((4..33).map(|k| k + 1));
            l.data.extend((37..66).map(|k| k + 1));
            l.data.extend((70..99).map(|k| k + 1));
        }
        _ => {
            l.rate = 12000.0;
            l.nsps = 8192;
            l.ndown = 256;
            l.bits = 1;
            l.max_cand = 40;
            for k in 0..162 {
                l.sync.push((k, WSPR_SYNC[k] as usize));
                l.data.push(k);
            }
        }
    }
    l
}

#[derive(Clone, Copy)]
struct Cand {
    frame: usize,
    bin: i64,
    score: f32,
}

#[derive(Default)]
struct Fit {
    y: Vec<Complex32>,
    kc: i64,
    best_t: i64,
    base: f64,
    dfr: f64,
    tfrac: f64,
}

struct Found {
    d: FtxDecode,
    tones: Vec<u8>,
    f0: f64,
    start: f64,
    raw: [u8; 7],
}

struct Dec<'a> {
    s: &'a Slot,
    st: &'a mut DecState,
    l: Layout,
    x: Vec<f32>,
    x0: f64,
    big: Vec<Complex32>,
    n_big: usize,
    df: f64,
    bin_hz: f64,
    b_lo: i64,
    nb: usize,
    nf: usize,
    p: Vec<f32>,
    a: [Vec<f32>; 2],
    zc: Vec<Cd>,
    fit: Fit,
    deep: bool,
    nudge: f64,
}

/// Decodes one slot of FT8, FT4, FT2 or WSPR.
pub fn decode(s: &Slot, st: &mut DecState) -> Vec<FtxDecode> {
    let l = layout(s.mode);
    let x = dsp::resample(&s.x, crate::common::AUDIO_RATE, l.rate);
    if x.len() < 2 * l.nsps {
        return Vec::new();
    }
    let mut d = Dec {
        s,
        st,
        l,
        x,
        x0: s.x0,
        big: Vec::new(),
        n_big: 0,
        df: 0.0,
        bin_hz: 0.0,
        b_lo: 0,
        nb: 0,
        nf: 0,
        p: Vec::new(),
        a: [Vec::new(), Vec::new()],
        zc: Vec::new(),
        fit: Fit::default(),
        deep: false,
        nudge: 0.0,
    };
    d.run()
}

impl Dec<'_> {
    fn deep_on(&self) -> bool {
        self.s.mode != Mode::Wspr
    }

    fn run(&mut self) -> Vec<FtxDecode> {
        let mut out: Vec<FtxDecode> = Vec::new();
        let mut raw: Vec<[u8; 7]> = Vec::new();
        let mut seen: HashSet<String> = HashSet::new();
        let sym_sec = spec(self.s.mode).sym_sec;
        let stages = if self.deep_on() { 2 } else { 1 };
        for stage in 0..stages {
            self.deep = stage == 1;
            for pass in 0..self.l.passes {
                self.big_fft();
                self.spectrogram();
                self.tone_sums();
                let mut found = 0;
                for mir in 0..if self.s.mirrored && self.s.mode != Mode::Wspr {
                    2
                } else {
                    1
                } {
                    let mir = mir == 1;
                    let cands = self.candidates(mir);
                    for c in cands {
                        if self.deep && self.near_decoded(&c, mir, &out) {
                            continue;
                        }
                        let tries = if self.deep && self.l.nt == 4 {
                            NUDGES
                        } else {
                            1
                        };
                        let mut got = None;
                        for k in 0..tries {
                            self.nudge = if k == 0 {
                                0.0
                            } else {
                                (k.div_ceil(2)) as f64
                                    * NUDGE_STEP
                                    * if k % 2 == 1 { 1.0 } else { -1.0 }
                            };
                            got = self.try_candidate(&c, mir);
                            if got.is_some() {
                                break;
                            }
                        }
                        self.nudge = 0.0;
                        let Some(f) = got else { continue };
                        let same = seen.contains(&f.d.msg)
                            || out.iter().any(|o| {
                                o.mirrored == f.d.mirrored
                                    && f64::from((o.hz - f.d.hz).abs()) < 1.5 * self.l.sp
                                    && f64::from((o.dt - f.d.dt).abs()) < 2.0 * sym_sec
                            });
                        self.subtract(&f.tones, f.f0, f.start, mir);
                        if same {
                            continue;
                        }
                        seen.insert(f.d.msg.clone());
                        let mut d = f.d;
                        d.pass = (pass + stage * self.l.passes) as u32;
                        out.push(d);
                        raw.push(f.raw);
                        found += 1;
                    }
                }
                if found == 0 && (stage == 0 || pass > 0) {
                    break;
                }
            }
        }
        // hashed calls heard later in the slot
        if self.s.mode == Mode::Wspr {
            for (d, r) in out.iter_mut().zip(&raw) {
                if d.msg.starts_with("<...>")
                    && let Some((m, _)) = wsprmsg::unpack(r, &mut self.st.wspr_hash)
                {
                    let (c, g) = wsprmsg::call_grid(&m);
                    d.msg = m;
                    d.call = c;
                    d.grid = g;
                }
            }
        }
        out
    }

    fn near_decoded(&self, c: &Cand, mir: bool, out: &[FtxDecode]) -> bool {
        let sp = spec(self.s.mode);
        let hz = c.bin as f64 * self.bin_hz;
        let dt = self.x0 + (c.frame * (self.l.nsps / 4)) as f64 / self.l.rate - sp.t0;
        out.iter().any(|o| {
            o.mirrored == mir
                && (f64::from(o.hz) - hz).abs() < 0.75 * self.l.sp
                && (f64::from(o.dt) - dt).abs() < 1.5 * sp.sym_sec
        })
    }

    fn big_fft(&mut self) {
        let n = self.x.len().next_power_of_two();
        self.n_big = n;
        self.big.clear();
        self.big
            .extend(self.x.iter().map(|&v| Complex32::new(v, 0.0)));
        self.big.resize(n, Complex32::default());
        dsp::fft(&mut self.big);
        self.df = self.l.rate / n as f64;
    }

    fn spectrogram(&mut self) {
        let nfft = 2 * self.l.nsps;
        let hop = self.l.nsps / 4;
        self.bin_hz = self.l.rate / nfft as f64;
        self.b_lo = (150.0 / self.bin_hz).floor() as i64;
        let b_hi = ((3000.0 + self.l.nt as f64 * self.l.sp) / self.bin_hz).ceil() as i64;
        let sg = dsp::spectrogram(&self.x, nfft, hop, self.b_lo, b_hi + 1, false);
        self.nb = sg.n_bins;
        self.nf = sg.frames;
        self.p = sg.p;
    }

    fn tone_sums(&mut self) {
        for m in 0..2 {
            self.a[m] = vec![0.0; self.nf * self.nb];
            if self.s.mode == Mode::Wspr {
                continue;
            }
            let st: i64 = if m == 1 { -2 } else { 2 };
            for f in 0..self.nf {
                let row = &self.p[f * self.nb..(f + 1) * self.nb];
                for b in 0..self.nb {
                    let mut a = 0.0;
                    for t in 0..self.l.nt as i64 {
                        let bb = b as i64 + st * t;
                        if bb >= 0 && (bb as usize) < self.nb {
                            a += row[bb as usize];
                        }
                    }
                    self.a[m][f * self.nb + b] = a;
                }
            }
        }
    }

    fn pw(&self, fr: usize, b: i64) -> f32 {
        if fr >= self.nf || b < 0 || b as usize >= self.nb {
            0.0
        } else {
            self.p[fr * self.nb + b as usize]
        }
    }

    /// Sync score of a transmission starting at frame fr with tone 0 at (relative) bin b.
    fn score(&self, fr: usize, b: i64, mir: bool) -> f32 {
        let s: i64 = if mir { -2 } else { 2 };
        if self.s.mode == Mode::Wspr {
            let (mut good, mut all) = (0f64, 0f64);
            for &(k, t) in &self.l.sync {
                let f = fr + 4 * k;
                if f >= self.nf {
                    break;
                }
                let p0 = f64::from(self.pw(f, b));
                let p1 = f64::from(self.pw(f, b + s));
                let p2 = f64::from(self.pw(f, b + 2 * s));
                let p3 = f64::from(self.pw(f, b + 3 * s));
                let (on, off) = if t != 0 {
                    (p1 + p3, p0 + p2)
                } else {
                    (p0 + p2, p1 + p3)
                };
                good += on - off;
                all += on + off;
            }
            return if all > 0.0 { (good / all) as f32 } else { 0.0 };
        }
        let a = &self.a[usize::from(mir)];
        let (mut syn, mut all, mut n) = (0f64, 0f64, 0usize);
        // the power of each Costas group: a start where only some groups fall on the signal (the others on silence or a
        // weak noise floor) is a partial match, however clean (fix: strong FT4 signals were found seconds off and lost)
        let groups = if self.l.nt == 8 { 3 } else { 4 };
        let per = (self.l.sync.len() / groups).max(1);
        let mut g_all = [0f64; 4];
        for (i, &(k, t)) in self.l.sync.iter().enumerate() {
            let f = fr + 4 * k;
            if f >= self.nf {
                continue;
            }
            let v = if b < 0 || b as usize >= self.nb {
                0.0
            } else {
                f64::from(a[f * self.nb + b as usize])
            };
            all += v;
            g_all[(i / per).min(3)] += v;
            syn += f64::from(self.pw(f, b + s * t as i64));
            n += 1;
        }
        if n < self.l.sync.len() / 2 || all <= syn {
            return 0.0;
        }
        let g_max = g_all[..groups].iter().fold(0f64, |m, &v| m.max(v));
        let present = g_all[..groups]
            .iter()
            .filter(|&&v| v >= 0.25 * g_max)
            .count() as f64
            / groups as f64;
        (syn / ((all - syn) / (self.l.nt - 1) as f64) * present * present) as f32
    }

    fn candidates(&self, mir: bool) -> Vec<Cand> {
        let hop = (self.l.nsps / 4) as f64;
        let sp = spec(self.s.mode);
        let t_nom = sp.t0 - self.x0;
        if self.nf == 0 {
            return Vec::new();
        }
        let f0 = ((t_nom + self.s.dt_min) * self.l.rate / hop)
            .floor()
            .max(0.0) as i64;
        let f1 =
            (((t_nom + self.s.dt_max) * self.l.rate / hop).ceil() as i64).min(self.nf as i64 - 1);
        let width = (self.l.nt - 1) as f64 * self.l.sp;
        let low_hz = if mir {
            self.s.f_lo + width
        } else {
            self.s.f_lo
        };
        let high_hz = self.s.f_hi;
        let b0 = ((low_hz / self.bin_hz).ceil() as i64 - self.b_lo).max(0);
        let b1 = ((high_hz / self.bin_hz).floor() as i64 - self.b_lo).min(self.nb as i64 - 1);
        if f1 < f0 || b1 < b0 {
            return Vec::new();
        }
        let nbs = (b1 - b0 + 1) as usize;
        let mut best = vec![0f32; nbs];
        let mut best_f = vec![f0 as usize; nbs];
        for b in b0..=b1 {
            for f in f0..=f1 {
                let s = self.score(f as usize, b, mir);
                if s > best[(b - b0) as usize] {
                    best[(b - b0) as usize] = s;
                    best_f[(b - b0) as usize] = f as usize;
                }
            }
        }
        let mut srt = best.clone();
        let h = srt.len() / 2;
        srt.select_nth_unstable_by(h, |a, b| a.total_cmp(b));
        let med = srt[h];
        let thr = if self.s.mode == Mode::Wspr {
            (med + 0.08).max(0.12)
        } else {
            (med * 1.15).max(SYNC_MIN)
        };
        // greedy suppression, strongest first: a bin within a tone of a stronger candidate at about the same start is the
        // same signal. (Fix: the plain +-2 bin peak test let a side lobe at another start hide the real signal next to
        // it, a chain of suppressions that lost about one FT4 decode in twenty at -10 dB.)
        let mut order: Vec<i64> = (b0..=b1)
            .filter(|&b| best[(b - b0) as usize].is_finite() && best[(b - b0) as usize] >= thr)
            .collect();
        order.sort_by(|&x, &y| {
            best[(y - b0) as usize]
                .total_cmp(&best[(x - b0) as usize])
                .then(x.cmp(&y))
        });
        let mut c: Vec<Cand> = Vec::new();
        for b in order {
            if c.len() >= self.l.max_cand {
                break;
            }
            let fr = best_f[(b - b0) as usize];
            let near = c.iter().any(|k| {
                (k.bin - self.b_lo - b).abs() <= 2 && (k.frame as i64 - fr as i64).abs() <= 6
            });
            if !near {
                c.push(Cand {
                    frame: fr,
                    bin: b + self.b_lo,
                    score: best[(b - b0) as usize],
                });
            }
        }
        c.sort_by(|a, b| b.score.total_cmp(&a.score));
        c.truncate(self.l.max_cand);
        c
    }

    /// The complex baseband around tone 0 at f0 (mirrored: conjugated, so that the tones go up), at rate / ndown.
    fn baseband(&self, f0: f64, mir: bool) -> (Vec<Complex32>, i64) {
        let s = if mir { -1.0 } else { 1.0 };
        let fc = f0 + s * (self.l.nt - 1) as f64 * 0.5 * self.l.sp;
        let kc = (fc / self.df).round() as i64;
        let n2 = self.n_big / self.l.ndown;
        let mut y = vec![Complex32::default(); n2];
        let w1 = (self.l.nt as f64 * 0.5 + 1.0) * self.l.sp;
        let w2 = w1 + 1.5 * self.l.sp;
        let h = n2 as i64 / 2;
        for j in -h..h {
            let k = kc + j;
            if k < 0 || k >= self.n_big as i64 / 2 {
                continue;
            }
            let f = (j as f64 * self.df).abs();
            if f >= w2 {
                continue;
            }
            let tap = if f <= w1 {
                1.0
            } else {
                0.5 * (1.0 + (PI * (f - w1) / (w2 - w1)).cos())
            };
            y[((j + n2 as i64) % n2 as i64) as usize] = self.big[k as usize] * tap as f32;
        }
        dsp::ifft(&mut y);
        let g = 1.0 / self.n_big as f32;
        for v in &mut y {
            *v = if mir { v.conj() } else { *v } * g;
        }
        (y, kc)
    }

    fn symbol(&self, y: &[Complex32], i: i64, w: &[Cd], nspsb: usize, z: &mut [Cd; 8]) {
        z.fill(Cd::new(0.0, 0.0));
        for n in 0..nspsb {
            let k = i + n as i64;
            if k < 0 || k as usize >= y.len() {
                continue;
            }
            let v = Cd::new(f64::from(y[k as usize].re), f64::from(y[k as usize].im));
            for c in 0..self.l.nt {
                z[c] += v * w[c * nspsb + n];
            }
        }
    }

    fn twiddles(&self, base: f64, dfr: f64, nspsb: usize, fsb: f64) -> Vec<Cd> {
        let mut w = Vec::with_capacity(self.l.nt * nspsb);
        for c in 0..self.l.nt {
            for n in 0..nspsb {
                let ph = -2.0 * PI * (c as f64 * self.l.sp + base + dfr) * n as f64 / fsb;
                w.push(Cd::new(ph.cos(), ph.sin()));
            }
        }
        w
    }

    fn sync_metric(&self, y: &[Complex32], tt: i64, w: &[Cd], nspsb: usize) -> f64 {
        let mut z = [Cd::new(0.0, 0.0); 8];
        let mut m = 0.0;
        for &(k, t) in &self.l.sync {
            self.symbol(y, tt + (k * nspsb) as i64, w, nspsb, &mut z);
            if self.s.mode == Mode::Wspr {
                m += z[t].norm_sqr() + z[t + 2].norm_sqr()
                    - z[1 - t].norm_sqr()
                    - z[3 - t].norm_sqr();
            } else {
                m += z[t].norm_sqr();
            }
        }
        m
    }

    /// LLRs from groups of n neighbouring data symbols added coherently (WSJT-X's nsym 2 / 3 metrics).
    fn coherent_llr(&self, n: usize) -> [f32; LN] {
        let gray: &[u8] = if self.l.nt == 8 { &FT8_GRAY } else { &FT4_GRAY };
        let nd = self.l.data.len();
        let mut out = [0f32; LN];
        let mut bi = 0;
        let (mut sum, mut sum2) = (0f64, 0f64);
        let mut i = 0;
        while i < nd {
            let mut g = 1;
            while g < n && i + g < nd && self.l.data[i + g] == self.l.data[i + g - 1] + 1 {
                g += 1;
            }
            let nbits = g * self.l.bits;
            let combos = 1usize << nbits;
            let mut m1 = [-1e300f64; 12];
            let mut m0 = [-1e300f64; 12];
            for cmb in 0..combos {
                let mut acc = Cd::new(0.0, 0.0);
                for q in 0..g {
                    let v = (cmb >> ((g - 1 - q) * self.l.bits)) & (self.l.nt - 1);
                    acc += self.zc[self.l.data[i + q] * self.l.nt + gray[v] as usize];
                }
                let m = acc.norm();
                for b in 0..nbits {
                    let r = if (cmb >> (nbits - 1 - b)) & 1 != 0 {
                        &mut m1[b]
                    } else {
                        &mut m0[b]
                    };
                    if m > *r {
                        *r = m;
                    }
                }
            }
            for b in 0..nbits {
                let l = m1[b] - m0[b];
                if bi < LN {
                    out[bi] = l as f32;
                    bi += 1;
                }
                sum += l;
                sum2 += l * l;
            }
            i += g;
        }
        let bi_f = bi.max(1) as f64;
        let mean = sum / bi_f;
        let sd = (sum2 / bi_f - mean * mean).max(1e-30).sqrt();
        for v in out.iter_mut().take(bi) {
            *v = (2.83 * f64::from(*v) / sd).clamp(-25.0, 25.0) as f32;
        }
        out
    }

    fn xor_rvec(&self, cw: &[u8]) -> [u8; 77] {
        let mut b = [0u8; 77];
        for i in 0..77 {
            b[i] = cw[i]
                ^ if self.s.mode == Mode::Ft8 {
                    0
                } else {
                    FT4_RVEC[i]
                };
        }
        b
    }

    /// A codeword found by OSD or with a-priori bits: only the plain QSO message types with no unknown hashed call.
    fn plausible(&self, cw: &[u8], cq: bool) -> bool {
        let b = self.xor_rvec(cw);
        let i3 = (b[74] << 2) | (b[75] << 1) | b[76];
        if !(i3 == 1 || i3 == 2 || i3 == 4) {
            return false;
        }
        let m = crate::msg77::unpack77_with(&b, Some(&self.st.hash)).0;
        !m.is_empty() && !m.contains("<...>") && (!cq || m.starts_with("CQ "))
    }

    /// What a noise word decoded with the CQ bits assumed looks like, and a calling station never sends.
    fn cq_shape_ok(&self, cw: &[u8]) -> bool {
        let b = self.xor_rvec(cw);
        if b[57] != 0 || b[58] != 0 {
            return false;
        }
        let g15 = b[59..74].iter().fold(0u32, |a, &v| (a << 1) | u32::from(v));
        if g15 >= 32400 {
            return false;
        }
        let m = unpack77(&b, None);
        if m.len() < 4 {
            return false;
        }
        let call = m[3..].split(' ').next().unwrap_or("");
        !call.is_empty() && !call.starts_with(['0', '1', 'Q']) && !call.contains('/')
    }

    fn try_candidate(&mut self, c: &Cand, mir: bool) -> Option<Found> {
        let s = if mir { -1.0 } else { 1.0 };
        let f0 = c.bin as f64 * self.bin_hz;
        let nspsb = self.l.nsps / self.l.ndown;
        let fsb = self.l.rate / self.l.ndown as f64;
        if self.nudge == 0.0 {
            let (y, kc) = self.baseband(f0, mir);
            let base = s * (f0 - kc as f64 * self.df);
            let tc = (c.frame * (self.l.nsps / 4) / self.l.ndown) as i64;
            const NFQ: usize = 9;
            let mut wq: Vec<Option<Vec<Cd>>> = vec![None; NFQ];
            let mut get_w = |this: &Self, q: usize| -> Vec<Cd> {
                if wq[q].is_none() {
                    wq[q] = Some(this.twiddles(
                        base,
                        (q as f64 - (NFQ / 2) as f64) * this.l.sp / 16.0,
                        nspsb,
                        fsb,
                    ));
                }
                wq[q].clone().unwrap_or_default()
            };
            let mut best_m = -1e300;
            let (mut best_t, mut best_f) = (tc, NFQ / 2);
            let wmid = get_w(self, NFQ / 2);
            // the spectrogram window is two symbols long, so the coarse start can be a whole symbol off: search +-1 symbol
            // (fix: half a symbol lost about one FT4 decode in ten at -10 dB)
            let h = nspsb as i64;
            for dt in -h..=h {
                let m = self.sync_metric(&y, tc + dt, &wmid, nspsb);
                if m > best_m {
                    best_m = m;
                    best_t = tc + dt;
                }
            }
            for q in 0..NFQ {
                if q == NFQ / 2 {
                    continue;
                }
                let w = get_w(self, q);
                let m = self.sync_metric(&y, best_t, &w, nspsb);
                if m > best_m {
                    best_m = m;
                    best_f = q;
                }
            }
            if best_f != NFQ / 2 {
                let t0 = best_t;
                let w = get_w(self, best_f);
                for dt in -3..=3 {
                    if dt == 0 {
                        continue;
                    }
                    let m = self.sync_metric(&y, t0 + dt, &w, nspsb);
                    if m > best_m {
                        best_m = m;
                        best_t = t0 + dt;
                    }
                }
            }
            let mut dfr = (best_f as f64 - (NFQ / 2) as f64) * self.l.sp / 16.0;
            {
                let mut mm = [0f64; 3];
                for k in -1i32..=1 {
                    let w = self.twiddles(base, dfr + f64::from(k) * self.l.sp / 32.0, nspsb, fsb);
                    mm[(k + 1) as usize] = self.sync_metric(&y, best_t, &w, nspsb);
                }
                let mut kb = 1;
                if mm[0] > mm[kb] {
                    kb = 0;
                }
                if mm[2] > mm[kb] {
                    kb = 2;
                }
                dfr += (kb as f64 - 1.0) * self.l.sp / 32.0;
                if kb == 1 {
                    let den = mm[0] - 2.0 * mm[1] + mm[2];
                    if den < 0.0 {
                        dfr += 0.5 * (mm[0] - mm[2]) / den * self.l.sp / 32.0;
                    }
                }
            }
            let w = self.twiddles(base, dfr, nspsb, fsb);
            let mut tfrac = 0.0;
            {
                let a = self.sync_metric(&y, best_t - 1, &w, nspsb);
                let b = self.sync_metric(&y, best_t, &w, nspsb);
                let cc = self.sync_metric(&y, best_t + 1, &w, nspsb);
                let den = a - 2.0 * b + cc;
                if den < 0.0 && b >= a && b >= cc {
                    tfrac = (0.5 * (a - cc) / den).clamp(-0.5, 0.5);
                }
            }
            self.fit = Fit {
                y,
                kc,
                best_t,
                base,
                dfr,
                tfrac,
            };
        }
        let y = std::mem::take(&mut self.fit.y);
        let res = self.finish(c, mir, &y, f0, nspsb, fsb);
        self.fit.y = y;
        res
    }

    #[allow(clippy::too_many_arguments)]
    fn finish(
        &mut self,
        c: &Cand,
        mir: bool,
        y: &[Complex32],
        f0: f64,
        nspsb: usize,
        fsb: f64,
    ) -> Option<Found> {
        let s = if mir { -1.0 } else { 1.0 };
        let _ = self.fit.kc;
        let base = self.fit.base;
        let best_t = self.fit.best_t;
        let tfrac = self.fit.tfrac;
        let dfr = self.fit.dfr + self.nudge * self.l.sp;
        let w = self.twiddles(base, dfr, nspsb, fsb);
        let (ns, nt) = (self.l.nsym, self.l.nt);
        let mut amp = vec![0f64; ns * nt];
        self.zc = vec![Cd::new(0.0, 0.0); ns * nt];
        let mut z = [Cd::new(0.0, 0.0); 8];
        let rot = Cd::from_polar(1.0, -2.0 * PI * (base + dfr) * nspsb as f64 / fsb);
        let mut ph = Cd::new(1.0, 0.0);
        for k in 0..ns {
            self.symbol(y, best_t + (k * nspsb) as i64, &w, nspsb, &mut z);
            for t in 0..nt {
                amp[k * nt + t] = z[t].norm();
                self.zc[k * nt + t] = z[t] * ph;
            }
            ph *= rot;
        }
        let (mut s_max, mut s_rest) = (0f64, 0f64);
        for &k in &self.l.data {
            let (mut mx, mut sum) = (0f64, 0f64);
            for t in 0..nt {
                let p = amp[k * nt + t] * amp[k * nt + t];
                mx = mx.max(p);
                sum += p;
            }
            s_max += mx;
            s_rest += sum - mx;
        }
        let nd = self.l.data.len() as f64;
        let mut sigma2 = (s_rest / (nd * (nt - 1) as f64)).max(1e-30);
        if self.s.mode == Mode::Wspr {
            let mut nn = 0.0;
            for &(k, t) in &self.l.sync {
                let a0 = amp[k * 4 + (1 - t)];
                let a1 = amp[k * 4 + (3 - t)];
                nn += a0 * a0 + a1 * a1;
            }
            sigma2 = (nn / (2.0 * 162.0)).max(1e-30);
        }
        let a2 = (0.05 * sigma2).max(s_max / nd - sigma2);
        let kx = 2.0 * a2.sqrt() / sigma2;
        if !kx.is_finite() {
            return None;
        }
        let sp = spec(self.s.mode);
        let start_sec = self.x0 + (best_t as f64 + tfrac) * self.l.ndown as f64 / self.l.rate;
        let f0fine = f0 + s * dfr;
        let mut d = FtxDecode {
            mirrored: mir,
            dt: (start_sec - sp.t0) as f32,
            hz: f0fine as f32,
            ..FtxDecode::default()
        };
        let tones: Vec<u8>;
        let mut raw = [0u8; 7];
        if self.s.mode == Mode::Wspr {
            let mut llr = [0f32; 162];
            for k in 0..162 {
                let sy = WSPR_SYNC[k] as usize;
                llr[k] = (log_i0(kx * amp[k * 4 + sy + 2]) - log_i0(kx * amp[k * 4 + sy])) as f32;
            }
            let dl = crate::conv::wspr_deinterleave(&llr);
            let data = crate::conv::fano(&dl, 50, WSPR_FANO_LIMIT)?;
            raw.copy_from_slice(&data[..7]);
            let (msg, dbm) = wsprmsg::unpack(&raw, &mut self.st.wspr_hash)?;
            tones = wsprmsg::symbols(&msg).unwrap_or_else(|| wsprmsg::symbols_of(&raw));
            let (cl, gr) = wsprmsg::call_grid(&msg);
            d.msg = msg;
            d.dbm = Some(dbm);
            d.call = cl;
            d.grid = gr;
            d.cq = true;
        } else {
            let mut llr = [0f32; LN];
            let mut bi = 0;
            let gray: &[u8] = if nt == 8 { &FT8_GRAY } else { &FT4_GRAY };
            for &k in &self.l.data {
                let mut li = [0f64; 8];
                for t in 0..nt {
                    li[t] = log_i0(kx * amp[k * nt + t]);
                }
                for b in 0..self.l.bits {
                    let (mut m1, mut m0) = (-1e300f64, -1e300f64);
                    for v in 0..nt {
                        let l = li[gray[v] as usize];
                        let m = if (v >> (self.l.bits - 1 - b)) & 1 != 0 {
                            &mut m1
                        } else {
                            &mut m0
                        };
                        *m = if *m > l {
                            *m + (l - *m).exp().ln_1p()
                        } else {
                            l + (*m - l).exp().ln_1p()
                        };
                    }
                    if bi < LN {
                        llr[bi] = (m1 - m0).clamp(-25.0, 25.0) as f32;
                        bi += 1;
                    }
                }
            }
            let mut cw = [0u8; LN];
            let mut got = ldpc::bp174(&llr, 40, &mut cw) == 0 && ldpc::check_crc14(&cw);
            if !got && !self.deep {
                return None;
            }
            let llr_c = [
                self.coherent_llr(2),
                self.coherent_llr(if nt == 8 { 3 } else { 4 }),
            ];
            for l in &llr_c {
                if got {
                    break;
                }
                got = ldpc::bp174(l, 40, &mut cw) == 0 && ldpc::check_crc14(&cw);
            }
            let sets: [&[f32; LN]; 3] = [&llr, &llr_c[0], &llr_c[1]];
            if !got && c.score >= OSD_MIN_SCORE && self.nudge == 0.0 {
                for set in sets {
                    if got {
                        break;
                    }
                    got = ldpc::osd174(set.as_slice(), OSD_PAIRS, &mut cw, None)
                        && self.plausible(&cw, false);
                }
            }
            // a-priori decoding ("CQ ??? ???"): the 29 bits of CQ and the message type taken as known
            if !got && self.nudge == 0.0 {
                let cq_bits = pack77("CQ K1ABC FN42").unwrap_or([0; 77]);
                for set in sets {
                    if got {
                        break;
                    }
                    let mut a = *set;
                    let mx = a.iter().fold(0f32, |m, v| m.max(v.abs()));
                    let mag = 1.01 * mx;
                    for i in (0..29).chain(74..77) {
                        let v = cq_bits[i]
                            ^ if self.s.mode == Mode::Ft8 {
                                0
                            } else {
                                FT4_RVEC[i]
                            };
                        a[i] = if v != 0 { mag } else { -mag };
                    }
                    got = ldpc::bp174(&a, 40, &mut cw) == 0 && ldpc::check_crc14(&cw);
                    if !got && c.score >= OSD_MIN_SCORE {
                        got = ldpc::osd174(&a, OSD_PAIRS, &mut cw, None);
                    }
                    got = got && self.plausible(&cw, true) && self.cq_shape_ok(&cw);
                }
            }
            if !got {
                return None;
            }
            let b77 = self.xor_rvec(&cw);
            let msg = unpack77(&b77, Some(&mut self.st.hash));
            if msg.is_empty() {
                return None;
            }
            tones = ftx_tones(self.s.mode, &b77);
            d.msg = msg;
            d.fill_call_grid();
        }
        // SNR from the decoded tones
        {
            let (mut ps, mut pn, mut cs, mut cn) = (0f64, 0f64, 0usize, 0usize);
            for (k, &tk) in tones.iter().enumerate() {
                let ks = k + self.l.tone_off;
                if ks >= ns {
                    break;
                }
                for t in 0..nt {
                    let p = amp[ks * nt + t] * amp[ks * nt + t];
                    if t == tk as usize {
                        ps += p;
                        cs += 1;
                    } else {
                        pn += p;
                        cn += 1;
                    }
                }
            }
            ps /= cs.max(1) as f64;
            pn /= cn.max(1) as f64;
            let r = (ps / pn.max(1e-30) - 1.0).max(1e-3);
            d.snr_db = (10.0 * r.log10() + 10.0 * (self.l.sp / 2500.0).log10())
                .round()
                .max(-35.0) as f32;
        }
        Some(Found {
            d,
            tones,
            f0: f0fine,
            start: (best_t as f64 + tfrac) * self.l.ndown as f64,
            raw,
        })
    }

    /// Rebuilds a decoded signal and takes it out of the slot: its slowly varying complex amplitude is measured against a clean copy.
    fn subtract(&mut self, tones: &[u8], f0: f64, start: f64, mir: bool) {
        let n = self.x.len();
        let mut re = vec![0f32; n];
        let mut im = vec![0f32; n];
        let mut wave = Wave::ftx(self.s.mode, f0, self.l.rate, mir);
        if self.s.mode == Mode::Wspr {
            wave.ramp = 0.0;
        }
        wave.render(tones, start, n, |i, env, ph| {
            re[i] = (env * ph.cos()) as f32;
            im[i] = (env * ph.sin()) as f32;
        });
        let half = self.l.nsps / 2;
        let mut cz = vec![Cd::new(0.0, 0.0); n + 1];
        let mut ce = vec![0f64; n + 1];
        for i in 0..n {
            let c = Cd::new(f64::from(re[i]), f64::from(im[i]));
            cz[i + 1] = cz[i] + f64::from(self.x[i]) * c.conj();
            ce[i + 1] = ce[i] + c.norm_sqr();
        }
        for i in 0..n {
            let c = Cd::new(f64::from(re[i]), f64::from(im[i]));
            if c.norm_sqr() <= 0.0 {
                continue;
            }
            let a = i.saturating_sub(half);
            let b = (i + half).min(n);
            let den = ce[b] - ce[a];
            if den <= 1e-9 {
                continue;
            }
            let aa = (cz[b] - cz[a]) / den;
            self.x[i] -= (2.0 * (aa * c).re) as f32;
        }
    }
}

/// FT8 79 tones, FT4 / FT2 103 tones (without the ramp symbols) from 77 message bits (FT4 / FT2: already scrambled back,
/// i.e. the message bits as unpacked).
pub fn ftx_tones(mode: Mode, b77: &[u8; 77]) -> Vec<u8> {
    let mut m = *b77;
    if mode == Mode::Ft8 {
        let cw = ldpc::encode174(&m);
        let mut t = vec![0u8; 79];
        for g in [0, 36, 72] {
            t[g..g + 7].copy_from_slice(&FT8_COSTAS);
        }
        for j in 0..58 {
            let v = (cw[3 * j] * 4 + cw[3 * j + 1] * 2 + cw[3 * j + 2]) as usize;
            t[if j < 29 { 7 + j } else { 43 + j - 29 }] = FT8_GRAY[v];
        }
        return t;
    }
    for i in 0..77 {
        m[i] ^= FT4_RVEC[i];
    }
    let cw = ldpc::encode174(&m);
    let mut t = vec![0u8; 103];
    for (i, g) in [0, 33, 66, 99].into_iter().enumerate() {
        t[g..g + 4].copy_from_slice(&FT4_COSTAS[4 * i..4 * i + 4]);
    }
    for j in 0..87 {
        let v = (cw[2 * j] * 2 + cw[2 * j + 1]) as usize;
        t[if j < 29 {
            4 + j
        } else if j < 58 {
            37 + j - 29
        } else {
            70 + j - 58
        }] = FT4_GRAY[v];
    }
    t
}
