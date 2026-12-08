// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Parts adapted from museld, GPL-3.0-or-later, Copyright 2024-2026 Staffan Ulfberg
// (diamond interpolation filter, luma placement).

//! MUSE receiver (port of `muse_demod.cpp`, `muse_sync.cpp`,
//! `muse_picture.cpp` and `muse_rx.cpp`, picture only):
//! FM discriminator -> 9.8 MHz low-pass and receive RRC -> line and frame
//! sync on the HD sync edges -> levelled 1125 x 480 frame -> non-linearity,
//! de-emphasis, inverse gamma -> diamond-interpolated luma and
//! line-sequential chroma -> RGB (SMPTE 240M), 1122 x 1032 (16:9).

use super::tx::emulate_rx;
use super::{
    CHROMA_COL0, CHROMA_ROW0, CHROMA_W, CTRL_COL0, CTRL_ROW0, Control, FIELD_ROWS, H, LUMA_COL0,
    LUMA_ROW0, LUMA_W, OUT_H, OUT_W, PIXEL_HZ, SYNC_AMP, W, control_decode_bits, control_from_bits,
};
use crate::util::{SampleStore, picture, power_db, sanitize};
use onair_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use std::f64::consts::PI;

/// Dot product with eight independent sums (so it vectorises).
fn dot(a: &[f32], b: &[f32]) -> f32 {
    let n = a.len().min(b.len());
    let (a, b) = (&a[..n], &b[..n]);
    let mut acc = [0f32; 8];
    let mut ca = a.chunks_exact(8);
    let mut cb = b.chunks_exact(8);
    for (x, y) in (&mut ca).zip(&mut cb) {
        for k in 0..8 {
            acc[k] += x[k] * y[k];
        }
    }
    let mut s: f32 = ca
        .remainder()
        .iter()
        .zip(cb.remainder())
        .map(|(x, y)| x * y)
        .sum();
    for v in acc {
        s += v;
    }
    s
}

/// Hamming-windowed sinc, unit DC gain.
fn lowpass(ntaps: usize, cutoff: f64, fs: f64) -> Vec<f32> {
    let fc = cutoff / fs;
    let m = (ntaps - 1) as f64 / 2.0;
    let mut h: Vec<f64> = (0..ntaps)
        .map(|i| {
            let x = i as f64 - m;
            let s = if x.abs() < 1e-9 {
                2.0 * fc
            } else {
                (2.0 * PI * fc * x).sin() / (PI * x)
            };
            s * (0.54 - 0.46 * (2.0 * PI * i as f64 / (ntaps - 1) as f64).cos())
        })
        .collect();
    let s: f64 = h.iter().sum();
    h.iter_mut().for_each(|v| *v /= s);
    h.into_iter().map(|v| v as f32).collect()
}

/// Streaming real FIR (taps stored reversed, history in a flat buffer).
struct Fir {
    hr: Vec<f32>,
    hist: Vec<f32>,
}

impl Fir {
    fn new(h: &[f32]) -> Fir {
        Fir {
            hr: h.iter().rev().copied().collect(),
            hist: vec![0.0; h.len().saturating_sub(1)],
        }
    }
    fn run(&mut self, x: &[f32], out: &mut Vec<f32>) {
        let nt = self.hr.len();
        self.hist.extend_from_slice(x);
        for j in 0..x.len() {
            out.push(dot(&self.hist[j..j + nt], &self.hr));
        }
        let keep = nt - 1;
        let d = self.hist.len() - keep;
        self.hist.drain(..d);
    }
}

/// IQ FM demodulator: baseband on the 0..255 scale (112 f / dev + 128).
pub struct Demod {
    fs: f64,
    pre_re: Fir,
    pre_im: Fir,
    post: Fir,
    prev: Complex32,
    k: f32,
    re: Vec<f32>,
    im: Vec<f32>,
    fre: Vec<f32>,
    fim: Vec<f32>,
    fm: Vec<f32>,
}

impl Demod {
    pub fn new(fs: f64, dev_hz: f64) -> Demod {
        let pre = lowpass(41, (12e6f64).min(0.45 * fs), fs);
        let post = lowpass(65, (9.8e6f64).min(0.45 * fs), fs);
        let n = (10.0 * fs / PIXEL_HZ).ceil() as i64;
        let g: Vec<f32> = (-n..=n)
            .map(|i| (super::tx::rrc(i as f64 * PIXEL_HZ / fs, 0.1) * PIXEL_HZ / fs) as f32)
            .collect();
        // the 9.8 MHz low-pass and the receive RRC in one filter
        let mut both = vec![0f32; post.len() + g.len() - 1];
        for (i, a) in post.iter().enumerate() {
            for (j, b) in g.iter().enumerate() {
                both[i + j] += a * b;
            }
        }
        Demod {
            fs,
            pre_re: Fir::new(&pre),
            pre_im: Fir::new(&pre),
            post: Fir::new(&both),
            prev: Complex32::new(1.0, 0.0),
            k: (fs / (2.0 * PI) / dev_hz * 112.0) as f32,
            re: Vec::new(),
            im: Vec::new(),
            fre: Vec::new(),
            fim: Vec::new(),
            fm: Vec::new(),
        }
    }
    pub fn rate(&self) -> f64 {
        self.fs
    }
    pub fn process(&mut self, iq: &[Complex32], out: &mut Vec<f32>) {
        self.re.clear();
        self.im.clear();
        self.re.extend(iq.iter().map(|z| z.re));
        self.im.extend(iq.iter().map(|z| z.im));
        self.fre.clear();
        self.fim.clear();
        self.pre_re.run(&self.re, &mut self.fre);
        self.pre_im.run(&self.im, &mut self.fim);
        self.fm.clear();
        for (&a, &b) in self.fre.iter().zip(&self.fim) {
            let z = Complex32::new(a, b);
            let d = z * self.prev.conj();
            self.prev = z;
            let f = if d.norm_sqr() > 0.0 {
                d.im.atan2(d.re)
            } else {
                0.0
            };
            self.fm.push(128.0 + self.k * f);
        }
        self.post.run(&self.fm, out);
    }
}

const CHAIN: usize = 8;
const ALPHA: f64 = 0.3;
const BETA: f64 = 0.02;
const MAX_MISS: u32 = 64;
const MIN_D: f32 = 0.35 * SYNC_AMP;
const STRONG_D: f32 = 0.55 * SYNC_AMP;

/// One levelled frame.
#[derive(Clone, Debug, Default)]
pub struct SyncFrame {
    /// H * W, levelled to the transmit scale.
    pub levels: Vec<f32>,
    pub ctrl: [Control; 2],
    pub gain: f32,
    pub offset: f32,
    pub levels_ok: bool,
    pub pulse_ok: bool,
    /// Noise on the two reference plateaus (rms, levels).
    pub noise: f32,
    /// The picture area was resampled (only every `keep_every`-th frame).
    pub picture: bool,
}

#[derive(Clone, Debug, Default)]
pub struct SyncStats {
    pub locked: bool,
    pub lines: u64,
    pub missed: u64,
    pub reanchors: u64,
    pub frames: u64,
    pub locks: u64,
    pub period_ratio: f64,
}

/// Line and frame synchroniser: demodulated baseband -> levelled frames.
pub struct Sync {
    t: f64,
    l: f64,
    buf: SampleStore,
    out: Vec<SyncFrame>,
    pub st: SyncStats,
    track: bool,
    search_start: f64,
    ph: f64,
    p: f64,
    misses: u32,
    prev_sign: i32,
    prev_strong: bool,
    /// Leaky share of lines whose edge was missed or re-anchored.
    bad_rate: f32,
    row: Option<usize>,
    pend: Option<(f64, Option<usize>)>,
    active: bool,
    rows_done: usize,
    fr: Vec<f32>,
    /// Decode only every n-th frame's picture area (the rest are skipped
    /// before resampling); 1 = all.
    pub keep_every: u64,
    seen: u64,
    keep: bool,
}

impl Sync {
    pub fn new(fs: f64) -> Sync {
        let t = fs / PIXEL_HZ;
        let l = W as f64 * t;
        Sync {
            t,
            l,
            buf: SampleStore::default(),
            out: Vec::new(),
            st: SyncStats {
                period_ratio: 1.0,
                ..Default::default()
            },
            track: false,
            search_start: 0.0,
            ph: 0.0,
            p: l,
            misses: 0,
            prev_sign: 0,
            prev_strong: false,
            bad_rate: 0.0,
            row: None,
            pend: None,
            active: false,
            rows_done: 0,
            fr: Vec::new(),
            keep_every: 1,
            seen: 0,
            keep: true,
        }
    }

    fn get(&self, p: f64) -> f32 {
        self.buf.at(p)
    }

    /// Mean of columns 7..9 minus mean of columns 1..3 around a crossing at t.
    fn detector(&self, t: f64) -> f32 {
        let mut s = 0.0;
        for o in 2..=4 {
            s += self.get(t + o as f64 * self.t) - self.get(t - o as f64 * self.t);
        }
        s / 3.0
    }

    fn trim(&mut self, keep_from: f64) {
        let cut = ((keep_from.floor() as i64) - 4).min(self.buf.end() - 8);
        self.buf.trim(cut);
    }

    fn refine(&self, t: f64) -> f64 {
        let tt = self.t;
        let hi = (self.get(t + 3.0 * tt) + self.get(t + 2.0 * tt) + self.get(t + 4.0 * tt)) / 3.0;
        let lo = (self.get(t - 3.0 * tt) + self.get(t - 2.0 * tt) + self.get(t - 4.0 * tt)) / 3.0;
        let mid = 0.5 * (hi + lo);
        let mut x = t;
        for _ in 0..3 {
            let v = self.get(x) - mid;
            let sl = (self.get(x + 0.5 * tt) - self.get(x - 0.5 * tt)) / tt as f32;
            if sl.abs() < 1e-3 || !sl.is_finite() {
                break;
            }
            x -= (v / sl) as f64;
            if !x.is_finite() || (x - t).abs() > 1.5 * tt {
                return t;
            }
        }
        x
    }

    /// Strongest edge within +-1.5 pixels of pred.
    fn measure(&self, pred: f64) -> Option<(f64, f32)> {
        let tt = self.t;
        let (mut bt, mut bd) = (pred, 0f32);
        let mut x = pred - 1.5 * tt;
        while x <= pred + 1.5 * tt {
            let v = self.detector(x);
            if v.abs() > bd.abs() {
                bd = v;
                bt = x;
            }
            x += 0.25 * tt;
        }
        if bd.abs() < MIN_D || !bd.is_finite() {
            return None;
        }
        let a = self.detector(bt - 0.5 * tt).abs();
        let b = bd.abs();
        let c = self.detector(bt + 0.5 * tt).abs();
        let den = a - 2.0 * b + c;
        if den < -1e-3 {
            bt += 0.5 * tt * (0.5 * (a - c) / den).clamp(-1.0, 1.0) as f64;
        }
        Some((self.refine(bt), bd))
    }

    fn acquire(&mut self) -> bool {
        let (l, tt) = (self.l, self.t);
        if self.search_start < self.buf.base() as f64 + 14.0 * tt {
            self.search_start = self.buf.base() as f64 + 14.0 * tt;
        }
        let need = self.search_start + (CHAIN + 1) as f64 * l + 12.0 * tt;
        if (self.buf.end() as f64) < need {
            return false;
        }
        let (mut best, mut bn, mut min_d) = (0f32, self.search_start, 0f32);
        let mut n = self.search_start;
        while n < self.search_start + l {
            let (mut sum, mut mn) = (0f32, f32::MAX);
            for k in 0..CHAIN {
                let v = self.detector(n + k as f64 * l);
                sum += if k & 1 == 1 { -v } else { v };
                mn = mn.min(v.abs());
            }
            let sc = sum.abs() / CHAIN as f32;
            if sc > best {
                best = sc;
                bn = n;
                min_d = mn;
            }
            n += 1.0;
        }
        if best < 0.6 * SYNC_AMP || min_d < MIN_D {
            self.search_start += l;
            self.trim(self.search_start);
            return true;
        }
        let t0 = self.refine(bn);
        self.track = true;
        self.ph = t0 - l;
        self.p = l;
        self.misses = 0;
        self.row = None;
        self.prev_sign = 0;
        self.prev_strong = false;
        self.bad_rate = 0.0;
        self.pend = None;
        self.active = false;
        self.st.locked = true;
        self.st.locks += 1;
        true
    }

    fn finish_frame(&mut self) {
        let mut f = SyncFrame {
            levels: std::mem::take(&mut self.fr),
            gain: 1.0,
            picture: self.keep,
            ..Default::default()
        };
        let lv = &f.levels;
        let mean = |r: usize, c0: usize, c1: usize| -> f64 {
            lv[r * W + c0..=r * W + c1]
                .iter()
                .map(|&v| v as f64)
                .sum::<f64>()
                / (c1 - c0 + 1) as f64
        };
        let (m0, m1) = (mean(0, 19, 258), mean(1, 19, 258));
        let m2 = 0.5 * (mean(562, 127, 382) + mean(1124, 127, 382));
        let mx = [m1, m2, m0];
        let ty = [16.0, 128.0, 239.0];
        let (mut sx, mut sy, mut sxx, mut sxy) = (0.0, 0.0, 0.0, 0.0);
        for i in 0..3 {
            sx += mx[i];
            sy += ty[i];
            sxx += mx[i] * mx[i];
            sxy += mx[i] * ty[i];
        }
        let den = 3.0 * sxx - sx * sx;
        let var = |r: usize, m: f64| -> f64 {
            lv[r * W + 19..=r * W + 258]
                .iter()
                .map(|&v| (v as f64 - m).powi(2))
                .sum::<f64>()
                / 240.0
        };
        let raw_noise = (0.5 * (var(0, m0) + var(1, m1))).sqrt();
        if m0 - m1 > 60.0 && den > 1.0 {
            f.gain = ((3.0 * sxy - sx * sy) / den) as f32;
            f.offset = ((sy - f.gain as f64 * sx) / 3.0) as f32;
            f.levels_ok = true;
            let (g, o) = (f.gain, f.offset);
            f.levels.iter_mut().for_each(|v| *v = g * *v + o);
        }
        f.noise = (raw_noise * f.gain as f64) as f32;
        let mean2 =
            |lv: &[f32], r: usize| lv[r * W + 312..=r * W + 477].iter().sum::<f32>() / 166.0;
        f.pulse_ok = mean2(&f.levels, 0) - mean2(&f.levels, 1) > 100.0;
        for fld in 0..2 {
            let row = |i: usize| {
                &f.levels[(CTRL_ROW0[fld] + i) * W + CTRL_COL0
                    ..(CTRL_ROW0[fld] + i) * W + CTRL_COL0 + 80]
            };
            let rows = [row(0), row(1), row(2), row(3), row(4)];
            f.ctrl[fld] = control_from_bits(&control_decode_bits(rows));
        }
        self.st.frames += 1;
        if self.out.len() < 4 {
            self.out.push(f);
        }
    }

    fn store_line(&mut self, p0: f64, p1: f64, r: Option<usize>) {
        let Some(r) = r else { return };
        if r == 0 {
            self.active = true;
            self.rows_done = 0;
            self.seen += 1;
            self.keep = self.seen % self.keep_every.max(1) == 1 % self.keep_every.max(1);
            self.fr.clear();
            self.fr.resize(H * W, 128.0);
        }
        if !self.active || r != self.rows_done {
            self.active = false;
            return;
        }
        // rows of a skipped frame are only counted (the reference and control rows still fill)
        let needed = self.keep
            || r < 2
            || r == 562
            || r == 1124
            || (CTRL_ROW0[0]..CTRL_ROW0[0] + 5).contains(&r)
            || r >= CTRL_ROW0[1];
        if needed {
            let step = (p1 - p0) / W as f64;
            for j in 0..W {
                let v = self.get(p0 + (j as f64 - 5.0) * step);
                self.fr[r * W + j] = v;
            }
        }
        self.rows_done += 1;
        if r == H - 1 {
            self.finish_frame();
            self.active = false;
        }
    }

    fn track_line(&mut self) -> bool {
        let pred = self.ph + self.p;
        if (self.buf.end() as f64) < pred + self.p + 12.0 * self.t {
            return false;
        }
        let m = self.measure(pred);
        let sign;
        match m {
            Some((t, d)) => {
                let e = t - pred;
                self.ph = pred + ALPHA * e;
                self.p = (self.p + BETA * e).clamp(self.l * 0.998, self.l * 1.002);
                self.misses = 0;
                sign = if d > 0.0 { 1 } else { -1 };
            }
            None => {
                self.ph = pred;
                self.misses += 1;
                sign = -self.prev_sign;
            }
        }
        let strong = m.is_some_and(|(_, d)| d.abs() > STRONG_D);
        let mut bad = m.is_none();
        // frame anchor: the only equal-polarity pair is rows 1 and 2
        if self.prev_sign != 0 && sign == self.prev_sign && strong && self.prev_strong {
            if let Some(r) = self.row
                && (r + 1) % H != 2
            {
                self.st.reanchors += 1;
                bad = true;
                self.active = false;
                if let Some(p) = self.pend.as_mut() {
                    p.1 = Some(1);
                }
            }
            self.row = Some(2);
        } else if let Some(r) = self.row {
            self.row = Some((r + 1) % H);
        }
        if let Some((pp, pr)) = self.pend {
            self.store_line(pp, self.ph, pr);
        }
        self.pend = Some((self.ph, self.row));
        self.prev_sign = sign;
        self.prev_strong = strong;
        self.st.lines += 1;
        if m.is_none() {
            self.st.missed += 1;
        }
        self.st.period_ratio = self.p / self.l;
        self.trim(self.ph - 8.0 * self.t);
        // a false lock (on noise, or on the wrong edge) misses or re-anchors often
        self.bad_rate += (if bad { 1.0 } else { 0.0 } - self.bad_rate) / 64.0;
        if self.misses > MAX_MISS || self.bad_rate > 0.3 {
            self.track = false;
            self.st.locked = false;
            self.search_start = self.ph;
            self.active = false;
            self.pend = None;
        }
        true
    }

    pub fn process(&mut self, x: &[f32]) {
        self.buf.push_slice(x);
        loop {
            let go = if self.track {
                self.track_line()
            } else {
                self.acquire()
            };
            if !go {
                break;
            }
        }
        // bounded: never hold more than a few frames of samples
        if self.buf.len() > 1 << 23 {
            self.buf.keep_last(1 << 22);
            if !self.track {
                self.search_start = self.buf.base() as f64;
            }
        }
    }

    pub fn take(&mut self) -> Vec<SyncFrame> {
        std::mem::take(&mut self.out)
    }
}

struct Tap {
    dy: isize,
    dx: isize,
    w: f32,
}

/// 46-tap diamond kernel: rows dy = -3..3, taps where dx + dy is odd.
fn diamond() -> Vec<Tap> {
    const R3: [f32; 7] = [
        -0.000629, -0.006550, 0.014445, 0.009211, 0.014445, -0.006550, -0.000629,
    ];
    const R2: [f32; 6] = [0.003963, 0.032534, -0.072104, -0.072104, 0.032534, 0.003963];
    const R1: [f32; 7] = [
        -0.002064, -0.012998, -0.102378, 0.352523, -0.102378, -0.012998, -0.002064,
    ];
    const R0: [f32; 6] = [0.006019, 0.032681, 0.391126, 0.391126, 0.032681, 0.006019];
    let mut v = Vec::new();
    for dy in -3isize..=3 {
        let a = dy.unsigned_abs();
        let k: &[f32] = match a {
            3 => &R3,
            2 => &R2,
            1 => &R1,
            _ => &R0,
        };
        for (i, &w) in k.iter().enumerate() {
            let dx = if a & 1 == 1 {
                2 * i as isize - 6
            } else {
                2 * i as isize - 5
            };
            v.push(Tap { dy, dx, w });
        }
    }
    v
}

fn refl(i: isize, n: usize) -> usize {
    let n = n as isize;
    let mut i = i.abs();
    if i >= n {
        i = 2 * n - i - 2;
    }
    i.clamp(0, n - 1) as usize
}

fn cubic(p: &[f32], x: f64) -> f32 {
    let n = p.len() as isize;
    let i = x.floor() as isize;
    let t = (x - i as f64) as f32;
    let g = |k: isize| p[k.clamp(0, n - 1) as usize];
    let (a, b, c, d) = (g(i - 1), g(i), g(i + 1), g(i + 2));
    b + 0.5 * t * (c - a + t * (2.0 * a - 5.0 * b + 4.0 * c - d + t * (3.0 * (b - c) + d - a)))
}

/// Levelled frame -> RGBA OUT_W x OUT_H.
pub fn decode_picture(levels: &[f32], ctrl: &[Control; 2]) -> Vec<u8> {
    if levels.len() < H * W {
        return Vec::new();
    }
    let mut rx = vec![0f32; H * W];
    emulate_rx(levels, &mut rx);
    let n = OUT_W * OUT_H;
    let (mut yp, mut pb, mut pr) = (vec![0f32; n], vec![0f32; n], vec![0f32; n]);
    let taps = diamond();
    let pw = 2 * LUMA_W;
    let mut pl = vec![128f32; FIELD_ROWS * pw];
    let mut ch = vec![0f32; FIELD_ROWS * CHROMA_W];
    for f in 0..2 {
        let fp_y = (ctrl[f].field_phase_y.unwrap_or(f as u8) & 1) as usize;
        let fp_c = (ctrl[f].frame_phase_c.unwrap_or(0) & 1) as usize;
        pl.iter_mut().for_each(|v| *v = 128.0);
        for r in 0..FIELD_ROWS {
            let par = (fp_y + r + 1) & 1;
            let s = &rx
                [(LUMA_ROW0[f] + r) * W + LUMA_COL0..(LUMA_ROW0[f] + r) * W + LUMA_COL0 + LUMA_W];
            for (c, &v) in s.iter().enumerate() {
                pl[r * pw + 2 * c + par] = v;
            }
        }
        let mut fl = pl.clone();
        for r in 0..FIELD_ROWS {
            let mut x = (fp_y + r) & 1;
            while x < pw {
                let mut s = 0.0;
                for t in &taps {
                    s += t.w
                        * pl[refl(r as isize + t.dy, FIELD_ROWS) * pw
                            + refl(x as isize + t.dx, pw)];
                }
                fl[r * pw + x] = s;
                x += 2;
            }
        }
        for r in 0..FIELD_ROWS {
            let o = &mut yp[(2 * r + f) * OUT_W..(2 * r + f + 1) * OUT_W];
            let row = &fl[r * pw..(r + 1) * pw];
            for (xx, v) in o.iter_mut().enumerate() {
                *v = (cubic(row, xx as f64 * 2.0 / 3.0) - 16.0) / 223.0;
            }
        }
        for r in 0..FIELD_ROWS {
            let s = &rx[(CHROMA_ROW0[f] + r) * W + CHROMA_COL0..];
            for j in 0..CHROMA_W {
                ch[r * CHROMA_W + j] = (s[j] - 128.0) / 222.0;
            }
        }
        let mut line = [0f32; CHROMA_W];
        for r in 0..FIELD_ROWS {
            let own_pr = (r + fp_c) & 1 == 0;
            for want_pr in [true, false] {
                if own_pr == want_pr {
                    line.copy_from_slice(&ch[r * CHROMA_W..(r + 1) * CHROMA_W]);
                } else {
                    let a = if r > 0 { r - 1 } else { r + 1 };
                    let b = if r + 1 < FIELD_ROWS { r + 1 } else { r - 1 };
                    for j in 0..CHROMA_W {
                        line[j] = 0.5 * (ch[a * CHROMA_W + j] + ch[b * CHROMA_W + j]);
                    }
                }
                let o = if want_pr { &mut pr } else { &mut pb };
                let o = &mut o[(2 * r + f) * OUT_W..(2 * r + f + 1) * OUT_W];
                for (xx, v) in o.iter_mut().enumerate() {
                    let p = ((xx as f64 + 0.5) * CHROMA_W as f64 / OUT_W as f64 - 0.5)
                        .clamp(0.0, CHROMA_W as f64 - 1.0);
                    let j = (p as usize).min(CHROMA_W - 2);
                    let t = (p - j as f64) as f32;
                    *v = line[j] + (line[j + 1] - line[j]) * t;
                }
            }
        }
    }
    let mut rgba = vec![0u8; n * 4];
    for i in 0..n {
        let y = yp[i];
        let r = y + 2.0 * (1.0 - 0.212) * pr[i];
        let b = y + 2.0 * (1.0 - 0.087) * pb[i];
        let g = (y - 0.212 * r - 0.087 * b) / 0.701;
        rgba[i * 4] = crate::util::q8(r);
        rgba[i * 4 + 1] = crate::util::q8(g);
        rgba[i * 4 + 2] = crate::util::q8(b);
        rgba[i * 4 + 3] = 255;
    }
    rgba
}

#[derive(Clone, Debug, Default)]
pub struct MuseInfo {
    pub locked: bool,
    pub frames_ok: u64,
    pub frames_bad: u64,
    pub ctrl: [Control; 2],
    pub levels_ok: bool,
    pub pulse_ok: bool,
    /// Picture SNR from the reference plateaus (dB, 223 levels peak to rms noise).
    pub snr_db: f32,
    pub afc_hz: f64,
}

pub struct MuseRx {
    id: ModeId,
    fs: f64,
    dev_hz: f64,
    demod: Demod,
    pub sync: Sync,
    pub info: MuseInfo,
    /// Every decoded picture is also kept here at full size (tests).
    pub last_rgba: Vec<u8>,
    afc_rot: f64,
    afc_skip: bool,
    scratch: Vec<Complex32>,
    mixed: Vec<Complex32>,
    bb: Vec<f32>,
    level_db: f32,
    t: f64,
    tbl_t: f64,
    decodes: u64,
    announced: bool,
}

impl MuseRx {
    pub fn new(id: ModeId, fs: f64) -> MuseRx {
        let fs = if fs.is_finite() && fs >= 20e6 {
            fs
        } else {
            super::RATE
        };
        let mut sync = Sync::new(fs);
        sync.keep_every = 3;
        MuseRx {
            id,
            fs,
            dev_hz: 1.9e6,
            demod: Demod::new(fs, 1.9e6),
            sync,
            info: MuseInfo::default(),
            last_rgba: Vec::new(),
            afc_rot: 0.0,
            afc_skip: false,
            scratch: Vec::new(),
            mixed: Vec::new(),
            bb: Vec::new(),
            level_db: -100.0,
            t: 0.0,
            tbl_t: -10.0,
            decodes: 0,
            announced: false,
        }
    }

    fn frame(&mut self, f: SyncFrame, out: &mut RxOutput) {
        let ok = f.levels_ok && f.pulse_ok;
        if ok {
            self.info.frames_ok += 1;
        } else {
            self.info.frames_bad += 1;
        }
        self.info.levels_ok = f.levels_ok;
        self.info.pulse_ok = f.pulse_ok;
        self.info.ctrl = f.ctrl;
        if f.levels_ok {
            self.info.snr_db = (20.0 * (223.0 / f.noise.max(1e-3)).log10()).min(60.0);
            // AFC: the measured value of level 128 says how far the carrier is off
            let m128 = (128.0 - f.offset as f64) / f.gain.max(1e-3) as f64;
            let err = (m128 - 128.0) / 112.0 * self.dev_hz;
            // (the next frame's first rows were demodulated before a change: skip it)
            if std::mem::take(&mut self.afc_skip) {
            } else if err.is_finite() {
                self.afc_skip = true;
                let k = if self.info.frames_ok + self.info.frames_bad <= 1 {
                    1.0
                } else {
                    0.5
                };
                self.info.afc_hz = (self.info.afc_hz + k * err).clamp(-3e6, 3e6);
            }
        }
        if !ok || !f.picture {
            return;
        }
        let rgba = decode_picture(&f.levels, &f.ctrl);
        out.images.push(picture(
            "video",
            "MUSE",
            OUT_W,
            OUT_H,
            &rgba,
            960,
            16.0 / 9.0,
        ));
        self.last_rgba = rgba;
        if !self.announced && f.ctrl[0].field_phase_y.is_some() {
            self.announced = true;
            self.decodes += 1;
            let c = &f.ctrl[0];
            let mi = c.motion_info.map_or("-".to_owned(), |v| v.to_string());
            out.decodes.push(
                Decode::new(
                    self.id,
                    format!("MUSE frame lock, 1125 lines, motion info {mi}"),
                )
                .field("snr_db", format!("{:.1}", self.info.snr_db))
                .field("field_phase_y", c.field_phase_y.map_or(-1, |v| v as i32))
                .field("frame_phase_c", c.frame_phase_c.map_or(-1, |v| v as i32)),
            );
        }
    }
}

impl Receiver for MuseRx {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let mut scratch = std::mem::take(&mut self.scratch);
        let x: &[Complex32] = if sanitize(iq, &mut scratch) {
            &scratch
        } else {
            iq
        };
        let lv = power_db(x);
        self.level_db += 0.1 * (lv - self.level_db);
        self.t += x.len() as f64 / self.fs;
        let mut mixed = std::mem::take(&mut self.mixed);
        mixed.clear();
        let w = -2.0 * PI * self.info.afc_hz / self.fs;
        for (i, z) in x.iter().enumerate() {
            let p = self.afc_rot + w * i as f64;
            mixed.push(*z * Complex32::new(p.cos() as f32, p.sin() as f32));
        }
        self.afc_rot = (self.afc_rot + w * x.len() as f64).rem_euclid(2.0 * PI);
        self.scratch = scratch;
        let mut bb = std::mem::take(&mut self.bb);
        bb.clear();
        self.demod.process(&mixed, &mut bb);
        self.mixed = mixed;
        self.sync.process(&bb);
        self.bb = bb;
        for f in self.sync.take() {
            self.frame(f, out);
        }
        let was = self.info.locked;
        self.info.locked = self.sync.st.locked;
        if was && !self.info.locked {
            self.announced = false;
            self.info.afc_hz = 0.0;
        }
        if self.t - self.tbl_t > 1.0 {
            self.tbl_t = self.t;
            let s = &self.sync.st;
            let i = &self.info;
            let c = &i.ctrl[0];
            let opt = |v: Option<u8>| v.map_or("-".to_owned(), |v| v.to_string());
            let q = if s.lines > 0 {
                100.0 * (1.0 - s.missed as f64 / s.lines as f64)
            } else {
                0.0
            };
            out.tables.push(TableOut {
                key: "muse".into(),
                title: "MUSE".into(),
                columns: vec!["Item".into(), "Value".into()],
                rows: vec![
                    vec![
                        "Line sync".into(),
                        format!(
                            "{} ({q:.1} % of lines seen)",
                            if s.locked { "locked" } else { "searching" }
                        ),
                    ],
                    vec![
                        "Frames".into(),
                        format!("{} ok, {} bad", i.frames_ok, i.frames_bad),
                    ],
                    vec![
                        "Line period".into(),
                        format!("{:+.1} ppm", (s.period_ratio - 1.0) * 1e6),
                    ],
                    vec!["Picture SNR".into(), format!("{:.1} dB", i.snr_db)],
                    vec![
                        "Carrier offset".into(),
                        format!("{:+.0} kHz", i.afc_hz / 1e3),
                    ],
                    vec![
                        "Field phase Y".into(),
                        format!(
                            "{} / {}",
                            opt(c.field_phase_y),
                            opt(i.ctrl[1].field_phase_y)
                        ),
                    ],
                    vec!["Motion info".into(), opt(c.motion_info)],
                    vec!["Sound".into(), "not decoded".into()],
                ],
            });
        }
    }

    fn status(&self) -> RxStatus {
        let i = &self.info;
        let text = if !i.locked {
            "searching for the HD sync".to_owned()
        } else if i.frames_ok == 0 {
            "line sync found".to_owned()
        } else {
            format!("Hi-Vision 1125/60, {} frames", i.frames_ok)
        };
        RxStatus {
            locked: i.locked && i.frames_ok > 0,
            level_db: self.level_db,
            snr_db: (i.locked && i.frames_ok > 0).then_some(i.snr_db),
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        *self = MuseRx::new(self.id, self.fs);
    }
}
