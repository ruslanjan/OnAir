// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! JT6M (WSJT, K1JT): 44-tone FSK for 6 m meteor and ionospheric scatter. One symbol = 512 samples at 11025 Hz
//! (46.44 ms), tone n = (n + 51) x 11025 / 512 Hz: the sync tone (n = -1) at 1076.66 Hz, data tones 1098.2 ..
//! 2002.6 Hz. Every third symbol is the sync tone, the two after it carry one character each. Character set in tone
//! order: "0123456789., /#?$" then A .. Z. The message gets one trailing space, is padded to an even length and
//! repeats. Facts from WSJT 5 (gen6m.f, gentone.f) as carried in MSHV (LZ2HV, GPL-3.0).
//! Port of core/src/hamsci/hamsci_jt6m.cpp: a grid of tone energies at quarter-symbol steps and quarter-tone
//! frequency steps, a search for symbol phase / tuning / frame phase from the sync symbols, pings from runs of clear
//! frames, and a folded (averaged) message of a long signal.

use crate::util::{Cd, PI, fft, next_pow2};

const DATA: usize = 43;
const TONES: usize = 44;
const DF: f64 = 11025.0 / 512.0;
const SYNC_HZ: f64 = 50.0 * DF;
const SET: &[u8; 43] = b"0123456789., /#?$ABCDEFGHIJKLMNOPQRSTUVWXYZ";
/// Frame length (three symbols), s.
pub const FRAME_SEC: f64 = 3.0 * 512.0 / 11025.0;

pub fn char_index(c: char) -> Option<usize> {
    let c = c.to_ascii_uppercase();
    SET.iter().position(|&s| s as char == c)
}

pub fn tone_hz(n: i32) -> f64 {
    f64::from(n + 51) * DF
}

/// What is sent: upper case, one trailing space, even length.
pub fn message(msg: &str) -> String {
    let mut m: String = msg
        .chars()
        .map(|c| {
            if char_index(c).is_some() {
                c.to_ascii_uppercase()
            } else {
                ' '
            }
        })
        .collect();
    while m.ends_with(' ') {
        m.pop();
    }
    m.truncate(58);
    m.push(' ');
    if m.len() % 2 == 1 {
        m.push(' ');
    }
    m
}

pub fn generate(
    msg: &str,
    fs: f64,
    seconds: f64,
    offset_hz: f64,
    amp: f64,
    start_sec: f64,
    drift: f64,
) -> Vec<f32> {
    let m: Vec<char> = message(msg).chars().collect();
    let nsps = fs * 512.0 / 11025.0;
    let n = (seconds * fs).max(0.0) as usize;
    let mut y = vec![0f32; n];
    let first = (start_sec * fs).max(0.0) as usize;
    if first >= n {
        return y;
    }
    let nsym = ((n - first) as f64 / nsps).floor() as usize;
    let mut ci = 0;
    for s in 0..nsym {
        let tone = if s % 3 == 0 {
            -1
        } else {
            let t = char_index(m[ci % m.len()]).unwrap_or(12) as i32;
            ci += 1;
            t
        };
        let a = first + (s as f64 * nsps).round() as usize;
        let b = n.min(first + ((s + 1) as f64 * nsps).round() as usize);
        let t = (a - first) as f64 / fs;
        let w = 2.0 * PI * (tone_hz(tone) + offset_hz + drift * t) / fs;
        for i in a..b {
            y[i] = (amp * (w * (i - a) as f64).sin()) as f32;
        }
    }
    y
}

#[derive(Clone, Debug, Default)]
pub struct Frame {
    pub start_sec: f64,
    pub sync: f64,
    pub c: [i32; 2],
    pub conf: [f64; 2],
    pub good: bool,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Ping {
    pub start_sec: f64,
    pub dur_sec: f64,
    pub freq_offset_hz: f64,
    pub snr_db: f64,
    pub frames: usize,
    pub text: String,
}

#[derive(Clone, Debug, Default)]
pub struct Block {
    pub pings: Vec<Ping>,
    pub frames: Vec<Frame>,
    pub freq_offset_hz: f64,
    pub snr_db: f64,
    pub score: f64,
    pub good_frames: usize,
    pub period: usize,
    pub averaged: String,
}

/// Runs of frames with a clear sync (gaps of up to 2 frames bridged); a ping needs 3 good frames, or 2 with a strong
/// sync.
pub fn group_pings(fr: &[Frame], frame_sec: f64) -> Vec<Ping> {
    let mut pings = Vec::new();
    let mut i = 0;
    while i < fr.len() {
        if !fr[i].good {
            i += 1;
            continue;
        }
        let (mut j, mut last) = (i, i);
        let mut good = 0;
        let mut rsum = 0.0;
        while j < fr.len()
            && j <= last + 3
            && fr[j].start_sec - fr[last].start_sec < 3.5 * frame_sec
        {
            if fr[j].good {
                last = j;
                good += 1;
                rsum += fr[j].sync;
            }
            j += 1;
        }
        if good >= 2 && (good >= 3 || rsum / good as f64 >= 10.0) {
            let mut p = Ping {
                start_sec: fr[i].start_sec,
                dur_sec: fr[last].start_sec - fr[i].start_sec + frame_sec,
                frames: good,
                snr_db: 10.0 * (rsum / good as f64 - 1.0).max(1e-6).log10(),
                ..Ping::default()
            };
            for f in &fr[i..=last] {
                for q in 0..2 {
                    let clear = f.good || f.conf[q] >= 2.0;
                    p.text.push(if clear && f.c[q] >= 0 {
                        SET[f.c[q] as usize] as char
                    } else {
                        '_'
                    });
                }
            }
            pings.push(p);
        }
        i = last + 1;
    }
    pings
}

pub fn decode_block(x: &[f32], fs: f64, tol_hz: f64) -> Option<Block> {
    let n = x.len();
    let nsps = fs * 512.0 / 11025.0;
    let hop = nsps / 4.0;
    let wlen = nsps.round() as usize;
    if wlen < 8 || n < (9.0 * nsps) as usize + wlen {
        return None;
    }
    let nn = next_pow2(wlen) * 4;
    let bin_hz = fs / nn as f64;
    let fine = DF / 4.0;
    let smax = (2.0 * tol_hz / fine).ceil() as usize;
    let g = smax + 4 * (TONES - 1) + 1;
    let grid_lo = SYNC_HZ - tol_hz;
    let nh = ((n - wlen) as f64 / hop) as usize;
    let mut e = vec![0f32; nh * g];
    let mut a = vec![Cd::new(0.0, 0.0); nn];
    let win = crate::util::hann(wlen);
    let bin: Vec<i64> = (0..g)
        .map(|k| ((grid_lo + k as f64 * fine) / bin_hz).round() as i64)
        .collect();
    for h in 0..nh {
        let st = (h as f64 * hop).floor() as usize;
        for i in 0..nn {
            a[i] = if i < wlen {
                Cd::new(f64::from(x[st + i]) * win[i], 0.0)
            } else {
                Cd::new(0.0, 0.0)
            };
        }
        fft(&mut a);
        for k in 0..g {
            let b = bin[k];
            e[h * g + k] = if b > 0 && (b as usize) < nn / 2 {
                a[b as usize].norm_sqr() as f32
            } else {
                0.0
            };
        }
    }
    let sym_mean = |h: usize, sh: usize| -> f64 {
        let r = &e[h * g + sh..];
        let (mut t1, mut t2, mut t3) = (0f32, 0f32, 0f32);
        let mut s = 0.0f64;
        for k in 0..TONES {
            let v = r[4 * k];
            s += f64::from(v);
            if v > t1 {
                t3 = t2;
                t2 = t1;
                t1 = v;
            } else if v > t2 {
                t3 = t2;
                t2 = v;
            } else if v > t3 {
                t3 = v;
            }
        }
        (s - f64::from(t1) - f64::from(t2) - f64::from(t3)) / (TONES - 3) as f64 + 1e-30
    };
    let g_floor = {
        let t: Vec<f64> = (0..nh).step_by(7).map(|h| sym_mean(h, smax / 2)).collect();
        0.02 * crate::util::median(&t) + 1e-30
    };
    let mut mean = vec![0f64; nh * (smax + 1)];
    for h in 0..nh {
        for sh in 0..=smax {
            mean[h * (smax + 1) + sh] = sym_mean(h, sh) + g_floor;
        }
    }
    let ratio = |h: usize, sh: usize, tone: usize| {
        f64::from(e[h * g + sh + 4 * tone]) / mean[h * (smax + 1) + sh]
    };

    let (mut best_score, mut best_ph, mut best_s, mut best_fo) = (0.0, 0usize, 0usize, 0usize);
    for ph in 0..4 {
        if nh < ph {
            continue;
        }
        let nsym = (nh - ph) / 4;
        if nsym < 9 {
            continue;
        }
        for sh in 0..=smax {
            for fo in 0..3 {
                let mut sc = 0.0;
                let mut s = fo;
                while s < nsym {
                    let h = 4 * s + ph;
                    let r = ratio(h, sh, 0);
                    let d = r.max(1e-9).ln() - 3f64.ln();
                    if d > 0.0 && !(s + 1 < nsym && ratio(4 * (s + 1) + ph, sh, 0) > 0.5 * r) {
                        sc += d.min(4.0) + 0.02 * d;
                    }
                    s += 3;
                }
                if sc > best_score {
                    best_score = sc;
                    best_ph = ph;
                    best_s = sh;
                    best_fo = fo;
                }
            }
        }
    }
    // the C++ gate: noise alone scores 4 .. 6 at most in a 6 s window
    if best_score < 5.5 {
        return None;
    }
    let nsym = (nh - best_ph) / 4;
    {
        let carry: Vec<usize> = (best_fo..nsym)
            .step_by(3)
            .filter(|&s| ratio(4 * s + best_ph, best_s, 0) > 5.0)
            .collect();
        if !carry.is_empty() {
            let mut best_e = -1.0;
            let mut refined = best_s;
            for sh in best_s.saturating_sub(6)..=smax.min(best_s + 6) {
                let en: f64 = carry
                    .iter()
                    .map(|&s| f64::from(e[(4 * s + best_ph) * g + sh]))
                    .sum();
                if en > best_e {
                    best_e = en;
                    refined = sh;
                }
            }
            best_s = refined;
        }
    }
    let mut fr = Vec::new();
    let mut s = best_fo;
    while s + 2 < nsym {
        let mut f = Frame {
            start_sec: (best_ph as f64 * hop + s as f64 * nsps) / fs,
            sync: ratio(4 * s + best_ph, best_s, 0),
            ..Frame::default()
        };
        for j in 0..2 {
            let h = 4 * (s + 1 + j) + best_ph;
            let mut bk = -1i32;
            let (mut mx, mut second) = (0.0, 0.0);
            for k in 0..TONES {
                let v = ratio(h, best_s, k);
                if v > mx {
                    second = mx;
                    mx = v;
                    bk = k as i32;
                } else if v > second {
                    second = v;
                }
            }
            f.c[j] = bk - 1;
            f.conf[j] = mx / second.max(1e-9);
        }
        let rd = ratio(4 * (s + 1) + best_ph, best_s, 0);
        f.good = f.sync >= 5.0 && rd < 0.5 * f.sync && f.c[0] >= 0 && f.c[1] >= 0;
        fr.push(f);
        s += 3;
    }
    let frame_sec = 3.0 * nsps / fs;
    let pings = group_pings(&fr, frame_sec);
    if pings.is_empty() {
        return None;
    }
    let mut out = Block::default();
    let ngood = fr.iter().filter(|f| f.good).count();
    if ngood >= 6 {
        let (mut best_p, mut best_agree) = (0usize, 0.0);
        let mut best_text = String::new();
        for p in (2..=60).step_by(2) {
            let mut fold = vec![0f64; p * DATA];
            let mut cnt = vec![0usize; p];
            for (fi, f) in fr.iter().enumerate() {
                if !f.good {
                    continue;
                }
                let s = best_fo + 3 * fi;
                for q in 0..2 {
                    let pos = (2 * fi + q) % p;
                    let h = 4 * (s + 1 + q) + best_ph;
                    for k in 1..TONES {
                        fold[pos * DATA + k - 1] += (ratio(h, best_s, k) - 1.0).max(0.0);
                    }
                    cnt[pos] += 1;
                }
            }
            let mut agree = 0.0;
            let mut filled = 0;
            let mut t = String::new();
            for pos in 0..p {
                if cnt[pos] < 2 {
                    t.push('_');
                    continue;
                }
                let v = &fold[pos * DATA..(pos + 1) * DATA];
                let (mut bk, mut mx, mut sum) = (0, 0.0, 0.0);
                for (k, &vk) in v.iter().enumerate() {
                    sum += vk;
                    if vk > mx {
                        mx = vk;
                        bk = k;
                    }
                }
                agree += mx / sum.max(1e-9);
                filled += 1;
                t.push(SET[bk] as char);
            }
            if filled < p / 2 {
                continue;
            }
            let score = agree / p as f64;
            if score > best_agree * 1.02 {
                best_agree = score;
                best_p = p;
                best_text = t;
            }
        }
        if best_p > 0 && best_agree > 0.35 {
            out.period = best_p;
            out.averaged = best_text;
        }
    }
    out.pings = pings;
    out.freq_offset_hz = grid_lo + best_s as f64 * fine - SYNC_HZ;
    out.score = best_score;
    let goods: Vec<f64> = fr.iter().filter(|f| f.good).map(|f| f.sync).collect();
    out.good_frames = goods.len();
    out.snr_db = if goods.is_empty() {
        0.0
    } else {
        10.0 * (goods.iter().sum::<f64>() / goods.len() as f64 - 1.0)
            .max(1e-6)
            .log10()
    };
    out.frames = fr;
    Some(out)
}

/// Streaming decoder: windows of 6 s every 3 s; each window hands over the frames that start in its middle 3 s.
pub struct Jt6mDecoder {
    fs: f64,
    buf: Vec<f32>,
    base: u64,
    frame_to: f64,
    offset: f64,
    pend: Vec<Frame>,
    out: Vec<Ping>,
    /// The last window that gave a folded message.
    pub last: Option<Block>,
}

impl Jt6mDecoder {
    pub fn new(fs: f64) -> Self {
        Jt6mDecoder {
            fs,
            buf: Vec::new(),
            base: 0,
            frame_to: -1.0,
            offset: 0.0,
            pend: Vec::new(),
            out: Vec::new(),
            last: None,
        }
    }
    pub fn reset(&mut self) {
        *self = Jt6mDecoder::new(self.fs);
    }
    pub fn take(&mut self) -> Vec<Ping> {
        std::mem::take(&mut self.out)
    }
    pub fn feed(&mut self, x: &[f32]) {
        self.buf.extend_from_slice(x);
        self.analyse(false);
    }
    /// Decodes what is buffered (end of a recording).
    pub fn flush(&mut self) {
        self.analyse(true);
    }

    fn close_pings(&mut self, all: bool) {
        let last_good = self.pend.iter().rposition(|f| f.good);
        let Some(lg) = last_good else {
            if self.pend.len() > 8 {
                let n = self.pend.len() - 4;
                self.pend.drain(..n);
            }
            return;
        };
        let (Some(back), Some(front)) = (self.pend.last(), self.pend.first()) else {
            return;
        };
        if !all
            && back.start_sec - self.pend[lg].start_sec < 3.5 * FRAME_SEC
            && back.start_sec - front.start_sec < 10.0
        {
            return;
        }
        for mut p in group_pings(&self.pend, FRAME_SEC) {
            p.freq_offset_hz = self.offset;
            self.out.push(p);
        }
        self.pend.clear();
    }

    fn analyse(&mut self, flush: bool) {
        let fs = self.fs;
        let win = (6.0 * fs) as usize;
        let step = (3.0 * fs) as usize;
        while self.buf.len() >= win || (flush && !self.buf.is_empty()) {
            let n = win.min(self.buf.len());
            let fin = flush && self.buf.len() <= win;
            let t0 = self.base as f64 / fs;
            let lo = if self.base == 0 { 0.0 } else { 1.5 };
            let hi = if fin { 1e9 } else { 4.5 };
            let res = if n > (0.7 * fs) as usize {
                decode_block(&self.buf[..n], fs, 200.0)
            } else {
                None
            };
            if let Some(b) = res {
                self.offset = b.freq_offset_hz;
                for f in &b.frames {
                    if f.start_sec < lo || f.start_sec >= hi {
                        continue;
                    }
                    let mut f = f.clone();
                    f.start_sec += t0;
                    if f.start_sec < self.frame_to {
                        continue;
                    }
                    self.frame_to = f.start_sec + 0.5 * FRAME_SEC;
                    self.pend.push(f);
                    self.close_pings(false);
                }
                if !b.averaged.is_empty() {
                    self.last = Some(b);
                }
            } else {
                self.close_pings(true);
            }
            if fin {
                self.base += self.buf.len() as u64;
                self.buf.clear();
                break;
            }
            self.buf.drain(..step.min(self.buf.len()));
            self.base += step as u64;
        }
        if flush {
            self.close_pings(true);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::testutil::*;
    const FS: f64 = 12000.0;

    fn cyclic_contains(s: &str, w: &str) -> bool {
        !s.is_empty() && format!("{s}{s}").contains(w)
    }

    #[test]
    fn tone_plan_and_round_trip() {
        assert!((tone_hz(-1) - 1076.66).abs() < 0.01 && (tone_hz(42) - 2002.59).abs() < 0.01);
        assert_eq!(message("K1JT W9XYZ 26"), "K1JT W9XYZ 26 ");
        assert_eq!(message("AB"), "AB  ");
        for (off, drift) in [(0.0, 0.0), (-150.0, 0.0), (120.0, 0.0), (40.0, 2.0)] {
            let x = generate("K1JT W9XYZ 26", FS, 4.0, off, 0.5, 0.0, drift);
            let b = decode_block(&x, FS, 200.0).expect("decode");
            let t: String = b.pings.iter().map(|p| p.text.clone()).collect();
            assert!(t.contains("W9XYZ") && t.contains("K1JT"), "{off}: {t}");
            assert!(
                (b.freq_offset_hz - (off + drift * 2.0)).abs() <= 10.0,
                "{off}: {}",
                b.freq_offset_hz
            );
            assert!(
                b.period == 14 && cyclic_contains(&b.averaged, "K1JT W9XYZ 26 "),
                "{} {}",
                b.period,
                b.averaged
            );
        }
    }

    #[test]
    fn noise_sweep() {
        for (snr, need) in [(4.0, 4), (0.0, 3)] {
            let mut ok = 0;
            for seed in 0..4 {
                let mut x = generate("K1JT W9XYZ 26", FS, 3.0, 0.0, 0.5, 0.0, 0.0);
                add_noise_snr(&mut x, FS, snr, 2500.0, seed + 1, 0.125);
                if let Some(b) = decode_block(&x, FS, 200.0) {
                    let all: String = b.pings.iter().map(|p| p.text.clone()).collect();
                    if (all.contains("W9XYZ") && all.contains("K1JT"))
                        || (b.period == 14 && cyclic_contains(&b.averaged, "K1JT W9XYZ"))
                    {
                        ok += 1;
                    }
                }
            }
            assert!(ok >= need, "{snr} dB: {ok} of 4");
        }
    }

    #[test]
    fn streaming_ping_and_noise() {
        let mut s = noise_only((20.0 * FS) as usize, 0.10, 5);
        let at = 5.6;
        let p = generate("K1JT W9XYZ 26", FS, 1.0, -50.0, 0.5, 0.0, 0.0);
        let a = (at * FS) as usize;
        for (i, v) in p.iter().enumerate() {
            s[a + i] += v;
        }
        let mut d = Jt6mDecoder::new(FS);
        for c in s.chunks(777) {
            d.feed(c);
        }
        d.flush();
        let r = d.take();
        assert!(!r.is_empty() && r.len() <= 2, "{r:?}");
        let all: String = r.iter().map(|p| p.text.clone()).collect();
        assert!(all.contains("W9XYZ"), "{all}");
        assert!(
            (r[0].start_sec - at).abs() < 0.2 && (r[0].freq_offset_hz + 50.0).abs() < 10.0,
            "{r:?}"
        );
        let mut d = Jt6mDecoder::new(FS);
        d.feed(&noise_only((40.0 * FS) as usize, 0.12, 9));
        d.flush();
        assert!(d.take().is_empty());
        let cw: Vec<f32> = (0..(6.0 * FS) as usize)
            .map(|i| (0.5 * (2.0 * PI * tone_hz(-1) * i as f64 / FS).sin()) as f32)
            .collect();
        assert!(decode_block(&cw, FS, 200.0).is_none());
    }
}
