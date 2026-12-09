// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The KAAL beacon, ported from `core/src/kaal/kaal_beacon.cpp`: the station identity frame (callsign, position, grid, power, text up to 100
//! characters) and its side channel: BPSK 1000 sym/s, RRC 0.35, +4500 Hz from the voice channel, a rate 1/4 K = 7 convolutional code
//! (171 133 165 117 octal), a 64-symbol sync word in front. Header-only frames carry 170 bits (CRC-16), full frames add the text (CRC-32).

use num_complex::{Complex32, Complex64};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const HEADER_BITS: usize = 170;
pub const MAX_TEXT: usize = 100;
pub const OFFSET_HZ: f64 = 4500.0;
pub const SYM_RATE: f64 = 1000.0;
/// 39 characters coded base 40 (as in the C++; code 39 has no character and decodes as `?`).
const ALPHABET: &[u8; 39] = b" 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ/-";
const GRID_BITS: usize = 25;
const HDR_FIELD_BITS: usize = 4 + 4 + 48 + 24 + 25 + 8 + 8 + GRID_BITS + 8;
const CODE_G: [u32; 4] = [0o171, 0o133, 0o165, 0o117];
const K: usize = 7;
const SYNC_LEN: usize = 64;
const SLICE_BETA: f64 = 0.35;
const SLICE_SPAN: usize = 8;
const SYNC_HDR: u64 = 0xdec9_5176_68db_6b8b;
const SYNC_FULL: u64 = 0x936d_ae59_fb6c_4644;

#[derive(Clone, Debug, PartialEq)]
pub struct BeaconFields {
    pub callsign: String,
    pub grid: String,
    pub lat: f64,
    pub lon: f64,
    pub power_dbm: f64,
    pub link_quality: u8,
    pub version: u8,
    pub frame_type: u8,
}

impl Default for BeaconFields {
    fn default() -> Self {
        BeaconFields {
            callsign: String::new(),
            grid: String::new(),
            lat: 0.0,
            lon: 0.0,
            power_dbm: 0.0,
            link_quality: 0,
            version: 1,
            frame_type: 1,
        }
    }
}

fn crc16_bits(bits: &[u8]) -> u16 {
    let mut crc: u32 = 0xFFFF;
    for &b in bits {
        let top = (crc >> 15) & 1;
        crc = (crc << 1) & 0xFFFF;
        if top ^ u32::from(b & 1) != 0 {
            crc ^= 0x1021;
        }
    }
    crc as u16
}

fn crc32(d: &[u8]) -> u32 {
    let mut c = 0xFFFF_FFFFu32;
    for &b in d {
        c ^= u32::from(b);
        for _ in 0..8 {
            c = (c >> 1) ^ (0xEDB8_8320 & 0u32.wrapping_sub(c & 1));
        }
    }
    !c
}

fn put(out: &mut Vec<u8>, v: u64, n: usize) {
    for i in 0..n {
        out.push(((v >> (n - 1 - i)) & 1) as u8);
    }
}

fn get(b: &[u8], pos: &mut usize, n: usize) -> u64 {
    let mut v = 0u64;
    for i in 0..n {
        v = (v << 1) | u64::from(b.get(*pos + i).copied().unwrap_or(0) & 1);
    }
    *pos += n;
    v
}

fn sgn(v: u64, n: usize) -> i64 {
    if v >= 1 << (n - 1) {
        v as i64 - (1i64 << n)
    } else {
        v as i64
    }
}

fn enc_call(cs: &str) -> Option<u64> {
    if cs.len() > 9 {
        return None;
    }
    let mut s: Vec<u8> = cs.to_ascii_uppercase().into_bytes();
    s.resize(9, b' ');
    let mut v = 0u64;
    for c in s {
        v = v * 40 + ALPHABET.iter().position(|&a| a == c)? as u64;
    }
    Some(v)
}

fn dec_call(mut v: u64) -> String {
    let mut s = [b' '; 9];
    for i in (0..9).rev() {
        s[i] = ALPHABET.get((v % 40) as usize).copied().unwrap_or(b'?');
        v /= 40;
    }
    String::from_utf8_lossy(&s).trim_end().to_string()
}

fn enc_grid(g: &str) -> Option<u64> {
    let b = g.as_bytes();
    if b.len() != 6 {
        return None;
    }
    let f1 = b[0].to_ascii_uppercase().checked_sub(b'A')?;
    let f2 = b[1].to_ascii_uppercase().checked_sub(b'A')?;
    if !b[2].is_ascii_digit() || !b[3].is_ascii_digit() {
        return None;
    }
    let (d1, d2) = (b[2] - b'0', b[3] - b'0');
    let s1 = b[4].to_ascii_lowercase().checked_sub(b'a')?;
    let s2 = b[5].to_ascii_lowercase().checked_sub(b'a')?;
    if f1 >= 18 || f2 >= 18 || s1 >= 24 || s2 >= 24 {
        return None;
    }
    Some(
        ((((u64::from(f1) * 18 + u64::from(f2)) * 10 + u64::from(d1)) * 10 + u64::from(d2)) * 24
            + u64::from(s1))
            * 24
            + u64::from(s2),
    )
}

fn dec_grid(mut v: u64) -> Option<String> {
    let s2 = (v % 24) as u8;
    v /= 24;
    let s1 = (v % 24) as u8;
    v /= 24;
    let d2 = (v % 10) as u8;
    v /= 10;
    let d1 = (v % 10) as u8;
    v /= 10;
    let (f2, f1) = ((v % 18) as u8, v / 18);
    if f1 >= 18 {
        return None;
    }
    Some(
        String::from_utf8_lossy(&[
            b'A' + f1 as u8,
            b'A' + f2,
            b'0' + d1,
            b'0' + d2,
            b'a' + s1,
            b'a' + s2,
        ])
        .into_owned(),
    )
}

/// Header + (when the text is not empty) 8 bits a character + CRC-32, one bit a byte. Empty for unusable fields.
pub fn encode_bits(f: &BeaconFields, text: &str) -> Vec<u8> {
    let text = &text.as_bytes()[..text.len().min(MAX_TEXT)];
    let (Some(call), Some(grid)) = (enc_call(&f.callsign), enc_grid(&f.grid)) else {
        return Vec::new();
    };
    let ft = if !text.is_empty() && f.frame_type == 0 {
        1
    } else {
        f.frame_type
    };
    let mut b = Vec::with_capacity(HEADER_BITS + 8 * text.len() + 32);
    put(&mut b, u64::from(f.version & 15), 4);
    put(&mut b, u64::from(ft & 15), 4);
    put(&mut b, call, 48);
    put(
        &mut b,
        ((f.lat * f64::from(1 << 23) / 90.0).round_ties_even() as i64 as u64) & 0xFF_FFFF,
        24,
    );
    put(
        &mut b,
        ((f.lon * f64::from(1 << 24) / 180.0).round_ties_even() as i64 as u64) & 0x1FF_FFFF,
        25,
    );
    put(
        &mut b,
        ((f.power_dbm + 40.0) * 2.0)
            .round_ties_even()
            .clamp(0.0, 255.0) as u64,
        8,
    );
    put(&mut b, u64::from(f.link_quality), 8);
    put(&mut b, grid, GRID_BITS);
    put(&mut b, text.len() as u64, 8);
    let crc = crc16_bits(&b);
    put(&mut b, u64::from(crc), 16);
    if !text.is_empty() {
        for &c in text {
            put(&mut b, u64::from(c), 8);
        }
        put(&mut b, u64::from(crc32(text)), 32);
    }
    b
}

pub fn decode_bits(bits: &[u8]) -> Option<(BeaconFields, String)> {
    if bits.len() < HEADER_BITS {
        return None;
    }
    let mut p = HDR_FIELD_BITS;
    if u64::from(crc16_bits(&bits[..HDR_FIELD_BITS])) != get(bits, &mut p, 16) {
        return None;
    }
    p = 0;
    let version = get(bits, &mut p, 4) as u8;
    let frame_type = get(bits, &mut p, 4) as u8;
    let callsign = dec_call(get(bits, &mut p, 48));
    let lat = sgn(get(bits, &mut p, 24), 24) as f64 * 90.0 / f64::from(1 << 23);
    let lon = sgn(get(bits, &mut p, 25), 25) as f64 * 180.0 / f64::from(1 << 24);
    let power_dbm = -40.0 + 0.5 * get(bits, &mut p, 8) as f64;
    let link_quality = get(bits, &mut p, 8) as u8;
    let grid = dec_grid(get(bits, &mut p, GRID_BITS))?;
    let n = get(bits, &mut p, 8) as usize;
    p += 16;
    let mut text = String::new();
    if n > 0 {
        if n > MAX_TEXT || bits.len() < p + 8 * n + 32 {
            return None;
        }
        let d: Vec<u8> = (0..n)
            .map(|i| {
                let mut q = p + 8 * i;
                get(bits, &mut q, 8) as u8
            })
            .collect();
        let mut q = p + 8 * n;
        if u64::from(crc32(&d)) != get(bits, &mut q, 32) {
            return None;
        }
        text = String::from_utf8_lossy(&d).into_owned();
    }
    Some((
        BeaconFields {
            callsign,
            grid,
            lat,
            lon,
            power_dbm,
            link_quality,
            version,
            frame_type,
        },
        text,
    ))
}

fn parity(x: u32) -> u32 {
    x.count_ones() & 1
}

pub fn conv_encode(bits: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(4 * (bits.len() + K - 1));
    let mut st = 0u32;
    for i in 0..bits.len() + K - 1 {
        let u = u32::from(bits.get(i).copied().unwrap_or(0) & 1);
        let reg = (u << 6) | st;
        for g in CODE_G {
            out.push(parity(reg & g) as u8);
        }
        st = reg >> 1;
    }
    out
}

/// Soft Viterbi (4 values a step, positive = bit 0). With `n_info + 6` steps the tail ends in state 0, with fewer the best end state.
pub fn viterbi(soft: &[f32], steps: usize, n_info: usize) -> Vec<u8> {
    let steps = steps.min(soft.len() / 4);
    let mut sign = [[[0f32; 4]; 64]; 2];
    for ns in 0..64u32 {
        for b in 0..2u32 {
            let ps = ((ns << 1) & 63) | b;
            let reg = ((ns >> 5) << 6) | ps;
            for (g, poly) in CODE_G.iter().enumerate() {
                sign[b as usize][ns as usize][g] = 1.0 - 2.0 * parity(reg & poly) as f32;
            }
        }
    }
    let mut pm = [-1e30f32; 64];
    pm[0] = 0.0;
    let mut tb = vec![0u8; steps * 64];
    for t in 0..steps {
        let s = &soft[4 * t..4 * t + 4];
        let mut npm = [0f32; 64];
        for ns in 0..64 {
            let (a, b) = (&sign[0][ns], &sign[1][ns]);
            let m0 = pm[(ns << 1) & 63] + a[0] * s[0] + a[1] * s[1] + a[2] * s[2] + a[3] * s[3];
            let m1 =
                pm[((ns << 1) & 63) | 1] + b[0] * s[0] + b[1] * s[1] + b[2] * s[2] + b[3] * s[3];
            let sel = m1 > m0;
            tb[t * 64 + ns] = u8::from(sel);
            npm[ns] = if sel { m1 } else { m0 };
        }
        pm = npm;
    }
    let mut ns = 0usize;
    if steps < n_info + K - 1 {
        let mut best = -1e37f32;
        for (s, &v) in pm.iter().enumerate() {
            if v > best {
                best = v;
                ns = s;
            }
        }
    }
    let mut bits = vec![0u8; steps];
    for t in (0..steps).rev() {
        bits[t] = (ns >> 5) as u8;
        ns = ((ns << 1) & 63) | usize::from(tb[t * 64 + ns]);
    }
    bits.truncate(n_info.min(steps));
    bits
}

fn sync_word(full: bool) -> [f64; SYNC_LEN] {
    let w = if full { SYNC_FULL } else { SYNC_HDR };
    std::array::from_fn(|i| if (w >> (63 - i)) & 1 != 0 { 1.0 } else { -1.0 })
}

fn slice_rrc(sps: usize) -> Vec<f64> {
    let l = SLICE_SPAN * sps + 1;
    let b = SLICE_BETA;
    let mut t: Vec<f64> = (0..l)
        .map(|i| {
            let x = (i as f64 - (SLICE_SPAN * sps / 2) as f64) / sps as f64;
            if x.abs() < 1e-9 {
                1.0 - b + 4.0 * b / PI
            } else if (x.abs() - 1.0 / (4.0 * b)).abs() < 1e-9 {
                b / 2f64.sqrt()
                    * ((1.0 + 2.0 / PI) * (PI / (4.0 * b)).sin()
                        + (1.0 - 2.0 / PI) * (PI / (4.0 * b)).cos())
            } else {
                ((PI * x * (1.0 - b)).sin() + 4.0 * b * x * (PI * x * (1.0 + b)).cos())
                    / (PI * x * (1.0 - (4.0 * b * x).powi(2)))
            }
        })
        .collect();
    let e = t.iter().map(|v| v * v).sum::<f64>().sqrt();
    for v in t.iter_mut() {
        *v /= e;
    }
    t
}

/// One frame at `rate` (a multiple of 1000 Hz), unit RMS, already at +4500 Hz. An empty text gives a header-only frame.
pub fn modulate(f: &BeaconFields, text: &str, rate: f64) -> Vec<Complex32> {
    let mut f = f.clone();
    f.frame_type = if text.is_empty() {
        0
    } else if f.frame_type == 0 {
        1
    } else {
        f.frame_type
    };
    let info = encode_bits(&f, text);
    if info.is_empty() {
        return Vec::new();
    }
    let mut syms: Vec<f64> = sync_word(!text.is_empty()).to_vec();
    syms.extend(conv_encode(&info).iter().map(|&c| 1.0 - 2.0 * f64::from(c)));
    let sps = ((rate / SYM_RATE).round() as usize).max(1);
    let h = slice_rrc(sps);
    let n = syms.len() * sps + h.len() - 1;
    let mut bb = vec![0f64; n];
    for (k, s) in syms.iter().enumerate() {
        for (i, t) in h.iter().enumerate() {
            bb[k * sps + i] += s * t;
        }
    }
    let sc = 1.0 / (bb.iter().map(|v| v * v).sum::<f64>() / n as f64).sqrt();
    bb.iter()
        .enumerate()
        .map(|(i, v)| {
            let a = 2.0 * PI * OFFSET_HZ * i as f64 / rate;
            Complex32::new((v * sc * a.cos()) as f32, (v * sc * a.sin()) as f32)
        })
        .collect()
}

enum Attempt {
    Wait,
    Found,
    Dropped,
}

/// Streaming receiver of the slice at `offset_hz` (4500 Hz plus a carrier hypothesis). Decisions happen at fixed matched-filter sample counts,
/// so the result does not depend on the block size.
pub struct SliceRx {
    d: usize,
    sps_d: usize,
    h: Vec<f64>,
    c: usize,
    phase: f64,
    dphi: f64,
    xb: Vec<Complex32>,
    xb_base: u64,
    n_in: u64,
    next_m: u64,
    mf: Vec<Complex32>,
    /// Absolute index of mf[0].
    mf_base: u64,
    since: u64,
    gate: u64,
    mf_cap: usize,
    /// Decoded frames: fields, text, info bits, input sample index of the frame start.
    pub ready: VecDeque<(BeaconFields, String, Vec<u8>, u64)>,
}

impl SliceRx {
    pub fn new(rate: f64, offset_hz: f64) -> Self {
        let sps = ((rate / SYM_RATE).round() as usize).max(1);
        let d = (1..=(sps / 16).max(1))
            .rev()
            .find(|d| sps.is_multiple_of(*d))
            .unwrap_or(1);
        let sps_d = sps / d;
        let h = slice_rrc(sps);
        let c = (h.len() - 1) / 2;
        SliceRx {
            d,
            sps_d,
            c,
            h,
            phase: 0.0,
            dphi: 2.0 * PI * offset_hz / rate,
            xb: Vec::new(),
            xb_base: 0,
            n_in: 0,
            next_m: 0,
            mf: Vec::new(),
            mf_base: 0,
            since: 1 << 30,
            gate: (0.25 * rate / d as f64) as u64,
            mf_cap: (SYNC_LEN + 4 * (HEADER_BITS + 8 * MAX_TEXT + 32 + K) + 400) * (sps / d),
            ready: VecDeque::new(),
        }
    }

    pub fn feed(&mut self, x: &[Complex32]) {
        for v in x {
            let v = if v.re.is_finite() && v.im.is_finite() && v.norm_sqr() < 1e12 {
                *v
            } else {
                Complex32::new(0.0, 0.0)
            };
            self.xb
                .push(v * Complex32::new(self.phase.cos() as f32, -self.phase.sin() as f32));
            self.phase += self.dphi;
            if self.phase > 2.0 * PI {
                self.phase -= 2.0 * PI;
            }
            self.n_in += 1;
            while self.next_m * self.d as u64 + (self.c as u64) < self.n_in {
                let n0 = self.next_m as i64 * self.d as i64 - self.c as i64;
                let (mut ar, mut ai) = (0f64, 0f64);
                for (i, t) in self.h.iter().enumerate() {
                    let a = n0 + i as i64;
                    if a < 0 {
                        continue;
                    }
                    if let Some(v) = self.xb.get((a as u64 - self.xb_base) as usize) {
                        ar += f64::from(v.re) * t;
                        ai += f64::from(v.im) * t;
                    }
                }
                self.mf.push(Complex32::new(ar as f32, ai as f32));
                self.next_m += 1;
                self.since += 1;
                // attempts at fixed points of the matched-filter stream
                while self.since >= self.gate {
                    match self.attempt() {
                        Attempt::Wait => self.since = 0,
                        Attempt::Found | Attempt::Dropped => {}
                    }
                }
            }
            let keep = (self.next_m * self.d as u64).saturating_sub(self.c as u64);
            if keep > self.xb_base + 8192 {
                self.xb.drain(..(keep - self.xb_base) as usize);
                self.xb_base = keep;
            }
            if self.mf.len() > self.mf_cap + 8192 {
                let k = self.mf.len() - self.mf_cap;
                self.drop_mf(k);
            }
        }
    }

    fn drop_mf(&mut self, k: usize) {
        let k = k.min(self.mf.len());
        self.mf.drain(..k);
        self.mf_base += k as u64;
    }

    fn attempt(&mut self) -> Attempt {
        let n = self.mf.len();
        let sd = self.sps_d;
        if n < (SYNC_LEN + 4 * (HEADER_BITS + K - 1) + 8) * sd {
            return Attempt::Wait;
        }
        let mf: Vec<Complex64> = self
            .mf
            .iter()
            .map(|v| Complex64::new(f64::from(v.re), f64::from(v.im)))
            .collect();
        let mut e = vec![0f64; n + 1];
        for i in 0..n {
            e[i + 1] = e[i] + mf[i].norm_sqr();
        }
        let last = n - SYNC_LEN * sd;
        let (mut best_metric, mut best_kind, mut best_m) = (-1f64, 0usize, 0usize);
        for kind in 0..2 {
            let w = sync_word(kind == 1);
            let (mut pk, mut pm0) = (-1f64, 0usize);
            for m in 0..=last {
                let mut acc = Complex64::new(0.0, 0.0);
                for (i, wi) in w.iter().enumerate() {
                    acc += mf[m + i * sd] * *wi;
                }
                let a2 = acc.norm_sqr();
                if a2 > pk {
                    pk = a2;
                    pm0 = m;
                }
            }
            let en = (e[pm0 + SYNC_LEN * sd] - e[pm0] + 1e-30).sqrt();
            let metric = pk.sqrt() / en;
            if metric > best_metric {
                best_metric = metric;
                best_kind = kind;
                best_m = pm0;
            }
        }
        let ws = sync_word(best_kind == 1);
        let avail = (n - 1 - best_m) / sd + 1;
        let n_avail = avail.saturating_sub(SYNC_LEN);
        let (mut c1, mut c2) = (Complex64::new(0.0, 0.0), Complex64::new(0.0, 0.0));
        for (i, wi) in ws.iter().enumerate() {
            let v = mf[best_m + i * sd] * *wi;
            if i < SYNC_LEN / 2 {
                c1 += v;
            } else {
                c2 += v;
            }
        }
        let df_est = (c2 * c1.conj()).arg() / (2.0 * PI * ((SYNC_LEN / 2) as f64 / SYM_RATE));
        // Not in the C++ (whose voice receiver hands over a locked carrier): the carrier hypotheses here are 25 Hz apart, and a header-only frame
        // needs the carrier to a fraction of a hertz. The squared symbols (BPSK, so the data drops out) over the frame give it, in two steps.
        let span = (SYNC_LEN + n_avail.min(4 * (HEADER_BITS + K - 1))).min(avail);
        let sq_est = |df0: f64, lag: usize| -> f64 {
            let z: Vec<Complex64> = (0..span)
                .map(|i| {
                    let v = mf[best_m + i * sd]
                        * Complex64::from_polar(1.0, -2.0 * PI * df0 * i as f64 / SYM_RATE);
                    v * v
                })
                .collect();
            let s: Complex64 = (0..span.saturating_sub(lag))
                .map(|i| z[i + lag] * z[i].conj())
                .sum();
            df0 + s.arg() / (2.0 * 2.0 * PI * lag as f64 / SYM_RATE)
        };
        let df_sq = sq_est(sq_est(df_est, 16), 64);
        let cand = [
            0.0,
            df_est,
            df_sq,
            df_est + 1.0,
            df_est - 1.0,
            df_est + 2.0,
            df_est - 2.0,
            df_est + 3.5,
            df_est - 3.5,
            df_est + 5.0,
            df_est - 5.0,
        ];
        let passes = if best_kind == 1 { 2 } else { 1 };
        for pass in 0..passes {
            for &df0 in &cand {
                let mut df = df0;
                let rot = |df: f64, i: usize| {
                    Complex64::from_polar(1.0, -2.0 * PI * df * i as f64 / SYM_RATE)
                };
                let stat = |df: f64| {
                    let acc: Complex64 = ws
                        .iter()
                        .enumerate()
                        .map(|(i, wi)| mf[best_m + i * sd] * rot(df, i) * *wi)
                        .sum();
                    Complex64::from_polar(1.0, -acc.arg())
                };
                let mut ph = stat(df);
                let soft_at = |df: f64, ph: Complex64, i: usize| -> f32 {
                    mf.get(best_m + (SYNC_LEN + i) * sd)
                        .map_or(0.0, |v| (v * rot(df, SYNC_LEN + i) * ph).re as f32)
                };
                let mut refined = false;
                if pass == 1 && n_avail >= 4 * HEADER_BITS + 80 {
                    let rh: Vec<f32> = (0..4 * (HEADER_BITS + 40))
                        .map(|i| soft_at(df, ph, i))
                        .collect();
                    let hb = viterbi(&rh, HEADER_BITS + 40, HEADER_BITS + 40);
                    let mut pp = HDR_FIELD_BITS;
                    if u64::from(crc16_bits(&hb[..HDR_FIELD_BITS])) == get(&hb, &mut pp, 16) {
                        let coded = conv_encode(&hb[..HEADER_BITS]);
                        let m = SYNC_LEN + 4 * HEADER_BITS;
                        let z: Vec<Complex64> = (0..m)
                            .map(|i| {
                                let sym = if i < SYNC_LEN {
                                    ws[i]
                                } else {
                                    1.0 - 2.0 * f64::from(coded[i - SYNC_LEN])
                                };
                                mf[best_m + i * sd] * rot(df, i) * sym
                            })
                            .collect();
                        const L: usize = 128;
                        let s: Complex64 = (0..m - L).map(|i| z[i + L] * z[i].conj()).sum();
                        df += s.arg() / (2.0 * PI * L as f64 / SYM_RATE);
                        ph = stat(df);
                        refined = true;
                    }
                }
                if pass == 1 && !refined {
                    continue;
                }
                let mut n_info = HEADER_BITS;
                if best_kind == 1 {
                    let probe = HEADER_BITS + 40;
                    if n_avail < 4 * probe {
                        return Attempt::Wait;
                    }
                    let r: Vec<f32> = (0..4 * probe).map(|i| soft_at(df, ph, i)).collect();
                    let pb = viterbi(&r, probe, probe);
                    let tn = pb[146..154]
                        .iter()
                        .fold(0usize, |a, &b| (a << 1) | usize::from(b));
                    if tn > MAX_TEXT {
                        continue;
                    }
                    n_info = HEADER_BITS + if tn > 0 { 8 * tn + 32 } else { 0 };
                }
                let steps = n_info + K - 1;
                let need = 4 * steps;
                if n_avail < need {
                    return Attempt::Wait;
                }
                let r: Vec<f32> = (0..need).map(|i| soft_at(df, ph, i)).collect();
                let bits = viterbi(&r, steps, n_info);
                if let Some((f, t)) = decode_bits(&bits) {
                    if self.ready.len() < 16 {
                        let at = (self.mf_base + best_m as u64) * self.d as u64;
                        self.ready.push_back((f, t, bits, at));
                    }
                    self.drop_mf(best_m + (SYNC_LEN + need) * sd);
                    return Attempt::Found;
                }
            }
        }
        self.drop_mf(best_m + SYNC_LEN * sd);
        Attempt::Dropped
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bits_round_trip() {
        let f = BeaconFields {
            callsign: "LY2ABC/P".into(),
            grid: "KO24pq".into(),
            lat: 54.687,
            lon: 25.279,
            power_dbm: 20.0,
            link_quality: 7,
            ..BeaconFields::default()
        };
        let (g, t) = decode_bits(&encode_bits(&f, "hello")).unwrap();
        assert_eq!(
            (g.callsign.as_str(), g.grid.as_str(), t.as_str()),
            ("LY2ABC/P", "KO24pq", "hello")
        );
        assert!((g.lat - 54.687).abs() < 1e-4 && (g.lon - 25.279).abs() < 1e-4);
        assert_eq!(encode_bits(&f, "").len(), HEADER_BITS);
        assert!(
            encode_bits(
                &BeaconFields {
                    grid: "XX".into(),
                    ..f.clone()
                },
                ""
            )
            .is_empty()
        );
        let coded = conv_encode(&encode_bits(&f, ""));
        let soft: Vec<f32> = coded
            .iter()
            .map(|&c| if c == 0 { 1.0 } else { -1.0 })
            .collect();
        assert_eq!(
            decode_bits(&viterbi(&soft, HEADER_BITS + 6, HEADER_BITS)).map(|x| x.0),
            Some(g)
        );
    }
}
