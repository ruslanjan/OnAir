// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Sub-audible tones: the CTCSS tone list, the DCS (Digital Coded Squelch) Golay word, and the reader of one channel's
//! tone or code (a port of `tones_proto.cpp` and `chv_subtone.cpp`). The receiver's squelch never depends on it: a signal
//! without a tone is heard as usual.

use std::f64::consts::PI;

/// The 50 CTCSS tones (Hz).
pub const CTCSS: [f64; 50] = [
    67.0, 69.3, 71.9, 74.4, 77.0, 79.7, 82.5, 85.4, 88.5, 91.5, 94.8, 97.4, 100.0, 103.5, 107.2,
    110.9, 114.8, 118.8, 123.0, 127.3, 131.8, 136.5, 141.3, 146.2, 151.4, 156.7, 159.8, 162.2,
    165.5, 167.9, 171.3, 173.8, 177.3, 179.9, 183.5, 186.2, 189.9, 192.8, 196.6, 199.5, 203.5,
    206.5, 210.7, 218.1, 225.7, 229.1, 233.6, 241.8, 250.3, 254.1,
];

const STD_CODES: [u16; 83] = [
    23, 25, 26, 31, 32, 43, 47, 51, 54, 65, 71, 72, 73, 74, 114, 115, 116, 125, 131, 132, 134, 143,
    152, 155, 156, 162, 165, 172, 174, 205, 223, 226, 243, 244, 245, 251, 261, 263, 265, 271, 306,
    311, 315, 331, 343, 346, 351, 364, 365, 371, 411, 412, 413, 423, 431, 432, 445, 464, 465, 466,
    503, 506, 516, 532, 546, 565, 606, 612, 624, 627, 631, 632, 654, 662, 664, 703, 712, 723, 731,
    732, 734, 743, 754,
];

/// DCS bit rate.
pub const DCS_BAUD: f64 = 134.4;
const GOLAY: u32 = 0xC75;
const MASK23: u32 = 0x7F_FFFF;

/// The nearest CTCSS tone index within 1.2 Hz.
pub fn ctcss_index(hz: f64) -> Option<usize> {
    CTCSS
        .iter()
        .enumerate()
        .filter(|(_, f)| (**f - hz).abs() < 1.2)
        .min_by(|a, b| (a.1 - hz).abs().total_cmp(&(b.1 - hz).abs()))
        .map(|(i, _)| i)
}

fn golay_rem(mut v: u32) -> u32 {
    for i in (11..=22).rev() {
        if (v >> i) & 1 != 0 {
            v ^= GOLAY << (i - 11);
        }
    }
    v
}

fn octal_value(mut code: u32) -> u32 {
    let (mut v, mut mul) = (0, 1);
    for _ in 0..3 {
        v += (code % 10) * mul;
        mul *= 8;
        code /= 10;
    }
    v & 0x1FF
}

fn octal_written(v: u32) -> u16 {
    (((v >> 6) & 7) * 100 + ((v >> 3) & 7) * 10 + (v & 7)) as u16
}

fn rotl(w: u32, r: u32) -> u32 {
    if r == 0 {
        w
    } else {
        ((w << r) | (w >> (23 - r))) & MASK23
    }
}

/// The 23-bit word of a code as written (23 is octal 023); bit i is the i-th bit on the air.
pub fn dcs_word(code: u16) -> u32 {
    let data = 0x800 | octal_value(code as u32);
    data | (golay_rem(data << 11) << 12)
}

fn dcs_valid(w: u32) -> Option<u16> {
    let w = w & MASK23;
    let data = w & 0xFFF;
    let par = (w >> 12) & 0x7FF;
    if data >> 9 != 4 || golay_rem((data << 11) | par) != 0 {
        return None;
    }
    Some(octal_written(data & 0x1FF))
}

fn dcs_standard(code: u16) -> bool {
    STD_CODES.binary_search(&code).is_ok()
}

/// A decoded DCS word: the code and its polarity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DcsHit {
    pub code: u16,
    pub inverted: bool,
}

/// All 23 rotations and both polarities of a received word; the best reading (normal polarity first, then a standard code).
pub fn dcs_decode(w: u32) -> Option<DcsHit> {
    let w = w & MASK23;
    let mut best: Option<(i32, DcsHit)> = None;
    for r in 0..23 {
        for inv in [false, true] {
            let x = if inv { !w & MASK23 } else { w };
            if let Some(code) = dcs_valid(rotl(x, r)) {
                let s = if inv { 0 } else { 2 } + i32::from(dcs_standard(code));
                if best.is_none_or(|(bs, _)| s > bs) {
                    best = Some((
                        s,
                        DcsHit {
                            code,
                            inverted: inv,
                        },
                    ));
                }
            }
        }
    }
    best.map(|b| b.1)
}

/// "88.5 Hz", "D023N", or "" for none.
pub fn tone_label(t: &SubTone) -> String {
    if let Some(i) = t.ctcss {
        return format!("{:.1} Hz", CTCSS[i]);
    }
    if let Some(d) = t.dcs {
        return format!("D{:03}{}", d.code, if d.inverted { 'I' } else { 'N' });
    }
    String::new()
}

/// The tone of a channel.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SubTone {
    pub ctcss: Option<usize>,
    pub dcs: Option<DcsHit>,
}

impl SubTone {
    pub fn any(&self) -> bool {
        self.ctcss.is_some() || self.dcs.is_some()
    }
}

const WIN: usize = 1000;
const HOP: usize = 250;
const DCS_BITS: usize = 69;

/// Reads the CTCSS tone or DCS code under the voice. Input: the discriminator audio at 48 kHz (1.0 = 5 kHz).
pub struct SubToneReader {
    buf: Vec<f32>,
    pos: usize,
    filled: usize,
    since_hop: usize,
    t: SubTone,
    bq: [[f64; 2]; 2],
    coef: [f64; 5],
    dec: usize,
    han: Vec<f32>,
    ctcss_pend: Option<usize>,
    ctcss_run: u32,
    ctcss_miss: u32,
    dcs_pend: Option<DcsHit>,
    dcs_run: u32,
    dcs_miss: u32,
    w: Vec<f32>,
}

impl Default for SubToneReader {
    fn default() -> Self {
        Self::new()
    }
}

impl SubToneReader {
    pub fn new() -> Self {
        let w0 = 2.0 * PI * 250.0 / 48000.0;
        let al = w0.sin() / (2.0 * std::f64::consts::FRAC_1_SQRT_2);
        let a0 = 1.0 + al;
        let coef = [
            (1.0 - w0.cos()) / 2.0 / a0,
            (1.0 - w0.cos()) / a0,
            -2.0 * w0.cos() / a0,
            (1.0 - al) / a0,
            0.0,
        ];
        let han = (0..WIN)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / (WIN - 1) as f64).cos()) as f32)
            .collect();
        SubToneReader {
            buf: vec![0.0; WIN],
            pos: 0,
            filled: 0,
            since_hop: 0,
            t: SubTone::default(),
            bq: [[0.0; 2]; 2],
            coef,
            dec: 0,
            han,
            ctcss_pend: None,
            ctcss_run: 0,
            ctcss_miss: 0,
            dcs_pend: None,
            dcs_run: 0,
            dcs_miss: 0,
            w: vec![0.0; WIN],
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    pub fn tone(&self) -> SubTone {
        self.t
    }

    /// One discriminator sample at 48 kHz.
    pub fn push48k(&mut self, x: f32) {
        let [b0, b1, a1, a2, _] = self.coef;
        let mut v = if x.is_finite() { x as f64 } else { 0.0 };
        for s in &mut self.bq {
            let y = b0 * v + s[0];
            s[0] = b1 * v - a1 * y + s[1];
            s[1] = b0 * v - a2 * y;
            v = y;
        }
        self.dec += 1;
        if self.dec >= 48 {
            self.dec = 0;
            self.push1k(v as f32);
        }
    }

    fn push1k(&mut self, x: f32) {
        self.buf[self.pos] = x;
        self.pos = (self.pos + 1) % WIN;
        self.filled = (self.filled + 1).min(WIN);
        self.since_hop += 1;
        if self.since_hop >= HOP {
            self.since_hop = 0;
            if self.filled >= WIN {
                for i in 0..WIN {
                    self.w[i] = self.buf[(self.pos + i) % WIN];
                }
                self.dcs_hop();
                self.ctcss_hop();
            }
        }
    }

    fn ctcss_hop(&mut self) {
        let w = &self.w;
        let mean = w.iter().map(|&v| v as f64).sum::<f64>() / WIN as f64;
        let mut p = [0f64; 50];
        let mut total = 0.0;
        for (k, pk) in p.iter_mut().enumerate() {
            let c = 2.0 * (2.0 * PI * CTCSS[k] / 1000.0).cos();
            let (mut s1, mut s2) = (0.0, 0.0);
            for i in 0..WIN {
                let s = (w[i] as f64 - mean) * self.han[i] as f64 + c * s1 - s2;
                s2 = s1;
                s1 = s;
            }
            *pk = s1 * s1 + s2 * s2 - c * s1 * s2;
            total += *pk;
        }
        let top = (0..50).max_by(|&a, &b| p[a].total_cmp(&p[b])).unwrap_or(0);
        let second = (0..50)
            .filter(|&k| (CTCSS[k] - CTCSS[top]).abs() > 3.5)
            .map(|k| p[k])
            .fold(0.0, f64::max);
        let avg = total / 50.0;
        let amp = p[top].max(0.0).sqrt() * 4.0 / WIN as f64;
        let good =
            self.t.dcs.is_none() && p[top] > 4.0 * second && p[top] > 8.0 * avg && amp > 0.003;
        if good {
            self.ctcss_miss = 0;
            if self.ctcss_pend == Some(top) {
                self.ctcss_run += 1;
            } else {
                self.ctcss_pend = Some(top);
                self.ctcss_run = 1;
            }
            if self.ctcss_run >= 2 && self.t.ctcss != Some(top) {
                self.t = SubTone {
                    ctcss: Some(top),
                    dcs: None,
                };
                self.dcs_run = 0;
                self.dcs_pend = None;
            }
        } else {
            self.ctcss_run = 0;
            self.ctcss_pend = None;
            if self.t.ctcss.is_some() {
                self.ctcss_miss += 1;
                if self.ctcss_miss >= 6 {
                    self.t.ctcss = None;
                    self.ctcss_miss = 0;
                }
            }
        }
    }

    fn dcs_hop(&mut self) {
        let w = &self.w;
        let n = WIN;
        let sps = 1000.0 / DCS_BAUD;
        let last = (n - 1) as f64;
        let mut best: Option<(usize, DcsHit)> = None;
        let mut ph = 0.0;
        while ph < sps {
            let mut v = [0f64; DCS_BITS];
            let (mut lo, mut hi) = (1e9f64, -1e9f64);
            for (k, vk) in v.iter_mut().enumerate() {
                let pos = last - (DCS_BITS as f64 - 0.5 - k as f64) * sps - ph;
                let i0 = pos.floor();
                if i0 < 0.0 || i0 as usize + 1 >= n {
                    continue;
                }
                let i0u = i0 as usize;
                let fr = pos - i0;
                *vk = w[i0u] as f64 * (1.0 - fr) + w[i0u + 1] as f64 * fr;
                lo = lo.min(*vk);
                hi = hi.max(*vk);
            }
            ph += 0.5;
            if hi - lo < 0.02 {
                continue;
            }
            let thr = (hi + lo) / 2.0;
            let b: Vec<u8> = v.iter().map(|&x| u8::from(x > thr)).collect();
            let mis = (0..DCS_BITS - 23).filter(|&k| b[k] != b[k + 23]).count();
            if mis > 4 {
                continue;
            }
            let mut word = 0u32;
            for k in 0..23 {
                if b[k] + b[k + 23] + b[k + 46] >= 2 {
                    word |= 1 << k;
                }
            }
            if let Some(h) = dcs_decode(word)
                && best.is_none_or(|(bm, _)| mis < bm)
            {
                best = Some((mis, h));
            }
        }
        if let Some((_, h)) = best {
            self.dcs_miss = 0;
            if self.dcs_pend == Some(h) {
                self.dcs_run += 1;
            } else {
                self.dcs_pend = Some(h);
                self.dcs_run = 1;
            }
            if self.dcs_run >= 2 {
                self.t = SubTone {
                    ctcss: None,
                    dcs: Some(h),
                };
                self.ctcss_run = 0;
                self.ctcss_pend = None;
            }
        } else {
            self.dcs_run = 0;
            self.dcs_pend = None;
            if self.t.dcs.is_some() {
                self.dcs_miss += 1;
                if self.dcs_miss >= 6 {
                    self.t.dcs = None;
                    self.dcs_miss = 0;
                }
            }
        }
    }
}

/// DCS audio for a generator: NRZ at 134.4 bit/s, inverted when asked, low-passed by the caller's FM path (amplitude `amp`).
pub fn dcs_audio(code: u16, inverted: bool, rate: f64, n: usize, amp: f32) -> Vec<f32> {
    let w = dcs_word(code);
    let mut out = Vec::with_capacity(n);
    let mut lp = 0f32;
    let a = (1.0 - (-2.0 * PI * 300.0 / rate).exp()) as f32;
    for i in 0..n {
        let bit_idx = ((i as f64) * DCS_BAUD / rate) as u64 % 23;
        let mut b = (w >> bit_idx) & 1 != 0;
        if inverted {
            b = !b;
        }
        let v = if b { amp } else { -amp };
        lp += a * (v - lp);
        out.push(lp);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dcs_words() {
        for &c in &STD_CODES {
            let w = dcs_word(c);
            assert_eq!(dcs_valid(w), Some(c));
            let h = dcs_decode(rotl(w, 7)).unwrap();
            assert!(h.code == c || !h.inverted);
        }
        assert_eq!(
            dcs_decode(dcs_word(23)).unwrap(),
            DcsHit {
                code: 23,
                inverted: false
            }
        );
        assert!(dcs_decode(0).is_none());
    }

    fn read(audio: impl Fn(usize) -> f32) -> SubTone {
        let mut r = SubToneReader::new();
        for i in 0..48000 * 3 {
            r.push48k(audio(i));
        }
        r.tone()
    }

    #[test]
    fn reader_ctcss_and_dcs() {
        let t = read(|i| {
            0.08 * (2.0 * PI * 88.5 * i as f64 / 48000.0).sin() as f32
                + 0.3 * (2.0 * PI * 1000.0 * i as f64 / 48000.0).sin() as f32
        });
        assert_eq!(t.ctcss, ctcss_index(88.5));
        let a = dcs_audio(754, true, 48000.0, 48000 * 3, 0.1);
        let t = read(|i| a[i]);
        let d = t.dcs.expect("dcs");
        // 754I reads as itself or as its normal-polarity alias
        assert!(
            d == DcsHit {
                code: 754,
                inverted: true
            } || !d.inverted,
            "{d:?}"
        );
        let t = read(|_| 0.0);
        assert!(!t.any());
    }
}
