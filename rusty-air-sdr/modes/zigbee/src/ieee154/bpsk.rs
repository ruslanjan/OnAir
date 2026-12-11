// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! IEEE 802.15.4 sub-GHz BPSK PHY (868 MHz channel 0: 300 kchip/s, 20 kbit/s; 902 - 928 MHz channels 1 - 10: 600 kchip/s,
//! 40 kbit/s). Every PSDU bit is differentially encoded (R_n = E_n xor R_{n-1}) and spread by the 15-chip m-sequence
//! 111101011001000 (a 1 sends the inverse); the chips are BPSK with a raised-cosine pulse (roll-off 1). PPDU: 32 zero bits of
//! preamble, SFD 0xA7, PHR (7-bit length), PSDU with the CRC-16 FCS, every octet LSB first. Port of core/src/zigbee/zigbee_bpsk.cpp,
//! with a transmitter for the test signal (the C++ has none).
//!
//! The demodulator takes 4 samples per chip. Detection uses the chip-to-chip phase change against the known chip-product pattern
//! (only rotated by the carrier offset over one chip); the offset estimated from the preamble is removed before the bits are
//! despread and compared with the bit before.

use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

const SPS: i64 = 4;
const CHIPS: i64 = 15;
const BIT: i64 = SPS * CHIPS;
const SEQ0: [i32; 15] = [1, 1, 1, 1, 0, 1, 0, 1, 1, 0, 0, 1, 0, 0, 0];
const NEED_BITS: i64 = 64 + 8 + 8 + 8 * 127;
const THRESH_RUNS: i32 = 12;
const RHO: f32 = 0.55;

fn pn(k: usize) -> f32 {
    if SEQ0[k] != 0 { 1.0 } else { -1.0 }
}
fn pp(k: usize) -> f32 {
    if k == 0 { 0.0 } else { pn(k) * pn(k - 1) }
}

/// A frame whose SFD and PHR were read (the FCS is the caller's to check).
#[derive(Clone, Debug)]
pub struct BpskFrame {
    pub psdu: Vec<u8>,
    pub rssi_db: f32,
    pub cfo_hz: f64,
    pub snr_db: f64,
    pub end_sample: i64,
}

pub struct BpskDemod {
    chip_rate: f64,
    buf: Vec<Complex32>,
    base: i64,
    g: i64,
    run: [i32; BIT as usize],
    skip: i64,
    cands: Vec<i64>,
    decoded_until: i64,
    need_at: i64,
    pub preambles: u64,
}

impl BpskDemod {
    pub fn new(chip_rate: f64) -> Self {
        BpskDemod {
            chip_rate,
            buf: Vec::new(),
            base: 0,
            g: -1,
            run: [0; BIT as usize],
            skip: 0,
            cands: Vec::new(),
            decoded_until: 0,
            need_at: 0,
            preambles: 0,
        }
    }

    fn at(&self, i: i64) -> Complex32 {
        let k = i - self.base;
        if k >= 0 && (k as usize) < self.buf.len() {
            self.buf[k as usize]
        } else {
            Complex32::new(0.0, 0.0)
        }
    }

    fn q_at(&self, s: i64) -> Option<(Complex32, f32)> {
        if s < self.base || s + SPS * (CHIPS - 1) >= self.base + self.buf.len() as i64 {
            return None;
        }
        let mut prev = self.at(s);
        let mut acc = Complex32::new(0.0, 0.0);
        let mut en = prev.norm_sqr();
        for k in 1..CHIPS as usize {
            let x = self.at(s + SPS * k as i64);
            acc += pp(k) * (x * prev.conj());
            en += x.norm_sqr();
            prev = x;
        }
        Some((acc, en))
    }

    /// One sample at 4 per chip; frames read go to `out`.
    pub fn push(&mut self, y: Complex32, out: &mut Vec<BpskFrame>) {
        self.buf.push(y);
        self.g += 1;
        let s = self.g - SPS * (CHIPS - 1);
        if s >= self.base
            && let Some((q, e)) = self.q_at(s)
        {
            let ph = s.rem_euclid(BIT) as usize;
            let hit = e > 1e-12 && q.norm() > RHO * e * (14.0 / 15.0);
            if hit {
                self.run[ph] += 1;
                if self.run[ph] >= THRESH_RUNS && s >= self.skip {
                    if self.cands.len() < 1024 {
                        self.cands.push(s);
                    }
                    self.skip = s + 16 * BIT;
                    self.preambles += 1;
                    self.run = [0; BIT as usize];
                }
            } else {
                self.run[ph] = 0;
            }
        }
        while let Some(&c) = self.cands.first() {
            if !(c + 100 * BIT < self.g && self.g >= self.need_at) {
                break;
            }
            if c < self.decoded_until {
                self.cands.remove(0);
                continue;
            }
            self.need_at = 0;
            if self.decode(c, out) && c + NEED_BITS * BIT >= self.g {
                break;
            }
            self.cands.remove(0);
        }
        let keep = self.cands.first().copied().unwrap_or(self.g) - 4 * BIT;
        if keep - self.base > 65536 {
            self.buf.drain(..(keep - self.base) as usize);
            self.base = keep;
        }
    }

    /// True when more samples are needed.
    fn decode(&mut self, s_end: i64, out: &mut Vec<BpskFrame>) -> bool {
        let mut best = s_end;
        let mut best_sum = -1f32;
        for d in -2..=2 {
            let mut sum = 0f32;
            for j in 0..8 {
                if let Some((q, _)) = self.q_at(s_end + d - j * BIT) {
                    sum += q.norm();
                }
            }
            if sum > best_sum {
                best_sum = sum;
                best = s_end + d;
            }
        }
        let mut acc = Complex32::new(0.0, 0.0);
        for j in 0..8 {
            if let Some((q, _)) = self.q_at(best - j * BIT) {
                acc += q;
            }
        }
        if acc.norm() < 1e-12 {
            return false;
        }
        let phi = (acc.im as f64).atan2(acc.re as f64);
        let w = phi / SPS as f64;
        let cfo = phi * self.chip_rate / (2.0 * PI);
        let despread = |me: &Self, s: i64| {
            let mut c = Complex32::new(0.0, 0.0);
            for k in 0..CHIPS as usize {
                let a = -w * (s - best + SPS * k as i64) as f64;
                c += pn(k)
                    * me.at(s + SPS * k as i64)
                    * Complex32::new(a.cos() as f32, a.sin() as f32);
            }
            c
        };
        let mut s = best - 7 * BIT;
        let mut prev = despread(self, s);
        s += BIT;
        let (mut state, mut zeros, mut sfd, mut len, mut bit_ix) = (0, 8, 0usize, 0usize, 0usize);
        let mut bytes: Vec<u8> = Vec::new();
        const SFD_BITS: [i32; 8] = [1, 1, 1, 0, 0, 1, 0, 1];
        let (mut resid, mut nres) = (0f64, 0);
        for _ in 0..NEED_BITS + 24 {
            if s + BIT + 2 + SPS * CHIPS > self.base + self.buf.len() as i64 {
                self.need_at = if state >= 3 {
                    s + (len as i64 * 8 - bit_ix as i64 + 3) * BIT + 4 * BIT
                } else {
                    self.g + 20 * BIT
                };
                return true;
            }
            let mut c = despread(self, s);
            let cm = despread(self, s - 1);
            let cp = despread(self, s + 1);
            let mut adj = 0;
            if cm.norm() > c.norm() * 1.03 && cm.norm() >= cp.norm() {
                c = cm;
                adj = -1;
            } else if cp.norm() > c.norm() * 1.03 {
                c = cp;
                adj = 1;
            }
            s += BIT + adj;
            let z = c * prev.conj();
            prev = c;
            let bit = i32::from(z.re < 0.0);
            let mag = z.norm();
            if mag > 1e-12 {
                let cosv = (z.re.abs() / mag) as f64;
                resid += 1.0 - cosv * cosv;
                nres += 1;
            }
            match state {
                0 => {
                    if bit == 0 {
                        zeros += 1;
                        if zeros > 40 {
                            return false;
                        }
                        continue;
                    }
                    if zeros < 8 || bit != SFD_BITS[0] {
                        return false;
                    }
                    sfd = 1;
                    state = 1;
                }
                1 => {
                    if bit != SFD_BITS[sfd] {
                        return false;
                    }
                    sfd += 1;
                    if sfd == 8 {
                        state = 2;
                        bit_ix = 0;
                        len = 0;
                    }
                }
                2 => {
                    len |= (bit as usize) << bit_ix;
                    bit_ix += 1;
                    if bit_ix == 8 {
                        len &= 0x7F;
                        if len < 3 {
                            return false;
                        }
                        bytes = vec![0; len];
                        state = 3;
                        bit_ix = 0;
                    }
                }
                _ => {
                    bytes[bit_ix >> 3] |= (bit as u8) << (bit_ix & 7);
                    bit_ix += 1;
                    if bit_ix == len * 8 {
                        let (mut pw, mut np) = (0f32, 0);
                        let mut i = best - 7 * BIT;
                        while i <= best {
                            pw += self.at(i).norm_sqr();
                            np += 1;
                            i += SPS;
                        }
                        let rr = if nres > 0 { resid / nres as f64 } else { 1.0 };
                        out.push(BpskFrame {
                            psdu: std::mem::take(&mut bytes),
                            rssi_db: (10.0 * (pw as f64 / np.max(1) as f64 + 1e-20).log10()) as f32,
                            cfo_hz: cfo,
                            snr_db: if rr > 1e-6 {
                                (10.0 * (1.0 / rr).log10()).min(40.0)
                            } else {
                                40.0
                            },
                            end_sample: s,
                        });
                        self.decoded_until = s;
                        return false;
                    }
                }
            }
        }
        false
    }
}

/// The chips (+-1) of a sub-GHz BPSK PPDU: 32 zero bits, SFD 0xA7, PHR, PSDU, LSB first, differential, spread.
pub fn bpsk_chips(psdu: &[u8]) -> Vec<f32> {
    let len = psdu.len().min(127);
    let mut octets = vec![0u8; 4];
    octets.push(0xA7);
    octets.push(len as u8);
    octets.extend_from_slice(&psdu[..len]);
    let mut r = 0u8;
    let mut c = Vec::with_capacity(octets.len() * 8 * 15);
    for o in octets {
        for k in 0..8 {
            r ^= o >> k & 1;
            for &s in SEQ0.iter() {
                let chip = (s as u8) ^ r;
                c.push(if chip != 0 { 1.0 } else { -1.0 });
            }
        }
    }
    c
}

/// A raised-cosine pulse (roll-off 1) at time t in chips.
pub fn rc_pulse(t: f64) -> f64 {
    let x = t;
    if x.abs() < 1e-9 {
        return 1.0;
    }
    if (x.abs() - 0.5).abs() < 1e-9 {
        return (PI * x).sin() / (PI * x) * PI / 4.0;
    }
    let sinc = (PI * x).sin() / (PI * x);
    sinc * (PI * x).cos() / (1.0 - 4.0 * x * x)
}
