// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! IEEE 802.11b DSSS, the part Remote ID beacons need: 1 Mbit/s DBPSK and 2 Mbit/s DQPSK with the long preamble (Barker 11,
//! self-synchronising scrambler x^7 + x^4 + 1, SFD 0xF3A0, PLCP header with CRC-16, FCS), a modulator for the test signal and
//! a demodulator for one channel of a 20 Msps capture.
//!
//! Demodulator: the channel is mixed to 0 Hz and correlated with the Barker sequence held over the 20 samples of a symbol. The
//! correlation energy is averaged per sample phase; a phase that stands far above the others is a DSSS signal. Then every
//! symbol is decided from the phase change of the correlation peak against the one before (so the carrier phase and a
//! moderate carrier offset do not matter), the timing follows the peak (early / late), the bits are descrambled, the SFD
//! found, the header's CRC checked and the PSDU read; a frame is kept when its FCS holds.

use crate::util::clean;
use onair_core::Complex32;
use std::f64::consts::TAU;

const BARKER: [f32; 11] = [1.0, -1.0, 1.0, 1.0, -1.0, 1.0, 1.0, 1.0, -1.0, -1.0, -1.0];
const SFD: u16 = 0xF3A0;
const SPS: usize = 20;
const MAX_BYTES: usize = 2400;

/// CRC-32 (IEEE 802.3), the FCS.
pub fn crc32(d: &[u8]) -> u32 {
    let mut c = 0xFFFF_FFFFu32;
    for &b in d {
        c ^= u32::from(b);
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0xEDB8_8320
            } else {
                c >> 1
            };
        }
    }
    !c
}

pub fn append_fcs(f: &mut Vec<u8>) {
    let c = crc32(f);
    f.extend_from_slice(&c.to_le_bytes());
}

/// The PLCP header CRC-16 (CCITT, preset ones, ones complement) over bits in transmission order.
fn header_crc(bits: &[u8]) -> u16 {
    let mut c = 0xFFFFu16;
    for &b in bits {
        let fb = (c >> 15) as u8 ^ b;
        c <<= 1;
        if fb & 1 != 0 {
            c ^= 0x1021;
        }
    }
    !c
}

fn lsb_bits(v: u32, n: usize) -> impl Iterator<Item = u8> {
    (0..n).map(move |i| (v >> i & 1) as u8)
}

/// The air symbols (phase in quarter turns, 0 - 3) of a frame (`mpdu` with its FCS); `rate2`: the PSDU at 2 Mbit/s.
pub fn frame_symbols(mpdu: &[u8], rate2: bool) -> Vec<u8> {
    let mut hdr: Vec<u8> = Vec::new();
    let signal: u32 = if rate2 { 0x14 } else { 0x0A };
    let len_us = if rate2 {
        mpdu.len() * 4
    } else {
        mpdu.len() * 8
    } as u32;
    hdr.extend(lsb_bits(signal, 8));
    hdr.extend(lsb_bits(0x04, 8));
    hdr.extend(lsb_bits(len_us, 16));
    let crc = header_crc(&hdr);
    hdr.extend((0..16).rev().map(|i| (crc >> i & 1) as u8));
    let mut bits: Vec<u8> = vec![1; 128];
    bits.extend(lsb_bits(u32::from(SFD), 16));
    bits.extend(hdr);
    let n1 = bits.len();
    bits.extend(mpdu.iter().flat_map(|&b| lsb_bits(u32::from(b), 8)));
    // scramble
    let mut reg: u8 = 0x1B;
    for b in bits.iter_mut() {
        let o = *b ^ (reg >> 3 & 1) ^ (reg >> 6 & 1);
        reg = (reg << 1 | o) & 0x7F;
        *b = o;
    }
    let mut ph = 0u8;
    let mut syms = Vec::with_capacity(n1 + mpdu.len() * 8);
    for &b in &bits[..n1] {
        ph = (ph + 2 * b) & 3;
        syms.push(ph);
    }
    if rate2 {
        for d in bits[n1..].chunks(2) {
            let (d0, d1) = (d[0], d.get(1).copied().unwrap_or(0));
            ph = (ph + [0, 3, 1, 2][(d0 | d1 << 1) as usize]) & 3;
            syms.push(ph);
        }
    } else {
        for &b in &bits[n1..] {
            ph = (ph + 2 * b) & 3;
            syms.push(ph);
        }
    }
    syms
}

/// The symbols spread with Barker at 11 Mchip/s (`clock_ppm` fast), sampled at `rate`, with a carrier offset.
pub fn modulate(syms: &[u8], rate: f64, cfo_hz: f64, clock_ppm: f64) -> Vec<Complex32> {
    let chip_rate = 11e6 * (1.0 + clock_ppm * 1e-6);
    let n = (syms.len() as f64 * 11.0 / chip_rate * rate) as usize;
    let rot = [
        Complex32::new(1.0, 0.0),
        Complex32::new(0.0, 1.0),
        Complex32::new(-1.0, 0.0),
        Complex32::new(0.0, -1.0),
    ];
    (0..n)
        .map(|i| {
            let chip = (i as f64 / rate * chip_rate) as usize;
            let (s, k) = (chip / 11, chip % 11);
            let v = rot[(syms[s.min(syms.len() - 1)] & 3) as usize] * BARKER[k];
            let ph = (TAU * cfo_hz * i as f64 / rate) % TAU;
            v * Complex32::new(ph.cos() as f32, ph.sin() as f32)
        })
        .collect()
}

/// A good frame (without its FCS).
#[derive(Clone, Debug)]
pub struct Frame {
    pub mpdu: Vec<u8>,
    pub snr_db: f32,
    pub rate2: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Stage {
    Search,
    Sfd,
    Header,
    Psdu,
}

pub struct DsssDemod {
    lo_step: Complex32,
    lo: Complex32,
    lo_n: u32,
    tmpl: [f32; SPS],
    hist: [Complex32; SPS],
    hpos: usize,
    n: i64,
    cring: [Complex32; 64],
    e: [f32; SPS],
    // locked
    stage: Stage,
    next_peak: i64,
    prev_peak: Complex32,
    tim_acc: f32,
    lock_level: f32,
    weak: u32,
    noise_e: f32,
    desc: u8,
    sfd: u16,
    nbits: usize,
    bits: Vec<u8>,
    rate2: bool,
    want: usize,
    sig_sum: f64,
    sig_n: u32,
    pub frames: u64,
    pub bad: u64,
}

impl DsssDemod {
    /// `rate`: the capture's rate (20 Msps); `offset_hz`: where the channel lies in it.
    pub fn new(rate: f64, offset_hz: f64) -> DsssDemod {
        let w = -TAU * offset_hz / rate;
        DsssDemod {
            lo_step: Complex32::new(w.cos() as f32, w.sin() as f32),
            lo: Complex32::new(1.0, 0.0),
            lo_n: 0,
            tmpl: std::array::from_fn(|i| BARKER[i * 11 / SPS]),
            hist: [Complex32::default(); SPS],
            hpos: 0,
            n: 0,
            cring: [Complex32::default(); 64],
            e: [0.0; SPS],
            stage: Stage::Search,
            next_peak: 0,
            prev_peak: Complex32::default(),
            tim_acc: 0.0,
            lock_level: 0.0,
            weak: 0,
            noise_e: 0.0,
            desc: 0,
            sfd: 0,
            nbits: 0,
            bits: Vec::new(),
            rate2: false,
            want: 0,
            sig_sum: 0.0,
            sig_n: 0,
            frames: 0,
            bad: 0,
        }
    }

    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<Frame>) {
        for &v in x {
            let v = clean(v) * self.lo;
            self.lo *= self.lo_step;
            self.lo_n += 1;
            if self.lo_n >= 1024 {
                self.lo_n = 0;
                self.lo /= self.lo.norm().max(1e-6);
            }
            self.step(v, out);
        }
    }

    fn c_at(&self, n: i64) -> Complex32 {
        self.cring[(n & 63) as usize]
    }

    fn unlock(&mut self) {
        self.stage = Stage::Search;
        self.e = [0.0; SPS];
        self.bits.clear();
    }

    fn step(&mut self, x: Complex32, out: &mut Vec<Frame>) {
        self.hist[self.hpos] = x;
        self.hpos = (self.hpos + 1) % SPS;
        // correlation over the last 20 samples, oldest first
        let mut c = Complex32::default();
        for i in 0..SPS {
            c += self.hist[(self.hpos + i) % SPS] * self.tmpl[i];
        }
        self.cring[(self.n & 63) as usize] = c;
        let ph = (self.n % SPS as i64) as usize;
        let p = c.norm_sqr();
        self.e[ph] += (p - self.e[ph]) / 16.0;
        if self.stage == Stage::Search {
            if ph == SPS - 1 && self.n > 400 {
                let (bi, be) = self
                    .e
                    .iter()
                    .enumerate()
                    .fold((0, 0.0f32), |a, (i, &v)| if v > a.1 { (i, v) } else { a });
                let mut others = 0.0;
                let mut cnt = 0;
                for (i, &v) in self.e.iter().enumerate() {
                    let d = (i as i64 - bi as i64).rem_euclid(SPS as i64);
                    if (3..=17).contains(&d) {
                        others += v;
                        cnt += 1;
                    }
                }
                let others = others / cnt as f32;
                if be > 6.0 * others && be > 0.0 {
                    let base = self.n - (SPS as i64 - 1);
                    self.stage = Stage::Sfd;
                    self.next_peak = base + bi as i64 + SPS as i64;
                    self.prev_peak = self.c_at(base + bi as i64);
                    self.lock_level = be;
                    self.noise_e = others;
                    self.weak = 0;
                    self.tim_acc = 0.0;
                    self.desc = 0;
                    self.sfd = 0;
                    self.nbits = 0;
                    self.sig_sum = 0.0;
                    self.sig_n = 0;
                }
            }
        } else if self.n == self.next_peak + 1 {
            let (e, m, l) = (
                self.c_at(self.n - 2),
                self.c_at(self.n - 1),
                self.c_at(self.n),
            );
            self.symbol(m, out);
            // early / late
            let mm = m.norm().max(1e-12);
            self.tim_acc = 0.9 * self.tim_acc + 0.1 * (l.norm() - e.norm()) / mm;
            let mut adj = 0;
            if self.tim_acc > 0.25 {
                adj = 1;
                self.tim_acc = 0.0;
            } else if self.tim_acc < -0.25 {
                adj = -1;
                self.tim_acc = 0.0;
            }
            self.next_peak += SPS as i64 + adj;
            if m.norm_sqr() < self.lock_level * 0.1 {
                self.weak += 1;
                if self.weak > 16 {
                    if self.stage != Stage::Sfd {
                        self.bad += 1;
                    }
                    self.unlock();
                }
            } else {
                self.weak = 0;
            }
        }
        self.n += 1;
    }

    fn descramble(&mut self, b: u8) -> u8 {
        let o = b ^ (self.desc >> 3 & 1) ^ (self.desc >> 6 & 1);
        self.desc = (self.desc << 1 | b) & 0x7F;
        o
    }

    fn symbol(&mut self, peak: Complex32, out: &mut Vec<Frame>) {
        let d = peak * self.prev_peak.conj();
        self.prev_peak = peak;
        self.sig_sum += f64::from(peak.norm_sqr());
        self.sig_n += 1;
        let raw: Vec<u8> = if self.stage == Stage::Psdu && self.rate2 {
            // DQPSK: 0 -> 00, +90 -> 01 (d0 = 0, d1 = 1), 180 -> 11, -90 -> 10
            let q = if d.re.abs() >= d.im.abs() {
                if d.re >= 0.0 { 0 } else { 2 }
            } else if d.im >= 0.0 {
                1
            } else {
                3
            };
            match q {
                0 => vec![0, 0],
                1 => vec![0, 1],
                2 => vec![1, 1],
                _ => vec![1, 0],
            }
        } else {
            vec![u8::from(d.re < 0.0)]
        };
        for r in raw {
            let b = self.descramble(r);
            self.bit(b, out);
            if self.stage == Stage::Search {
                return;
            }
        }
    }

    fn bit(&mut self, b: u8, out: &mut Vec<Frame>) {
        self.nbits += 1;
        match self.stage {
            Stage::Sfd => {
                self.sfd = self.sfd >> 1 | u16::from(b) << 15;
                if self.sfd == SFD {
                    self.stage = Stage::Header;
                    self.bits.clear();
                } else if self.nbits > 400 {
                    self.unlock();
                }
            }
            Stage::Header => {
                self.bits.push(b);
                if self.bits.len() == 48 {
                    let h = &self.bits;
                    let val =
                        |a: usize, n: usize| (0..n).fold(0u32, |v, i| v | u32::from(h[a + i]) << i);
                    let crc = (0..16).fold(0u16, |v, i| v << 1 | u16::from(h[32 + i]));
                    let (signal, len_us) = (val(0, 8), val(16, 16) as usize);
                    let ok = header_crc(&h[..32]) == crc && (signal == 0x0A || signal == 0x14);
                    let bytes = if signal == 0x14 {
                        len_us / 4
                    } else {
                        len_us / 8
                    };
                    if !ok || !(14..=MAX_BYTES).contains(&bytes) {
                        self.bad += 1;
                        self.unlock();
                        return;
                    }
                    self.rate2 = signal == 0x14;
                    self.want = bytes * 8;
                    self.bits.clear();
                    self.stage = Stage::Psdu;
                }
            }
            Stage::Psdu => {
                self.bits.push(b);
                if self.bits.len() >= self.want {
                    let bytes: Vec<u8> = self
                        .bits
                        .chunks(8)
                        .map(|c| c.iter().enumerate().fold(0u8, |v, (i, &x)| v | x << i))
                        .collect();
                    let n = bytes.len();
                    if crc32(&bytes[..n - 4]).to_le_bytes() == bytes[n - 4..] {
                        self.frames += 1;
                        let sig = self.sig_sum / f64::from(self.sig_n.max(1));
                        let nse = f64::from(self.noise_e.max(1e-20));
                        out.push(Frame {
                            mpdu: bytes[..n - 4].to_vec(),
                            snr_db: (10.0 * ((sig / nse - 1.0).max(0.01) / 20.0).log10()) as f32,
                            rate2: self.rate2,
                        });
                    } else {
                        self.bad += 1;
                    }
                    self.unlock();
                }
            }
            Stage::Search => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn loopback_both_rates() {
        for rate2 in [false, true] {
            let mut f: Vec<u8> = (0..60u8).collect();
            f[0] = 0x80;
            append_fcs(&mut f);
            let mut x = vec![Complex32::default(); 5000];
            let mut b = modulate(&frame_symbols(&f, rate2), 20e6, 20e3, 25.0);
            crate::util::mix(&mut b, 5e6, 20e6, 0);
            x.extend(b);
            x.extend(vec![Complex32::default(); 5000]);
            crate::util::Rng::new(2).add_noise(&mut x, 0.1);
            let mut d = DsssDemod::new(20e6, 5e6);
            let mut out = Vec::new();
            d.feed(&x, &mut out);
            assert_eq!(out.len(), 1, "{rate2}");
            assert_eq!(out[0].mpdu, f[..f.len() - 4].to_vec());
            assert_eq!(out[0].rate2, rate2);
        }
    }
}
