// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! 802.11b DSSS receiver at 20 Msps (IEEE 802.11-2020 clauses 15 and 16), port of the DSSS chain of wifi_rx.cpp: a Barker-11 correlator
//! over one symbol (20 samples), 20 phase detectors each running a differential detector and the self-synchronising descrambler
//! (z^-7 + z^-4 + 1) that look for the long preamble (32 descrambled ones, SFD 0xF3A0) or the short one (scrambled zeros, SFD 0x05CF); the
//! strongest phase within half a symbol decodes the PLCP header (CRC-16) and the MPDU with an early / late timing tracker. 1 Mbit/s DBPSK
//! and 2 Mbit/s DQPSK; CCK (5.5 / 11 Mbit/s) headers are counted, not decoded.

use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

use super::proto::{BARKER, MAX_MPDU, SFD, SFD_SHORT, SIGNAL_1M, SIGNAL_2M, crc16_bits};
use crate::util::crc32;

const SPS: i64 = 20;
const BACK: i64 = 10;
const MARGIN: i64 = 3 * SPS;
const WIN: i64 = 12;
const ALL_ONE: usize = 1 << 30;

fn pattern(sfd: u16) -> u16 {
    (0..16).fold(0u16, |p, k| p << 1 | (sfd >> k & 1))
}

/// A frame whose PLCP header decoded: `data` holds the MPDU as received, FCS included.
#[derive(Clone, Debug)]
pub struct DsssFrame {
    pub data: Vec<u8>,
    pub fcs_ok: bool,
    pub rate_mbps: u32,
    pub short_preamble: bool,
    pub rssi_db: f32,
    pub snr_db: f32,
    pub cfo_hz: f64,
    /// sample index of the SFD's last symbol
    pub at: i64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Stats {
    pub sfd_hits: u64,
    pub headers_ok: u64,
    pub headers_bad: u64,
    pub other_rate: u64,
    pub frames_ok: u64,
    pub frames_bad: u64,
}

#[derive(Clone, Copy, Default)]
struct Chain {
    prev: Complex32,
    scr: u8,
    h: u64,
    e: f32,
}

#[derive(Clone, Copy, Default)]
struct Pend {
    at: i64,
    alt: i64,
    stage: u8,
    need: i64,
    bytes: usize,
    short: bool,
    rate: u32,
}

#[derive(Default)]
struct Demod {
    bits: Vec<u8>,
    ang_sum: f64,
    ang_sq: f64,
    n_ang: u32,
    end: i64,
}

pub struct DsssRx {
    pub stats: Stats,
    taps: [f32; 20],
    ring: [Complex32; 20],
    hp: usize,
    n_out: i64,
    g: i64,
    cr: Vec<Complex32>,
    pw: Vec<f32>,
    base: i64,
    ch: [Chain; 20],
    win_open: bool,
    win_short: bool,
    win_start: i64,
    win_best: i64,
    win_e: f32,
    pending: bool,
    pd: Pend,
    busy_until: i64,
    sfd_pat: u16,
    sfd_short_pat: u16,
}

impl Default for DsssRx {
    fn default() -> Self {
        Self::new()
    }
}

fn symbols_for(n_bits: usize, qpsk_from: usize) -> usize {
    if qpsk_from >= n_bits {
        n_bits
    } else {
        qpsk_from + (n_bits - qpsk_from).div_ceil(2)
    }
}

impl DsssRx {
    pub fn new() -> Self {
        let mut taps = [0f32; 20];
        for (i, t) in taps.iter_mut().enumerate() {
            *t = BARKER[i * 11 / 20] / 20.;
        }
        DsssRx {
            stats: Stats::default(),
            taps,
            ring: [Complex32::new(0., 0.); 20],
            hp: 0,
            n_out: 0,
            g: -1,
            cr: Vec::new(),
            pw: Vec::new(),
            base: 0,
            ch: [Chain::default(); 20],
            win_open: false,
            win_short: false,
            win_start: 0,
            win_best: 0,
            win_e: 0.,
            pending: false,
            pd: Pend::default(),
            busy_until: 0,
            sfd_pat: pattern(SFD),
            sfd_short_pat: pattern(SFD_SHORT),
        }
    }

    pub fn reset(&mut self) {
        let st = self.stats;
        *self = Self::new();
        self.stats = st;
    }

    /// 20 Msps samples (finite), any block size; frames with a good header are appended to `out`.
    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<DsssFrame>) {
        for &v in x {
            let v =
                if v.re.is_finite() && v.im.is_finite() && v.re.abs() < 1e18 && v.im.abs() < 1e18 {
                    v
                } else {
                    Complex32::new(0., 0.)
                };
            self.ring[self.hp] = v;
            self.hp = (self.hp + 1) % 20;
            self.pw.push(v.norm_sqr());
            self.g += 1;
            self.n_out += 1;
            if self.n_out < SPS {
                self.cr.push(Complex32::new(0., 0.));
                continue;
            }
            let mut c = Complex32::new(0., 0.);
            for t in 0..20 {
                c += self.ring[(self.hp + t) % 20] * self.taps[t];
            }
            self.cr.push(c);
            self.detect(c);
            let end = self.g + 1 - SPS;
            if self.pending && end >= self.pd.need {
                self.process(end, out);
            }
        }
        self.trim();
    }

    fn detect(&mut self, c: Complex32) {
        let at = self.g - (SPS - 1);
        let k = &mut self.ch[(at % SPS) as usize];
        let d = c * k.prev.conj();
        k.prev = c;
        let bit = (d.re < 0.) as u8;
        let desc = bit ^ (k.scr >> 3 & 1) ^ (k.scr >> 6 & 1);
        k.scr = ((k.scr << 1) | bit) & 0x7F;
        k.h = k.h << 1 | desc as u64;
        k.e = 0.9 * k.e + 0.1 * c.norm_sqr();
        let (h, e) = (k.h, k.e);
        if self.win_open && at > self.win_start + WIN {
            self.win_open = false;
            self.stats.sfd_hits += 1;
            if !self.pending && self.win_best >= self.busy_until {
                let mut peak = self.win_best;
                let mut pe = -1f32;
                for o in -SPS / 2..SPS / 2 {
                    let e = self.ch[(self.win_best + o).rem_euclid(SPS) as usize].e;
                    if e > pe {
                        pe = e;
                        peak = self.win_best + o;
                    }
                }
                self.pending = true;
                self.pd = Pend {
                    at: peak,
                    alt: self.win_best,
                    short: self.win_short,
                    rate: 1,
                    need: peak.max(self.win_best)
                        + (if self.win_short { 26 } else { 50 }) * SPS
                        + MARGIN,
                    ..Default::default()
                };
                self.busy_until = self.pd.need;
            }
        }
        let sync = (h >> 16 & 0xFFFF_FFFF).count_ones();
        let short = if h as u16 == self.sfd_pat && sync >= 31 && at >= self.busy_until {
            Some(false)
        } else if h as u16 == self.sfd_short_pat && sync <= 1 && at >= self.busy_until {
            Some(true)
        } else {
            None
        };
        if let Some(s) = short {
            if !self.win_open {
                self.win_open = true;
                self.win_start = at;
                self.win_best = at;
                self.win_e = e;
                self.win_short = s;
            } else if e > self.win_e {
                self.win_e = e;
                self.win_best = at;
                self.win_short = s;
            }
        }
    }

    fn c_at(&self, i: i64) -> Complex32 {
        let i = i + SPS - 1;
        if i < self.base || i >= self.base + self.cr.len() as i64 {
            return Complex32::new(0., 0.);
        }
        self.cr[(i - self.base) as usize]
    }

    fn mag(&self, i: i64) -> f32 {
        self.c_at(i).norm()
    }

    fn demod(&self, mut at: i64, n_bits: usize, qpsk_from: usize, out: &mut Demod) {
        *out = Demod::default();
        let (mut best, mut bm) = (0, -1f32);
        for o in -SPS / 2..SPS / 2 {
            let m: f32 = (0..8).map(|sy| self.mag(at - sy * SPS + o)).sum();
            if m > bm {
                bm = m;
                best = o;
            }
        }
        at += best;
        let mut t = at - BACK * SPS;
        let mut prev = self.c_at(t - 1) + self.c_at(t) + self.c_at(t + 1);
        let mut scr = 0u8;
        let mut sm = [self.mag(t - 1), self.mag(t), self.mag(t + 1)];
        let mut descr = |bit: u8| {
            let d = bit ^ (scr >> 3 & 1) ^ (scr >> 6 & 1);
            scr = ((scr << 1) | bit) & 0x7F;
            d
        };
        let nsym = symbols_for(n_bits, qpsk_from) as i64;
        for j in -BACK + 1..=nsym {
            t += SPS;
            for o in 0..3 {
                sm[o] = 0.8 * sm[o] + 0.2 * self.mag(t + o as i64 - 1);
            }
            if sm[2] > 1.15 * sm[1] && sm[2] >= sm[0] {
                t += 1;
                sm[0] = sm[1];
                sm[1] = sm[2];
            } else if sm[0] > 1.15 * sm[1] {
                t -= 1;
                sm[2] = sm[1];
                sm[1] = sm[0];
            }
            let c = self.c_at(t - 1) + self.c_at(t) + self.c_at(t + 1);
            let d = c * prev.conj();
            prev = c;
            let two = j >= 1 && out.bits.len() >= qpsk_from;
            let a = if !two {
                let bit = (d.re < 0.) as u8;
                let desc = descr(bit);
                if j >= 1 {
                    out.bits.push(desc);
                }
                (if bit != 0 { -d } else { d }).arg() as f64
            } else {
                let ph = d.arg() as f64;
                let qd = ((ph / (PI / 2.)).round() as i64).rem_euclid(4) as usize;
                const D0: [u8; 4] = [0, 0, 1, 1];
                const D1: [u8; 4] = [0, 1, 1, 0];
                out.bits.push(descr(D0[qd]));
                if out.bits.len() < n_bits {
                    out.bits.push(descr(D1[qd]));
                }
                let r = ph - qd as f64 * (PI / 2.);
                r - (2. * PI) * (r / (2. * PI)).round()
            };
            if j >= -BACK + 8 && a.is_finite() {
                out.ang_sum += a;
                out.ang_sq += a * a;
                out.n_ang += 1;
            }
        }
        out.end = t + SPS;
    }

    fn rssi(&self, dm: &Demod) -> f32 {
        let a = self.base.max(self.pd.at - BACK * SPS);
        let z = dm.end.min(self.base + self.pw.len() as i64);
        let p: f64 = (a..z)
            .map(|k| self.pw[(k - self.base) as usize] as f64)
            .sum();
        (10. * (p / (z - a).max(1) as f64 + 1e-20).log10()) as f32
    }

    fn process(&mut self, end: i64, out: &mut Vec<DsssFrame>) {
        while self.pending && end >= self.pd.need {
            let mut dm = Demod::default();
            if self.pd.stage == 0 {
                let mut ok = false;
                let cands = [self.pd.at, self.pd.alt, self.pd.at - SPS, self.pd.at + SPS];
                for (ci, &c) in cands.iter().enumerate() {
                    if ci == 1 && self.pd.alt == self.pd.at {
                        continue;
                    }
                    self.demod(c, 48, if self.pd.short { 0 } else { ALL_ONE }, &mut dm);
                    if dm.bits.len() >= 48 {
                        let crc = dm.bits[32..48].iter().fold(0u16, |a, &b| a << 1 | b as u16);
                        if crc16_bits(&dm.bits[..32]) == crc {
                            self.pd.at = c;
                            ok = true;
                            break;
                        }
                    }
                }
                if !ok {
                    self.stats.headers_bad += 1;
                    self.pending = false;
                    self.busy_until = 0;
                    break;
                }
                let mut h = [0u8; 4];
                for i in 0..32 {
                    h[i / 8] |= dm.bits[i] << (i % 8);
                }
                self.stats.headers_ok += 1;
                let len_us = h[2] as usize | (h[3] as usize) << 8;
                let r1 = h[0] == SIGNAL_1M && !self.pd.short;
                let r2 = h[0] == SIGNAL_2M;
                if !r1 && !r2 {
                    self.stats.other_rate += 1;
                    self.pending = false;
                    self.busy_until = self.pd.at + len_us as i64 * SPS;
                    break;
                }
                self.pd.rate = if r2 { 2 } else { 1 };
                let us_per_byte = if r2 { 4 } else { 8 };
                let bytes = len_us / us_per_byte;
                if !(14..=MAX_MPDU).contains(&bytes) || !len_us.is_multiple_of(us_per_byte) {
                    self.stats.headers_bad += 1;
                    self.pending = false;
                    self.busy_until = 0;
                    break;
                }
                self.pd.stage = 1;
                self.pd.bytes = bytes;
                let qf = if self.pd.short {
                    0
                } else if r2 {
                    48
                } else {
                    ALL_ONE
                };
                self.pd.need =
                    self.pd.at + (1 + symbols_for(48 + 8 * bytes, qf) as i64) * SPS + MARGIN;
                self.busy_until = self.pd.need;
                continue;
            }
            let qf = if self.pd.short {
                0
            } else if self.pd.rate == 2 {
                48
            } else {
                ALL_ONE
            };
            self.demod(self.pd.at, 48 + 8 * self.pd.bytes, qf, &mut dm);
            self.pending = false;
            self.busy_until = dm.end;
            if dm.bits.len() < 48 + 8 * self.pd.bytes {
                self.stats.frames_bad += 1;
                break;
            }
            let mut f = vec![0u8; self.pd.bytes];
            for i in 0..self.pd.bytes {
                for k in 0..8 {
                    f[i] |= dm.bits[48 + 8 * i + k] << k;
                }
            }
            let n = f.len() - 4;
            let ok = crc32(&f[..n]).to_le_bytes() == f[n..];
            if ok {
                self.stats.frames_ok += 1;
            } else {
                self.stats.frames_bad += 1;
            }
            let (mut snr, mut cfo) = (0f32, 0f64);
            if dm.n_ang > 8 {
                let mu = dm.ang_sum / dm.n_ang as f64;
                let var = (dm.ang_sq / dm.n_ang as f64 - mu * mu).max(1e-6);
                snr = (10. * (1. / var).log10()) as f32;
                cfo = mu / (2. * PI) * 1e6;
            }
            out.push(DsssFrame {
                rssi_db: self.rssi(&dm),
                data: f,
                fcs_ok: ok,
                rate_mbps: self.pd.rate,
                short_preamble: self.pd.short,
                snr_db: snr,
                cfo_hz: cfo,
                at: self.pd.at,
            });
        }
    }

    fn trim(&mut self) {
        let end = self.g + 1 - SPS;
        let keep_from = if self.pending { self.pd.at } else { end } - (BACK + 2) * SPS - 40;
        if keep_from - self.base > 1 << 16 {
            let drop = (keep_from - self.base) as usize;
            self.cr.drain(..drop);
            self.pw.drain(..drop);
            self.base += drop as i64;
        }
    }
}
