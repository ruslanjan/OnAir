// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Test signals of the table links (port of the non-DVB-S2 part of core/src/sd3/sd3_gen.cpp): frames built with the code that
//! checks them (proto.rs), then NRZ-M, the convolutional code, four-phase differential coding, the constellation, root raised
//! cosine pulses (OQPSK: Q half a symbol late), FSK or PM, a carrier offset, a clock error and white noise at an Es/N0.
//! Nothing is transmitted: the samples only exist in memory or in a file.

use crate::links::{GEOSCAN_SYNC, Link, MDL_SYNC, Mod, Profile};
use crate::proto::*;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_mode_wxsat::ccsds::ConvEncoder;
use rusty_air_sdr_mode_wxsat::util::{PulseTable, Rng};
use std::collections::VecDeque;
use std::f64::consts::PI;

const SPAN: i64 = 8;

/// Test signal settings.
#[derive(Clone, Debug)]
pub struct GenCfg {
    pub link: usize,
    /// Es/N0 in the symbol rate; >= 99: no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    pub phase_deg: f64,
    pub amp: f64,
    /// UHF cubesats: noise between the frames, s.
    pub gap_sec: f64,
    pub seed: u64,
}

impl Default for GenCfg {
    fn default() -> Self {
        GenCfg {
            link: 0,
            snr_db: 20.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            phase_deg: 0.0,
            amp: 0.4,
            gap_sec: 0.05,
            seed: 1,
        }
    }
}

pub struct LinkGen {
    id: ModeId,
    p: Profile,
    l: Link,
    c: GenCfg,
    rate: f64,
    rs: f64,
    tstep: f64,
    pulse: PulseTable,
    syms: VecDeque<(f32, f32, f32)>,
    base: i64,
    t: f64,
    phase: f64,
    fm_phase: f64,
    sigma: f32,
    rng: Rng,
    enc: ConvEncoder,
    nrz: u8,
    diff_sym: u8,
    counter: u32,
    line: usize,
}

impl LinkGen {
    pub fn new(id: ModeId, p: Profile, rate: f64, c: GenCfg) -> Self {
        let l = p.link(c.link);
        let rs = l.sym * (1.0 + c.clock_ppm * 1e-6);
        let es = c.amp * c.amp;
        let n0 = es / 10f64.powf(c.snr_db / 10.0);
        let sigma = if c.snr_db >= 99.0 {
            0.0
        } else {
            (n0 * (rate / rs) / 2.0).sqrt()
        };
        LinkGen {
            id,
            p,
            l,
            rate,
            rs,
            tstep: rs / rate,
            pulse: PulseTable::new(l.rrc, SPAN),
            syms: VecDeque::new(),
            base: 0,
            t: 0.0,
            phase: c.phase_deg * PI / 180.0,
            fm_phase: 0.0,
            sigma: sigma as f32,
            rng: Rng::new(c.seed),
            enc: ConvEncoder::new(false),
            nrz: 0,
            diff_sym: 0,
            counter: 0,
            line: 0,
            c,
        }
    }

    fn push(&mut self, a: f32, b: f32, e: f32) {
        self.syms.push_back((a, b, e));
    }

    fn byte(&mut self) -> u8 {
        self.rng.next_u64() as u8
    }

    fn bits_of(f: &[u8], n: usize) -> Vec<u8> {
        (0..n).map(|i| (f[i >> 3] >> (7 - (i & 7))) & 1).collect()
    }

    /// The channel: NRZ-M, then the convolutional code, then the constellation (as the receiver undoes them).
    fn send_bits(&mut self, bits: &[u8]) {
        let l = self.l;
        let two = matches!(l.md, Mod::Qpsk | Mod::Oqpsk);
        let mut line = bits.to_vec();
        if l.nrzm && (!two || l.conv) {
            for b in line.iter_mut() {
                self.nrz ^= *b;
                *b = self.nrz;
            }
        }
        let coded: Vec<u8> = if l.conv {
            let mut v = Vec::with_capacity(line.len() * 2);
            for &b in &line {
                let (a, x) = self.enc.push(b);
                v.push(a);
                v.push(x);
            }
            v
        } else {
            line
        };
        if two {
            for pair in coded.chunks_exact(2) {
                if l.nrzm && !l.conv {
                    // four-phase differential, the inverse of SatDump's QPSKDiff
                    for cur in 0..4u8 {
                        let (x1, y1, x, y) =
                            (self.diff_sym >> 1, self.diff_sym & 1, cur >> 1, cur & 1);
                        let (xo, yo) = if x ^ y == 1 {
                            (y1 ^ y, x1 ^ x)
                        } else {
                            (x1 ^ x, y1 ^ y)
                        };
                        if yo == pair[0] && xo == pair[1] {
                            self.diff_sym = cur;
                            break;
                        }
                    }
                    let d = self.diff_sym;
                    self.push(
                        if d & 2 != 0 { 1.0 } else { -1.0 },
                        if d & 1 != 0 { 1.0 } else { -1.0 },
                        1.0,
                    );
                } else {
                    self.push(
                        if pair[0] != 0 { 1.0 } else { -1.0 },
                        if pair[1] != 0 { 1.0 } else { -1.0 },
                        1.0,
                    );
                }
            }
        } else {
            for b in coded {
                self.push(if b != 0 { 1.0 } else { -1.0 }, 0.0, 1.0);
            }
        }
    }

    fn next_table_frame(&mut self) {
        let mut f = vec![0u8; 4];
        for _ in 0..info_bytes(&self.l) {
            let b = self.byte();
            f.push(b);
        }
        if f.len() >= 9 {
            // an AOS header so that the spacecraft and virtual channel show
            f[4] = 0x40 | (0x12 >> 2);
            f[5] = ((0x12 & 3) << 6) | 5;
            f[6] = (self.counter >> 16) as u8;
            f[7] = (self.counter >> 8) as u8;
            f[8] = self.counter as u8;
        }
        self.counter = self.counter.wrapping_add(1);
        encode_frame(&self.l, &mut f);
        let bits = Self::bits_of(&f, self.l.frame_bits);
        self.send_bits(&bits);
    }

    fn next_mdl(&mut self) {
        let mut f = vec![0u8; 464];
        f[..4].copy_from_slice(&MDL_SYNC.to_be_bytes());
        f[4] = self.counter as u8;
        f[5] = (self.counter >> 8) as u8;
        self.counter = self.counter.wrapping_add(1);
        for i in 6..464 {
            f[i] = self.byte();
        }
        for b in f.iter_mut().skip(4) {
            *b ^= 0xFF;
        }
        let bits = Self::bits_of(&f, 464 * 8);
        self.send_bits(&bits);
    }

    fn next_gvar(&mut self) {
        let mut f = vec![0u8; GVAR_BYTES];
        let pix = |ch: usize, y: usize, x: usize| -> u16 {
            let (dx, dy) = if ch == 4 { (80, 8) } else { (20, 2) };
            ((((x / dx) ^ (y / dy)) * 7 + ch * 31) & 0x3FF) as u16
        };
        for id in 0..12u8 {
            gvar_build_frame(id, self.line, &pix, 90, &mut f);
            for d in Self::bits_of(&f, GVAR_BYTES * 8) {
                let cur = (d ^ 1) ^ self.nrz;
                self.nrz = cur;
                self.push(if cur != 0 { 1.0 } else { -1.0 }, 0.0, 1.0);
            }
        }
        self.line = (self.line + 1) % 1300;
    }

    fn next_cubesat(&mut self) {
        let gap = (self.c.gap_sec * self.rs).round().max(0.0) as usize;
        for _ in 0..gap {
            self.push(0.0, 0.0, 0.0);
        }
        for i in 0..48 {
            self.push(if i & 1 != 0 { 1.0 } else { -1.0 }, 0.0, 1.0);
        }
        let f: Vec<u8> = match self.p {
            Profile::Geoscan => {
                let mut f = GEOSCAN_SYNC.to_be_bytes().to_vec();
                f.resize(GEOSCAN_DATA + 4, 0);
                let mut payload = [0u8; GEOSCAN_DATA - 2];
                for b in payload.iter_mut() {
                    *b = self.byte();
                }
                payload[..6].copy_from_slice(b"GEOSCN");
                geoscan_build(&payload, &mut f[4..]);
                f
            }
            Profile::Lucky7 => {
                let mut payload = [0u8; 35];
                for b in payload.iter_mut() {
                    *b = self.byte();
                }
                payload[1] = 0;
                lucky7_build(&payload).to_vec()
            }
            Profile::Spino => {
                let mut body = vec![0u8; 40];
                for b in body.iter_mut() {
                    *b = self.byte();
                }
                body[..5].copy_from_slice(b"SPINO");
                spino_build(&[0xAA; 16], &body)
            }
            _ => {
                self.next_table_frame();
                return;
            }
        };
        for b in Self::bits_of(&f, f.len() * 8) {
            self.push(if b != 0 { 1.0 } else { -1.0 }, 0.0, 1.0);
        }
    }

    fn refill(&mut self) {
        match self.p {
            Profile::Gvar => self.next_gvar(),
            Profile::Mdl => self.next_mdl(),
            p if p.cubesat() => self.next_cubesat(),
            _ => self.next_table_frame(),
        }
    }
}

impl Generator for LinkGen {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let l = self.l;
        let two = matches!(l.md, Mod::Qpsk | Mod::Oqpsk);
        let fsk = l.md == Mod::Fsk;
        let pm = l.md == Mod::Pm;
        let dev = if self.p.cubesat() { 0.25 } else { 0.5 } * self.rs;
        let oq = if l.md == Mod::Oqpsk { 0.5 } else { 0.0 };
        let dphi = 2.0 * PI * self.c.cfo_hz / self.rate;
        for o in out.iter_mut() {
            let idx = self.t.floor() as i64;
            let mut guard = 0;
            while (self.syms.len() as i64) < 2 * SPAN + 4 + idx - self.base && guard < 1000 {
                self.refill();
                guard += 1;
            }
            while self.base < idx - SPAN - 2 && !self.syms.is_empty() {
                self.syms.pop_front();
                self.base += 1;
            }
            let (mut a, mut b, mut en) = (0f32, 0f32, 0f32);
            for k in idx - SPAN + 1..=idx + SPAN {
                let at = k - self.base;
                if at < 0 || at >= self.syms.len() as i64 {
                    continue;
                }
                let (si, sq, se) = self.syms[at as usize];
                let h = self.pulse.h(self.t - k as f64);
                a += si * h;
                en += se * h;
                if two {
                    b += sq * self.pulse.h(self.t - k as f64 - oq);
                }
            }
            let mut s = if fsk {
                self.fm_phase += 2.0 * PI * dev * a as f64 / self.rate;
                if self.fm_phase.abs() > 1e6 {
                    self.fm_phase %= 2.0 * PI;
                }
                Complex32::from_polar((en * 1.05).clamp(0.0, 1.0), self.fm_phase as f32)
            } else if pm {
                Complex32::from_polar(1.0, a * 1.05)
            } else if two {
                Complex32::new(a, b) / std::f32::consts::SQRT_2
            } else {
                Complex32::new(a, 0.0)
            };
            s *= self.c.amp as f32 * Complex32::from_polar(1.0, self.phase as f32);
            self.phase += dphi;
            if self.phase.abs() > 2.0 * PI {
                self.phase %= 2.0 * PI;
            }
            if self.sigma > 0.0 {
                s += self.rng.cgauss(self.sigma);
            }
            *o = s;
            self.t += self.tstep;
        }
    }
}
