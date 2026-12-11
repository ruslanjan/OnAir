// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Wireless M-Bus (EN 13757-4) meters: S1, T1, C1 (format A and B) and R2 at 868 MHz, N1 / N 2.4k (with Wize) at 169 MHz.
//! Receive only, no AES decryption. Port of core/src/wmbus.

pub mod proto;
pub mod rx;

#[cfg(test)]
mod tests;

use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId, Receiver};
use proto::Phy;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("wireless_m_bus_meters");
pub const RATE: f64 = 2e6;
pub const MIN_RATE: f64 = 1e6;
/// Between the S1 (868.3 MHz) and T1 / C1 (868.95 MHz) channels; the R2 channels fit too.
pub const DEFAULT_HZ: f64 = 868.625e6;
/// The centre of the 169 MHz plan (N1 / N 2.4k channels at 169.40625 + 12.5 kHz steps).
pub const HZ_169: f64 = 169.4375e6;

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::WmbusReceiver::new(ID, RATE))
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(WmbusGen::new(GenConfig::default()))
}

struct MeterDef {
    mfr: &'static str,
    id: u32,
    ver: u8,
    typ: u8,
    phy: Phy,
    enc: bool,
    wize: bool,
}

const fn m(
    mfr: &'static str,
    id: u32,
    ver: u8,
    typ: u8,
    phy: Phy,
    enc: bool,
    wize: bool,
) -> MeterDef {
    MeterDef {
        mfr,
        id,
        ver,
        typ,
        phy,
        enc,
        wize,
    }
}

const METERS: [MeterDef; 9] = [
    m("KAM", 12345678, 0x1B, 0x07, Phy::S1, false, false), // water
    m("ELV", 40112233, 0x2A, 0x04, Phy::T1, false, false), // heat
    m("EMH", 50667788, 0x01, 0x02, Phy::T1, true, false),  // electricity, encrypted
    m("GWF", 61000042, 0x03, 0x03, Phy::C1A, false, false), // gas
    m("SEN", 72004711, 0x0C, 0x16, Phy::C1B, false, false), // cold water, a long frame in format B
    m("QDS", 83001234, 0x05, 0x08, Phy::R2, false, false), // heat cost allocator
    m("ITW", 94005566, 0x02, 0x07, Phy::N1, false, false), // water on 169 MHz
    m("SAG", 21436587, 0x01, 0x03, Phy::N24, true, true), // Wize gas meter, 2.4 kbit/s, L7 encrypted
    m("ITW", 13572468, 0x01, 0x07, Phy::N1, false, true), // Wize water meter, key selector 0
];

pub fn meter_count() -> usize {
    METERS.len()
}

pub fn meter_is_wize(mi: usize) -> bool {
    METERS[mi % METERS.len()].wize
}

fn bcd(o: &mut Vec<u8>, mut v: u64, bytes: usize) {
    for _ in 0..bytes {
        o.push((((v / 10) % 10) << 4 | (v % 10)) as u8);
        v /= 100;
    }
}

fn le(o: &mut Vec<u8>, mut v: u64, bytes: usize) {
    for _ in 0..bytes {
        o.push(v as u8);
        v >>= 8;
    }
}

/// The air bytes of meter `mi`'s `n`-th frame and its mode (the frames of the C++ test signal).
pub fn meter_frame(mi: usize, n: u32, encrypted: bool) -> (Vec<u8>, Phy) {
    let m = &METERS[mi % METERS.len()];
    let lcg = |n: u32, len: usize| {
        let mut x = m.id.wrapping_mul(2654435761).wrapping_add(n);
        (0..len)
            .map(|_| {
                x = x.wrapping_mul(1664525).wrapping_add(1013904223);
                (x >> 24) as u8
            })
            .collect::<Vec<u8>>()
    };
    if m.wize {
        let mut id4 = [0u8; 4];
        let mut v = m.id;
        for b in id4.iter_mut() {
            *b = ((v % 10) | ((v / 10) % 10) << 4) as u8;
            v /= 100;
        }
        let l7 = lcg(n, 20);
        let body = proto::wize_body(
            proto::mfr_code(m.mfr),
            id4,
            m.ver,
            m.typ,
            0x44,
            u8::from(m.enc && encrypted),
            0x0A,
            n as u16,
            0xFE,
            &l7,
            0xA1B2_C3D4 ^ n,
            (1_794_300_000u32.wrapping_add(60u32.wrapping_mul(n))) as u16,
            0x5A5A ^ n as u16,
        );
        return (proto::build_frame(&body, true), m.phy);
    }
    let mut b = vec![0x44]; // C: SND-NR
    le(&mut b, proto::mfr_code(m.mfr) as u64, 2);
    bcd(&mut b, m.id as u64, 4);
    b.push(m.ver);
    b.push(m.typ);
    b.push(0x7A); // CI: short header
    b.push(n as u8); // access number
    b.push(0x00); // status
    let enc = m.enc && encrypted;
    b.push(0x00);
    b.push(if enc { 0x05 } else { 0x00 }); // configuration word: encryption mode 5 in bits 8..12
    if enc {
        b.extend(lcg(n, 32));
        return (proto::build_frame(&b, false), m.phy);
    }
    let n = n as u64;
    match m.typ {
        0x07 | 0x16 => {
            // water: volume (litres), volume at the due date, due date, flow, error flags
            b.extend([0x0C, 0x13]);
            bcd(&mut b, 123456 + 3 * n, 4);
            b.extend([0x4C, 0x13]);
            bcd(&mut b, 120000, 4);
            b.extend([0x42, 0x6C]);
            le(&mut b, 0x3A21, 2);
            b.extend([0x02, 0x3B]);
            le(&mut b, 40 + n % 17, 2);
            b.extend([0x01, 0xFD, 0x17, 0x00]);
            if m.phy == Phy::C1B {
                // monthly values so the frame has two blocks
                for k in 1..=24u64 {
                    b.extend([0xCC, (k & 15) as u8, 0x13]);
                    bcd(&mut b, 100000 + 100 * k, 4);
                }
            }
        }
        0x04 => {
            // heat: energy kWh, volume, power, flow / return temperature
            b.extend([0x0C, 0x06]);
            bcd(&mut b, 8123456 + n, 4);
            b.extend([0x0C, 0x13]);
            bcd(&mut b, 450000 + 7 * n, 4);
            b.extend([0x0B, 0x2D]);
            bcd(&mut b, 342 + n % 9, 3);
            b.extend([0x0A, 0x5A]);
            bcd(&mut b, 652 + n % 5, 2);
            b.extend([0x0A, 0x5E]);
            bcd(&mut b, 412, 2);
        }
        0x03 => {
            b.extend([0x0C, 0x15]);
            bcd(&mut b, 2345678 + n, 4);
            b.extend([0x02, 0x6C]);
            le(&mut b, 0x3A21, 2);
        }
        0x08 => {
            b.extend([0x0C, 0x6E]);
            bcd(&mut b, 1723 + n, 4);
            b.extend([0x42, 0x6C]);
            le(&mut b, 0x3A21, 2);
        }
        _ => {
            b.extend([0x04, 0x03]);
            le(&mut b, 1000 + n, 4);
        }
    }
    (proto::build_frame(&b, m.phy == Phy::C1B), m.phy)
}

#[derive(Clone, Debug)]
pub struct GenConfig {
    pub rate: f64,
    pub centre_hz: f64,
    /// Burst power over the noise in 100 kHz; >= 99: no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    /// Transmitter clock error, ppm (positive: slower chips).
    pub clock_ppm: f64,
    pub amp: f64,
    pub gap_sec: f64,
    /// false: 868 MHz meters (S1, T1, C1 A / B, R2); true: 169 MHz (N1, N 2.4k, Wize).
    pub plan_169: bool,
    pub only_phy: Option<Phy>,
    pub silent: bool,
    pub encrypted_meter: bool,
    pub seed: u64,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            rate: RATE,
            centre_hz: DEFAULT_HZ,
            snr_db: 30.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            amp: 0.1,
            gap_sec: 0.05,
            plan_169: false,
            only_phy: None,
            silent: false,
            encrypted_meter: true,
            seed: 1,
        }
    }
}

struct Burst {
    chips: Vec<u8>,
    chip_rate: f64,
    dev: f64,
    off_hz: f64,
    ph: f64,
    f1: f64,
    f2: f64,
    start: u64,
    end: u64,
}

/// The test signal: the meters of the plan in turn, GFSK-like (two one-pole filters of about 0.3 chip), in white noise.
pub struct WmbusGen {
    c: GenConfig,
    rng: Rng,
    sigma: f64,
    n: u64,
    active: Vec<Burst>,
    next_at: u64,
    next: usize,
    counts: [u32; 16],
    /// (meter, mode) of each burst scheduled, in order (tests).
    pub sent: Vec<(usize, Phy)>,
}

impl WmbusGen {
    pub fn new(c: GenConfig) -> WmbusGen {
        let sigma = if c.snr_db < 99.0 {
            (c.amp * c.amp * c.rate / (2.0 * 1e5 * 10f64.powf(c.snr_db / 10.0))).sqrt()
        } else {
            0.0
        };
        WmbusGen {
            rng: Rng::new(c.seed),
            sigma,
            n: 0,
            active: Vec::new(),
            next_at: (0.1 * c.rate) as u64,
            next: 0,
            counts: [0; 16],
            sent: Vec::new(),
            c,
        }
    }

    fn schedule(&mut self) {
        for _ in 0..16 {
            let mi = self.next % METERS.len();
            self.next += 1;
            let (air, ph) = meter_frame(mi, self.counts[mi], self.c.encrypted_meter);
            let is169 = ph == Phy::N1 || ph == Phy::N24;
            if is169 != self.c.plan_169 {
                continue;
            }
            if self.c.only_phy.is_some_and(|p| p != ph) {
                continue;
            }
            self.counts[mi] += 1;
            let sp = proto::phy_spec(ph);
            let freq = match ph {
                Phy::S1 => 868.3e6,
                Phy::T1 | Phy::C1A | Phy::C1B => 868.95e6,
                Phy::R2 => 868.09e6,
                _ => 169.43125e6,
            };
            let chip_rate = sp.chip_rate / (1.0 + self.c.clock_ppm * 1e-6);
            let chips = proto::encode_chips(
                ph,
                &air,
                20,
                if METERS[mi].wize {
                    proto::SYNC_N_FORMAT_B
                } else {
                    0
                },
            );
            let start = self.next_at;
            let end = start
                + (chips.len() as f64 / chip_rate * self.c.rate) as u64
                + (4.0 * self.c.rate / chip_rate) as u64;
            self.active.push(Burst {
                chips,
                chip_rate,
                dev: sp.dev_hz,
                off_hz: freq - self.c.centre_hz + self.c.cfo_hz,
                ph: 0.0,
                f1: 0.0,
                f2: 0.0,
                start,
                end,
            });
            self.sent.push((mi, ph));
            self.next_at = end + (self.c.gap_sec * self.c.rate) as u64;
            return;
        }
    }
}

impl Generator for WmbusGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let rate = self.c.rate;
        for o in out.iter_mut() {
            let i = self.n;
            self.n += 1;
            while !self.c.silent && self.next_at as f64 <= i as f64 + rate && self.active.len() < 4
            {
                let before = self.next_at;
                self.schedule();
                if self.next_at == before {
                    break; // nothing in this plan
                }
            }
            let (mut re, mut im) = (0.0, 0.0);
            self.active.retain(|b| i < b.end);
            for b in self.active.iter_mut() {
                if i < b.start {
                    continue;
                }
                let ci = ((i - b.start) as f64 * b.chip_rate / rate) as usize;
                let target = match b.chips.get(ci) {
                    Some(1) => 1.0,
                    Some(_) => -1.0,
                    None => 0.0,
                };
                let a = 1.0 - (-b.chip_rate / rate / 0.32).exp();
                b.f1 += a * (target - b.f1);
                b.f2 += a * (b.f1 - b.f2);
                b.ph += 2.0 * PI * (b.off_hz + b.dev * b.f2) / rate;
                if b.ph > PI {
                    b.ph -= 2.0 * PI;
                } else if b.ph < -PI {
                    b.ph += 2.0 * PI;
                }
                re += self.c.amp * b.ph.cos();
                im += self.c.amp * b.ph.sin();
            }
            let mut v = Complex32::new(re as f32, im as f32);
            if self.sigma > 0.0 {
                v += self.rng.noise(self.sigma);
            }
            *o = v;
        }
    }
}
