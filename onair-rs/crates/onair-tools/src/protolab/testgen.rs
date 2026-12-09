// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Protocol Lab: test signals with a known structure, to check the
//! detection (and for the "Demo signal" button). None of them is a real
//! protocol; they have the typical shape of the things people work out.

use super::crc::{CrcModel, crc_compute};
use super::frame::{WHITENINGS, bytes_to_bits, whiten};
use crate::util::{Cf, Rng};
use std::f64::consts::PI;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TestProto {
    FskCrc16,
    ManchesterOok,
    HdlcFsk,
    WhitenedFsk,
    Fsk4Crc8,
}

impl TestProto {
    pub const ALL: [TestProto; 5] = [
        TestProto::FskCrc16,
        TestProto::ManchesterOok,
        TestProto::HdlcFsk,
        TestProto::WhitenedFsk,
        TestProto::Fsk4Crc8,
    ];
    pub fn name(self) -> &'static str {
        match self {
            TestProto::FskCrc16 => "2FSK packets, preamble + sync, CRC-16/CCITT-FALSE",
            TestProto::ManchesterOok => "OOK sensor, Manchester, CRC-8 (0x31)",
            TestProto::HdlcFsk => "2FSK, NRZI + HDLC framing, CRC-16/X-25",
            TestProto::WhitenedFsk => "2FSK, PN9 whitening, CRC-16 (0x8005, init 0xFFFF)",
            TestProto::Fsk4Crc8 => "4FSK, preamble + sync, CRC-8 (0x31, init 0xFF)",
        }
    }
}

#[derive(Debug, Clone)]
pub struct GenOptions {
    pub fs: f64,
    pub packets: usize,
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub seed: u64,
    /// Transmitter clock error: 1.03 = 3 % fast.
    pub baud_scale: f64,
}

impl Default for GenOptions {
    fn default() -> Self {
        GenOptions {
            fs: 250_000.0,
            packets: 8,
            snr_db: 25.0,
            cfo_hz: 0.0,
            seed: 1,
            baud_scale: 1.0,
        }
    }
}

fn smooth(x: &[f32], w: usize) -> Vec<f32> {
    crate::util::moving_average(x, w)
}

fn crc_append(v: &mut Vec<u8>, m: CrcModel, be: bool) {
    let c = crc_compute(&m, v);
    let nb = (m.width / 8) as usize;
    for i in 0..nb {
        v.push(if be {
            (c >> (8 * (nb - 1 - i))) as u8
        } else {
            (c >> (8 * i)) as u8
        });
    }
}

const fn model(width: u32, poly: u32, init: u32, refl: bool, xorout: u32) -> CrcModel {
    CrcModel {
        name: "",
        width,
        poly,
        init,
        refin: refl,
        refout: refl,
        xorout,
    }
}

/// The test signal; the payloads (the bytes after the sync word) go to the
/// second value.
pub fn generate_test_signal(proto: TestProto, o: &GenOptions) -> (Vec<Cf>, Vec<Vec<u8>>) {
    let mut rng = Rng::new(o.seed);
    let p_noise = 10f64.powf(-o.snr_db / 10.0);
    let mut out: Vec<Cf> = Vec::new();
    let mut payloads = Vec::new();
    let noise = |out: &mut Vec<Cf>, rng: &mut Rng, n: usize| {
        for _ in 0..n {
            out.push(rng.noise(p_noise));
        }
    };
    noise(&mut out, &mut rng, (o.fs * 0.008) as usize);
    let stretch = |sym: &[f32], spb: f64| {
        let mut f = Vec::new();
        let mut acc = 0.0;
        for &s in sym {
            acc += spb;
            while (f.len() as f64) < acc {
                f.push(s);
            }
        }
        f
    };
    let fsk_burst = |out: &mut Vec<Cf>, rng: &mut Rng, sym: &[f32], baud: f64, dev: f64| {
        let spb = o.fs / (baud * o.baud_scale);
        let f = smooth(&stretch(sym, spb), (spb / 3.0).max(1.0) as usize);
        let mut ph = 0.0f64;
        for v in f {
            ph += 2.0 * PI * (v as f64 * dev + o.cfo_hz) / o.fs;
            ph %= 2.0 * PI;
            out.push(Cf::from_polar(1.0, ph as f32) + rng.noise(p_noise));
        }
    };
    let ook_burst = |out: &mut Vec<Cf>, rng: &mut Rng, chips: &[f32], rate: f64| {
        let spb = o.fs / (rate * o.baud_scale);
        let a = smooth(&stretch(chips, spb), (spb / 8.0).max(1.0) as usize);
        let mut ph = 0.0f64;
        for v in a {
            ph += 2.0 * PI * o.cfo_hz / o.fs;
            ph %= 2.0 * PI;
            out.push(Cf::from_polar(v, ph as f32) + rng.noise(p_noise));
        }
    };
    let as_levels = |bits: &[u8]| -> Vec<f32> {
        bits.iter()
            .map(|b| if *b != 0 { 1.0 } else { -1.0 })
            .collect()
    };
    let mut ctr = rng.int(0, 255) as u8;
    let mut temp: i32 = 215;
    for _ in 0..o.packets {
        temp += rng.int(0, 6) as i32 - 3;
        let hum = (40 + rng.int(0, 29)) as u8;
        ctr = ctr.wrapping_add(1);
        let (th, tl) = ((temp >> 8) as u8, temp as u8);
        let mut body: Vec<u8>;
        match proto {
            TestProto::FskCrc16 => {
                body = vec![
                    9,
                    0xA3,
                    0x1C,
                    ctr,
                    th,
                    tl,
                    hum,
                    (180 + rng.int(0, 39)) as u8,
                    0x01,
                ];
                crc_append(&mut body, model(16, 0x1021, 0xFFFF, false, 0), true);
                let mut all = vec![0xAA, 0xAA, 0xAA, 0xAA, 0x2D, 0xD4];
                all.extend(&body);
                fsk_burst(
                    &mut out,
                    &mut rng,
                    &as_levels(&bytes_to_bits(&all, false)),
                    4800.0,
                    2400.0,
                );
            }
            TestProto::ManchesterOok => {
                body = vec![0x5B, ctr, th, tl, hum];
                crc_append(&mut body, model(8, 0x31, 0, false, 0), true);
                let mut all = vec![0xFF, 0xFF, 0x5D, 0x2B];
                all.extend(&body);
                let mut dbits = bytes_to_bits(&all, false);
                dbits.push(1); // the last chip of the CRC must not be lost when the carrier drops
                let chips: Vec<f32> = dbits
                    .iter()
                    .flat_map(|b| if *b != 0 { [0.0, 1.0] } else { [1.0, 0.0] })
                    .collect();
                ook_burst(&mut out, &mut rng, &chips, 2000.0);
            }
            TestProto::HdlcFsk => {
                let mut frame = vec![0x84, 0xA2, 0x03, ctr, th, tl, hum, 0x11, 0x22, 0x33];
                crc_append(&mut frame, model(16, 0x1021, 0xFFFF, true, 0xFFFF), false);
                body = frame.clone();
                let mut bits = Vec::new();
                let mut ones = 0;
                for v in &frame {
                    for k in 0..8 {
                        let b = (v >> k) & 1;
                        bits.push(b);
                        ones = if b != 0 { ones + 1 } else { 0 };
                        if ones == 5 {
                            bits.push(0);
                            ones = 0;
                        }
                    }
                }
                let flag = [0u8, 1, 1, 1, 1, 1, 1, 0];
                let mut all = Vec::new();
                for _ in 0..4 {
                    all.extend(flag);
                }
                all.extend(bits);
                for _ in 0..2 {
                    all.extend(flag);
                }
                let mut lvl = 0u8;
                let nrzi: Vec<u8> = all
                    .iter()
                    .map(|b| {
                        if *b == 0 {
                            lvl ^= 1;
                        }
                        lvl
                    })
                    .collect();
                fsk_burst(&mut out, &mut rng, &as_levels(&nrzi), 9600.0, 3000.0);
            }
            TestProto::WhitenedFsk => {
                body = vec![
                    11,
                    0xC4,
                    0x07,
                    ctr,
                    th,
                    tl,
                    hum,
                    0x00,
                    0x7F,
                    rng.int(0, 255) as u8,
                    0x22,
                ];
                crc_append(&mut body, model(16, 0x8005, 0xFFFF, false, 0), true);
                let mut w = body.clone();
                whiten(&mut w, &WHITENINGS[0]);
                let mut all = vec![0xAA, 0xAA, 0xAA, 0xAA, 0xD3, 0x91];
                all.extend(&w);
                fsk_burst(
                    &mut out,
                    &mut rng,
                    &as_levels(&bytes_to_bits(&all, false)),
                    9600.0,
                    4000.0,
                );
            }
            TestProto::Fsk4Crc8 => {
                body = vec![0x52, 0x10, ctr, th, tl, hum, rng.int(0, 63) as u8];
                crc_append(&mut body, model(8, 0x31, 0xFF, false, 0), true);
                let mut all = vec![0xAA, 0xAA, 0xAA, 0xAA, 0x6E, 0x91];
                all.extend(&body);
                // Gray: 00 -> -3, 01 -> -1, 11 -> +1, 10 -> +3 (as the slicer reads them)
                const LEV: [f32; 4] = [-1.0, -1.0 / 3.0, 1.0, 1.0 / 3.0];
                let bits = bytes_to_bits(&all, false);
                let sym: Vec<f32> = bits
                    .chunks(2)
                    .filter(|c| c.len() == 2)
                    .map(|c| LEV[(c[0] * 2 + c[1]) as usize])
                    .collect();
                fsk_burst(&mut out, &mut rng, &sym, 4800.0, 3000.0);
            }
        }
        payloads.push(body);
        let gap = o.fs * (0.012 + 0.008 * (rng.int(0, 7) as f64 / 7.0));
        noise(&mut out, &mut rng, gap as usize);
    }
    (out, payloads)
}
