// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GOES DCS test signal (port of `core/src/goesdcs/goesdcs_gen.cpp`). Nothing is transmitted; the platforms are made up.
//! Each platform: unmodulated carrier, then the alternating preamble, sync, address and characters as +-60 degree phase
//! modulation (Manchester or NRZ), repeated on a schedule, on its channel of the band, in white noise.

use super::proto;
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

#[derive(Clone, Debug)]
pub struct DcsTx {
    pub channel: i32,
    /// > 0: this absolute carrier frequency instead of the channel.
    pub freq_hz: f64,
    pub address21: u32,
    pub bps: u32,
    pub manchester: bool,
    pub ext: bool,
    pub flags: u8,
    pub start_sec: f64,
    pub carrier_sec: f64,
    pub repeat_sec: f64,
    pub ppm: f64,
    pub extra_hz: f64,
    pub amp: f64,
    pub data: Vec<u8>,
}

impl Default for DcsTx {
    fn default() -> Self {
        DcsTx {
            channel: 100,
            freq_hz: 0.0,
            address21: 0x12345,
            bps: 300,
            manchester: true,
            ext: true,
            flags: 0x21,
            start_sec: 1.0,
            carrier_sec: 0.6,
            repeat_sec: 0.0,
            ppm: 0.0,
            extra_hz: 0.0,
            amp: 0.3,
            data: Vec::new(),
        }
    }
}

/// The three test platforms: 100 bit/s ASCII, 300 bit/s ASCII with flags, 1200 bit/s pseudo-binary.
pub fn test_platforms(nrz: bool) -> Vec<DcsTx> {
    vec![
        DcsTx {
            channel: 60,
            address21: 0x0A1B2,
            bps: 100,
            ext: false,
            start_sec: 1.5,
            repeat_sec: 18.0,
            data: b"WL 12.34\r\nTW 18.5\r\nBV 12.6\r\n".to_vec(),
            ..DcsTx::default()
        },
        DcsTx {
            channel: 100,
            address21: 0x1C0DE,
            bps: 300,
            manchester: !nrz,
            flags: 0x21,
            start_sec: 3.0,
            repeat_sec: 14.0,
            data: b"RAIN 0.4 TEMP 21.7 WIND 3.2 BATT 13.1\r\n".to_vec(),
            ..DcsTx::default()
        },
        DcsTx {
            channel: 140,
            address21: 0x03FFF,
            bps: 1200,
            manchester: !nrz,
            flags: 0x02,
            start_sec: 4.5,
            repeat_sec: 16.0,
            data: proto::pseudo_binary_b(&[0, 5, 17, 1, 0, 44, 12, 9, 33, 0, 0, 63, 40, 40, 7]),
            ..DcsTx::default()
        },
    ]
}

#[derive(Clone, Debug)]
pub struct GenOptions {
    pub centre_hz: f64,
    /// Carrier over the noise in 100 Hz (dB) for an amplitude of 0.3; >= 99: no noise.
    pub snr_db: f64,
    pub seed: u64,
    pub tx: Vec<DcsTx>,
    /// Unmodulated carriers on these channels.
    pub carrier_channels: Vec<i32>,
}

impl Default for GenOptions {
    fn default() -> Self {
        GenOptions {
            centre_hz: super::DEFAULT_HZ,
            snr_db: 30.0,
            seed: 1,
            tx: test_platforms(false),
            carrier_channels: Vec::new(),
        }
    }
}

struct Burst {
    chips: Vec<i8>,
    chip_rate: f64,
    length_sec: f64,
    step: f64,
    ph: f64,
    tx: DcsTx,
}

pub struct DcsGen {
    mode: ModeId,
    rate: f64,
    n: u64,
    b: Vec<Burst>,
    carriers: Vec<(f64, f64)>,
    sigma: f32,
    rng: Rng,
}

impl DcsGen {
    pub fn new(mode: ModeId, rate: f64, o: &GenOptions) -> Self {
        let off =
            |ch: i32| proto::channel_hz(ch, proto::plan_for_centre(o.centre_hz)) - o.centre_hz;
        let rf = o.tx.first().map_or(0.3, |t| t.amp);
        let sigma = if o.snr_db < 99.0 {
            (rf * rf * rate / (100.0 * 10f64.powf(o.snr_db / 10.0)) / 2.0).sqrt() as f32
        } else {
            0.0
        };
        let rot = |f: f64| 2.0 * PI * f / rate;
        let b =
            o.tx.iter()
                .map(|t| {
                    let mut bits: Vec<u8> = Vec::new();
                    let pre = if t.bps == 100 {
                        proto::PREAMBLE_100
                    } else {
                        proto::PREAMBLE_300
                    };
                    bits.extend((0..pre).map(|i| ((i & 1) ^ 1) as u8));
                    bits.extend(proto::frame_bits(t.address21, t.ext, t.flags, &t.data));
                    bits.extend([0u8; 16]);
                    let mut chips = Vec::new();
                    for v in bits {
                        let s = if v != 0 { 1 } else { -1 };
                        chips.push(s);
                        if t.manchester {
                            chips.push(-s);
                        }
                    }
                    let chip_rate =
                        t.bps as f64 * if t.manchester { 2.0 } else { 1.0 } * (1.0 + t.ppm * 1e-6);
                    let f = if t.freq_hz > 0.0 {
                        t.freq_hz - o.centre_hz
                    } else {
                        off(t.channel)
                    } + t.extra_hz;
                    Burst {
                        length_sec: t.carrier_sec + chips.len() as f64 / chip_rate,
                        chips,
                        chip_rate,
                        step: rot(f),
                        ph: 0.0,
                        tx: t.clone(),
                    }
                })
                .collect();
        DcsGen {
            mode,
            rate,
            n: 0,
            b,
            carriers: o
                .carrier_channels
                .iter()
                .map(|&c| (0.0, rot(off(c))))
                .collect(),
            sigma,
            rng: Rng::new(o.seed),
        }
    }
}

impl Generator for DcsGen {
    fn mode(&self) -> ModeId {
        self.mode
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let kmod = PI / 3.0;
        let wrap = |p: &mut f64, d: f64| {
            *p += d;
            if *p > PI {
                *p -= 2.0 * PI;
            } else if *p < -PI {
                *p += 2.0 * PI;
            }
        };
        for (k, v) in out.iter_mut().enumerate() {
            let t = (self.n + k as u64) as f64 / self.rate;
            let mut acc = Complex32::default();
            for u in &mut self.b {
                wrap(&mut u.ph, u.step);
                let mut rel = t - u.tx.start_sec;
                if rel < 0.0 {
                    continue;
                }
                if u.tx.repeat_sec > 0.0 {
                    rel %= u.tx.repeat_sec;
                }
                if rel >= u.length_sec {
                    continue;
                }
                let mut phi = 0.0;
                if rel >= u.tx.carrier_sec {
                    let idx = ((rel - u.tx.carrier_sec) * u.chip_rate) as usize;
                    phi = u.chips.get(idx).map_or(0.0, |&c| kmod * c as f64);
                }
                let a = u.ph + phi;
                acc += Complex32::new((u.tx.amp * a.cos()) as f32, (u.tx.amp * a.sin()) as f32);
            }
            for c in &mut self.carriers {
                wrap(&mut c.0, c.1);
                acc += Complex32::new((0.3 * c.0.cos()) as f32, (0.3 * c.0.sin()) as f32);
            }
            *v = acc;
        }
        self.n += out.len() as u64;
        self.rng.add_noise(out, self.sigma);
    }
}
