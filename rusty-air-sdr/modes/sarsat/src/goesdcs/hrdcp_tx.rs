// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Meteosat HRDCP test signal (port of `core/src/goesdcs/hrdcp_gen.cpp`). Nothing is transmitted; the platforms are made up.
//! Each message: 2 s of carrier, the preamble and marker as BPSK, then the coded message as offset QPSK, root raised cosine 0.5,
//! at 1200 symbol/s, repeated on a schedule with the sequence counter going up.

use super::hrdcp_proto as hp;
use super::proto;
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

const SPAN: i64 = 6;
const OVER: usize = 64;

#[derive(Clone, Debug)]
pub struct HrdcpTx {
    pub freq_hz: f64,
    pub address21: u32,
    pub sequence: u16,
    pub kind: u16,
    pub health: u16,
    pub data: Vec<u8>,
    pub start_sec: f64,
    pub repeat_sec: f64,
    pub carrier_sec: f64,
    /// Symbol clock error.
    pub ppm: f64,
    /// Transmitter frequency error (Hz).
    pub extra_hz: f64,
    pub drift_hz_per_sec: f64,
    /// rms of the signal.
    pub amp: f64,
    pub tail_bytes: usize,
}

impl Default for HrdcpTx {
    fn default() -> Self {
        HrdcpTx {
            freq_hz: 402.3e6,
            address21: 0x2C412,
            sequence: 1,
            kind: 0,
            health: 0x155,
            data: Vec::new(),
            start_sec: 0.5,
            repeat_sec: 0.0,
            carrier_sec: 2.0,
            ppm: 0.0,
            extra_hz: 0.0,
            drift_hz_per_sec: 0.0,
            amp: 0.1,
            tail_bytes: 3,
        }
    }
}

pub const SYNOP: &[u8] = b"SYNOP 06590 32970 10125 20087 39982 40213 58004=\r\n";

pub fn big_data() -> Vec<u8> {
    (0..900u32).map(|i| (i * 37 + 11) as u8).collect()
}

/// The test platforms: a short SYNOP report and a two-frame binary alert.
pub fn test_platforms() -> Vec<HrdcpTx> {
    vec![
        HrdcpTx {
            freq_hz: 402.2945e6,
            address21: 0x2C412,
            data: SYNOP.to_vec(),
            start_sec: 0.5,
            repeat_sec: 12.0,
            ..HrdcpTx::default()
        },
        HrdcpTx {
            freq_hz: 402.3245e6,
            address21: 0x5800A,
            sequence: 300,
            kind: 1,
            health: 0x0F3,
            data: big_data(),
            start_sec: 1.0,
            repeat_sec: 20.0,
            ..HrdcpTx::default()
        },
    ]
}

#[derive(Clone, Debug)]
pub struct GenOptions {
    pub centre_hz: f64,
    /// Eb/N0 of a platform with amp 0.1 (dB); >= 99: no noise.
    pub ebn0_db: f64,
    pub seed: u64,
    pub tx: Vec<HrdcpTx>,
}

impl Default for GenOptions {
    fn default() -> Self {
        GenOptions {
            centre_hz: super::HRDCP_DEFAULT_HZ,
            ebn0_db: 12.0,
            seed: 1,
            tx: test_platforms(),
        }
    }
}

struct Burst {
    kc: i64,
    k0: i64,
    n: i64,
    pre: Vec<i8>,
    di: Vec<i8>,
    dq: Vec<i8>,
    start: f64,
    len_sym: f64,
}

struct Tx {
    t: HrdcpTx,
    b: Burst,
    rep: u32,
}

fn make(t: &HrdcpTx, rep: u32) -> Burst {
    let pre = hp::ref_symbols();
    let kc = (t.carrier_sec * hp::SYMBOL_RATE).round() as i64;
    let k0 = kc + pre.len() as i64;
    let h = hp::Header {
        address: proto::address_word(t.address21),
        sequence: t.sequence.wrapping_add(rep as u16),
        kind: t.kind,
        health: t.health,
        ..hp::Header::default()
    };
    let msg = hp::build_message(h, &t.data);
    let (ib, qb) = hp::conv_encode(&hp::coded_bytes(&msg, t.tail_bytes.max(1)));
    let di: Vec<i8> = ib.iter().map(|&b| if b != 0 { -1 } else { 1 }).collect();
    let dq: Vec<i8> = qb.iter().map(|&b| if b != 0 { -1 } else { 1 }).collect();
    let n = di.len() as i64;
    Burst {
        kc,
        k0,
        n,
        pre,
        di,
        dq,
        start: t.start_sec + rep as f64 * t.repeat_sec,
        len_sym: (k0 + n) as f64 + 1.0,
    }
}

pub struct HrdcpGen {
    mode: ModeId,
    rate: f64,
    centre: f64,
    table: Vec<f32>,
    sigma: f32,
    rng: Rng,
    n: u64,
    tx: Vec<Tx>,
}

impl HrdcpGen {
    pub fn new(mode: ModeId, rate: f64, o: &GenOptions) -> Self {
        let table = (0..(2 * SPAN as usize * OVER + 2))
            .map(|i| hp::rrc(i as f64 / OVER as f64 - SPAN as f64, 0.5) as f32)
            .collect();
        let sigma = if o.ebn0_db < 99.0 {
            (0.01 * rate / (hp::SYMBOL_RATE * 10f64.powf(o.ebn0_db / 10.0)) / 2.0).sqrt() as f32
        } else {
            0.0
        };
        HrdcpGen {
            mode,
            rate,
            centre: o.centre_hz,
            table,
            sigma,
            rng: Rng::new(o.seed),
            n: 0,
            tx: o
                .tx
                .iter()
                .map(|t| Tx {
                    t: t.clone(),
                    b: make(t, 0),
                    rep: 0,
                })
                .collect(),
        }
    }

    /// The length of the i-th platform's message (s).
    pub fn burst_seconds(&self, i: usize) -> f64 {
        self.tx
            .get(i)
            .map_or(0.0, |x| x.b.len_sym / hp::SYMBOL_RATE)
    }

    fn pulse(&self, d: f64) -> f32 {
        let p = (d + SPAN as f64) * OVER as f64;
        if p < 0.0 || p >= (self.table.len() - 1) as f64 {
            return 0.0;
        }
        let j = p as usize;
        let f = (p - j as f64) as f32;
        self.table[j] + f * (self.table[j + 1] - self.table[j])
    }

    fn base(&self, b: &Burst, u: f64) -> (f32, f32) {
        let isym = |k: i64| -> f32 {
            if k < 0 {
                0.0
            } else if k < b.kc {
                1.0
            } else if k < b.k0 {
                b.pre[(k - b.kc) as usize] as f32
            } else if k < b.k0 + b.n {
                b.di[(k - b.k0) as usize] as f32
            } else {
                0.0
            }
        };
        let (mut i, mut q) = (0.0f32, 0.0f32);
        let k0 = u.floor() as i64;
        for k in k0 - SPAN..=k0 + SPAN {
            let p = self.pulse(u - k as f64);
            if p == 0.0 {
                continue;
            }
            let v = isym(k);
            i += v * p;
            if k < b.k0 {
                q += v * p;
            }
        }
        let uq = u - 0.5 - b.k0 as f64;
        let m0 = uq.floor() as i64;
        for m in (m0 - SPAN).max(0)..=(m0 + SPAN).min(b.n - 1) {
            q += b.dq[m as usize] as f32 * self.pulse(uq - m as f64);
        }
        (i, q)
    }
}

impl Generator for HrdcpGen {
    fn mode(&self) -> ModeId {
        self.mode
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for v in out.iter_mut() {
            let t = self.n as f64 / self.rate;
            self.n += 1;
            let mut s = Complex32::default();
            for xi in 0..self.tx.len() {
                let (u, tb) = {
                    let x = &self.tx[xi];
                    let tb = t - x.b.start;
                    (tb * hp::SYMBOL_RATE * (1.0 + x.t.ppm * 1e-6), tb)
                };
                if u > self.tx[xi].b.len_sym + SPAN as f64 {
                    if self.tx[xi].t.repeat_sec > 0.0 {
                        let rep = self.tx[xi].rep + 1;
                        let b = make(&self.tx[xi].t, rep);
                        self.tx[xi].b = b;
                        self.tx[xi].rep = rep;
                    }
                    continue;
                }
                if u < -(SPAN as f64) {
                    continue;
                }
                let x = &self.tx[xi];
                let f = x.t.freq_hz - self.centre + x.t.extra_hz;
                let ph = 2.0 * PI * ((f * t) % 1.0 + 0.5 * x.t.drift_hz_per_sec * tb * tb);
                let (i, q) = self.base(&x.b, u);
                let a = (x.t.amp / 2f64.sqrt()) as f32;
                s +=
                    Complex32::new(i * a, q * a) * Complex32::new(ph.cos() as f32, ph.sin() as f32);
            }
            *v = s;
        }
        self.rng.add_noise(out, self.sigma);
    }
}
