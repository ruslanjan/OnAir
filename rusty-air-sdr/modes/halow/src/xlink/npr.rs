// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! New Packet Radio (NPR-70, F4HDK) sync detection on 70 cm: Si4463 4(G)FSK at 50, 100, 180, 300 or 500 ksym/s with a
//! standard preamble and a 3-byte sync word that carries the radio network id. Structure only: the length byte and payload are
//! whitened by the chip's PN generator, whose bit arrangement is not published, so frames are detected and counted but not
//! read. Port of core/src/xlink/npr.cpp (modem parameters from the NPR-70 firmware's Si4463 configuration, GPL-3, F4HDK).

use super::rx::Row;
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_dsp::Resampler;
use std::f64::consts::PI;

pub const SYMBOL_RATES: [f64; 5] = [50e3, 100e3, 180e3, 300e3, 500e3];
const HASH: [u8; 16] = [
    0x33, 0x36, 0x39, 0x3C, 0x63, 0x66, 0x69, 0x6C, 0x93, 0x96, 0x99, 0x9C, 0xC3, 0xC6, 0xC9, 0xCC,
];
const SPS: usize = 4;

fn level_of(pair: u32) -> i32 {
    match pair & 3 {
        0 => -3,
        1 => -1,
        3 => 1,
        _ => 3,
    }
}

/// The 3-byte sync word of network 0 .. 15.
pub fn sync_word(net: usize) -> u32 {
    0x45 << 16 | 0xD2 << 8 | u32::from(HASH[net & 15])
}

pub fn network_of_hash(h: u8) -> Option<usize> {
    HASH.iter().position(|&x| x == h)
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Hit {
    pub rate_index: usize,
    pub network: Option<usize>,
    pub offset_hz: f64,
    pub metric: f32,
    pub at: i64,
}

struct Pat {
    q: [[f32; 16]; 12],
    ep: [f32; 16],
}

fn pat() -> &'static Pat {
    static P: std::sync::OnceLock<Pat> = std::sync::OnceLock::new();
    P.get_or_init(|| {
        let mut t = Pat {
            q: [[0.0; 16]; 12],
            ep: [0.0; 16],
        };
        for net in 0..16 {
            let w = sync_word(net);
            let p: Vec<f32> = (0..12)
                .map(|i| level_of(w >> (22 - 2 * i)) as f32)
                .collect();
            let pm = p.iter().sum::<f32>() / 12.0;
            for s in 0..12 {
                t.q[s][net] = p[s] - pm;
                t.ep[net] += (p[s] - pm) * (p[s] - pm);
            }
        }
        t
    })
}

/// Slides over one symbol-rate chain (discriminator phase steps at 4 samples per symbol) and reports sync hits.
pub struct SyncFinder {
    rate: usize,
    h: Vec<f32>,
    base: i64,
    last: i64,
    pend: Hit,
}

impl SyncFinder {
    pub fn new(rate_index: usize) -> Self {
        SyncFinder {
            rate: rate_index,
            h: Vec::new(),
            base: 0,
            last: -100_000,
            pend: Hit::default(),
        }
    }

    pub fn feed(&mut self, d: &[f32], out: &mut Vec<Hit>) {
        let pt = pat();
        self.h.extend_from_slice(d);
        const PRE: usize = 16 * 4;
        const SYNC_LEN: usize = 12 * SPS;
        let min_len = PRE + SYNC_LEN + 8;
        let mut i = 0;
        while i + min_len <= self.h.len() {
            let sy = i + PRE;
            let h = &self.h;
            let mut v = [0f32; 12];
            for s in 0..12 {
                v[s] = h[sy + s * SPS + 1] + h[sy + s * SPS + 2];
            }
            let m = v.iter().sum::<f32>() / 12.0;
            let mut en = 0f32;
            for x in v.iter_mut() {
                *x -= m;
                en += *x * *x;
            }
            let at = self.base + (i + PRE) as i64;
            i += 1;
            if en < 1e-9 {
                continue;
            }
            let mut c = [0f32; 16];
            for s in 0..12 {
                for net in 0..16 {
                    c[net] += v[s] * pt.q[s][net];
                }
            }
            let cand = (0..16).any(|n| c[n] > 0.0 && c[n] * c[n] >= 0.86 * 0.86 * (en * pt.ep[n]));
            let (mut best_n, mut best_c) = (None, 0f32);
            if cand {
                for n in 0..16 {
                    let nc = c[n] / (en * pt.ep[n]).sqrt();
                    if nc > best_c {
                        best_c = nc;
                        best_n = Some(n);
                    }
                }
            }
            if self.pend.network.is_some() && at > self.pend.at + 8 {
                out.push(self.pend);
                self.last = self.pend.at;
                self.pend = Hit::default();
            }
            if best_c < 0.93 || best_n.is_none() || at - self.last < (12 * SPS) as i64 {
                continue;
            }
            // the preamble before the sync: alternating on the outer deviation
            let pre = |s: usize| h[sy - SPS * (12 - s) + 1] + h[sy - SPS * (12 - s) + 2];
            let mp = (0..12).map(pre).sum::<f32>() / 12.0;
            let want = (PI / 2.0) as f32;
            let (mut alt, mut sized) = (0, 0);
            for s in 0..12 {
                let x = pre(s) - mp;
                if if s & 1 == 1 { x > 0.0 } else { x < 0.0 } {
                    alt += 1;
                }
                if x.abs() > 0.55 * want && x.abs() < 1.45 * want {
                    sized += 1;
                }
            }
            if (alt != 0 && alt != 12) || sized < 11 {
                continue;
            }
            if best_c > self.pend.metric {
                self.pend = Hit {
                    rate_index: self.rate,
                    network: best_n,
                    metric: best_c,
                    at,
                    offset_hz: f64::from(mp) / 2.0 / (2.0 * PI)
                        * (SYMBOL_RATES[self.rate] * SPS as f64),
                };
            }
        }
        if i > 0 {
            self.base += i as i64;
            self.h.drain(..i);
        }
    }
}

struct Chain {
    sr: f64,
    rs: Option<Resampler>,
    out: Vec<Complex32>,
    phase: Vec<f32>,
    prev: Complex32,
    f: SyncFinder,
}

/// Every symbol rate the input rate holds, each at 4 samples per symbol.
pub struct NprRx {
    chains: Vec<Chain>,
    hits: Vec<Hit>,
}

impl NprRx {
    pub fn new(fs: f64) -> Self {
        let chains = SYMBOL_RATES
            .iter()
            .enumerate()
            .filter(|&(_, &sr)| fs >= 4.0 * sr - 1.0)
            .map(|(i, &sr)| Chain {
                sr,
                rs: ((fs - 4.0 * sr).abs() > 1.0)
                    .then(|| Resampler::with_passband(fs, 4.0 * sr, 0.65)),
                out: Vec::new(),
                phase: Vec::new(),
                prev: Complex32::new(1.0, 0.0),
                f: SyncFinder::new(i),
            })
            .collect();
        NprRx {
            chains,
            hits: Vec::new(),
        }
    }

    pub fn feed(&mut self, x: &[Complex32], rows: &mut Vec<Row>) {
        for c in &mut self.chains {
            let y: &[Complex32] = match &mut c.rs {
                Some(r) => {
                    r.process(x, &mut c.out);
                    &c.out
                }
                None => x,
            };
            c.phase.clear();
            for &v in y {
                c.phase.push((v * c.prev.conj()).arg());
                c.prev = v;
            }
            self.hits.clear();
            c.f.feed(&c.phase, &mut self.hits);
            for h in &self.hits {
                let net = h.network.unwrap_or(0);
                rows.push(Row {
                    proto: "NPR-70",
                    id: format!("network {net}"),
                    kind: "sync".into(),
                    detail: format!(
                        "{:.0} ksym/s 4GFSK, sync word 45 D2 {:02X}, payload whitened",
                        c.sr / 1e3,
                        sync_word(net) & 0xFF
                    ),
                    cfo_hz: h.offset_hz,
                    ..Row::default()
                });
            }
        }
    }
}

/// Test signal: one frame at `sps` samples per symbol: preamble, sync, then `payload` bytes (as levels, not whitened).
pub fn tx_frame(network: usize, payload: &[u8], sps: usize) -> Vec<Complex32> {
    let mut levels: Vec<i32> = (0..40).map(|i| if i & 1 == 1 { -3 } else { 3 }).collect();
    let w = sync_word(network);
    levels.extend((0..12).map(|i| level_of(w >> (22 - 2 * i))));
    for &b in payload {
        for i in [6, 4, 2, 0] {
            levels.push(level_of(u32::from(b) >> i));
        }
    }
    let dev = 0.5;
    let g: Vec<f64> = (0..4 * sps + 1)
        .map(|i| {
            let t = (i as f64 - 2.0 * sps as f64) / sps as f64;
            let sig = 2f64.ln().sqrt() / (2.0 * PI * 0.5);
            (-t * t / (2.0 * sig * sig)).exp()
        })
        .collect();
    let s2: f64 = g.iter().sum();
    let mut freq = vec![0f64; levels.len() * sps + g.len()];
    for (k, &l) in levels.iter().enumerate() {
        for (j, gj) in g.iter().enumerate() {
            for r in 0..sps {
                freq[k * sps + r + j] += f64::from(l) / 3.0 * dev * gj / s2;
            }
        }
    }
    let mut ph = 0f64;
    freq.iter()
        .map(|f| {
            ph += 2.0 * PI * f / sps as f64;
            Complex32::new(ph.cos() as f32, ph.sin() as f32)
        })
        .collect()
}
