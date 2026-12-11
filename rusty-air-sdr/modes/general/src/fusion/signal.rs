// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Yaesu System Fusion test signal (port of `core/src/fusion/fusion_gen.cpp`): whole transmissions (header, communication frames,
//! terminator) of V/D mode 1, V/D mode 2 and voice FR, pseudo-random voice sub-frames, slow data with a GPS block, as C4FM
//! (raised cosine, alpha 0.35, 900 Hz per level).

use super::proto::*;
use super::rx::{FS, ID};
use crate::common::{FmMod, Rng, add_noise, noise_var};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

/// The bytes of voice sub-frame `sub` of communication frame `frame` (9, 7 or 18 bytes by kind 1, 2, 3).
pub fn voice_bytes(seed: u32, frame: usize, sub: usize, kind: u8) -> Vec<u8> {
    let mut x = seed
        .wrapping_mul(2_654_435_761)
        .wrapping_add((frame as u32).wrapping_mul(40503))
        .wrapping_add((sub as u32).wrapping_mul(9973))
        .wrapping_add(12345);
    let n = match kind {
        1 => 9,
        2 => 7,
        _ => 18,
    };
    let mut v: Vec<u8> = (0..n)
        .map(|_| {
            x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (x >> 24) as u8
        })
        .collect();
    if kind == 2 {
        v[6] &= 0x80; // 49 bits: seven bits of padding
    }
    v
}

#[derive(Clone, Debug)]
pub struct GenParams {
    pub dest: String,
    pub src: String,
    pub down: String,
    pub up: String,
    pub rem: [String; 4],
    /// Slow data: V/D mode 1 up to 100 bytes, V/D mode 2 up to 20, data FR up to 260.
    pub slow: Vec<u8>,
    pub dt: u8,
    pub comm_frames: usize,
    pub cm: u8,
    pub mr: u8,
    pub sql_off: u8,
    pub sql_code: u8,
    pub seed: u32,
    pub gap_s: f64,
}

impl Default for GenParams {
    fn default() -> Self {
        GenParams {
            dest: "CQCQCQ".into(),
            src: "N0CALL".into(),
            down: String::new(),
            up: String::new(),
            rem: Default::default(),
            slow: Vec::new(),
            dt: 0,
            comm_frames: 8,
            cm: 0,
            mr: 0,
            sql_off: 1,
            sql_code: 0,
            seed: 1,
            gap_s: 0.8,
        }
    }
}

pub fn test_schedule() -> Vec<GenParams> {
    let mut slow = gps_block(54.6872, 25.2797, 0x30);
    slow.extend_from_slice(b"RustyAirSDR Fusion test 73");
    vec![
        GenParams {
            src: "LY1TST".into(),
            dest: "CQCQCQ".into(),
            down: "LY0VNO".into(),
            rem: ["G0abc".into(), "12345".into(), String::new(), String::new()],
            slow,
            dt: 0,
            comm_frames: 24,
            seed: 1,
            ..GenParams::default()
        },
        GenParams {
            src: "N0CALL".into(),
            dest: "ALL".into(),
            slow: b"Hello V/D mode 2".to_vec(),
            dt: 2,
            comm_frames: 16,
            sql_off: 0,
            sql_code: 42,
            seed: 2,
            ..GenParams::default()
        },
        GenParams {
            src: "N0CALL".into(),
            dest: "CQCQCQ".into(),
            dt: 3,
            comm_frames: 6,
            seed: 3,
            gap_s: 1.0,
            ..GenParams::default()
        },
    ]
}

fn field(s: &str, n: usize) -> Vec<u8> {
    pad_field(s, n)
}

/// Header + communication frames + terminator as bits; the content of each frame goes to `frames` too.
pub fn transmission_bits(p: &GenParams, frames: &mut Vec<FrameContent>) -> Vec<u8> {
    frames.clear();
    let csd1 = [field(&p.dest, 10), field(&p.src, 10)].concat();
    let csd2 = [field(&p.down, 10), field(&p.up, 10)].concat();
    let csd3: Vec<u8> = p.rem.iter().flat_map(|r| field(r, 5)).collect();
    let chunk = if p.dt == 2 { 10 } else { 20 };
    let max_slow = match p.dt {
        0 => 100,
        2 => 20,
        1 => 260,
        _ => 0,
    };
    let slow = &p.slow[..p.slow.len().min(max_slow)];
    let dt_units: Vec<Vec<u8>> = slow
        .chunks(chunk)
        .map(|c| {
            let mut v = c.to_vec();
            v.resize(chunk, b' ');
            v
        })
        .collect();
    let f = Fich {
        cm: p.cm,
        mr: p.mr,
        dt: p.dt,
        sql_off: p.sql_off,
        sql_code: p.sql_code,
        cs: 2,
        ..Fich::default()
    };
    let mut bits = Vec::new();
    let mut emit = |c: FrameContent, frames: &mut Vec<FrameContent>| {
        if let Some(b) = build_frame_bits(&c) {
            bits.extend(b);
            frames.push(c);
        }
    };
    let h = FrameContent {
        fich: Fich { fi: 0, ..f },
        units: vec![csd1.clone(), csd2.clone()],
        ..FrameContent::default()
    };
    emit(h.clone(), frames);
    let (mut seq, per_frame): (Vec<Vec<u8>>, usize) = match p.dt {
        0 => (vec![csd1.clone(), csd2.clone(), csd3.clone()], 1),
        2 => (
            vec![
                field(&p.dest, 10),
                field(&p.src, 10),
                field(&p.down, 10),
                field(&p.up, 10),
                [field(&p.rem[0], 5), field(&p.rem[1], 5)].concat(),
                [field(&p.rem[2], 5), field(&p.rem[3], 5)].concat(),
            ],
            1,
        ),
        1 => (vec![csd1.clone(), csd2.clone(), csd3.clone()], 2),
        _ => (Vec::new(), 1),
    };
    if p.dt != 3 {
        seq.extend(dt_units);
    }
    if p.dt == 1 && seq.len() % 2 == 1 {
        seq.push(field("", 20));
    }
    let cycle = (seq.len() / per_frame).max(1);
    for k in 0..p.comm_frames {
        let mut c = FrameContent {
            fich: Fich { fi: 1, ..f },
            ..FrameContent::default()
        };
        if p.dt == 3 {
            c.fich.fn_ = 0;
            c.fich.ft = u8::from(k == 0);
            if k == 0 {
                c.units = vec![csd3.clone()];
                for s in 0..2 {
                    c.voice.push(VoiceUnit {
                        kind: 3,
                        bytes: voice_bytes(p.seed, k, s, 3),
                    });
                }
            } else {
                for s in 0..5 {
                    c.voice.push(VoiceUnit {
                        kind: 3,
                        bytes: voice_bytes(p.seed, k, s, 3),
                    });
                }
            }
        } else {
            let fnum = k % cycle;
            c.fich.fn_ = fnum as u8;
            c.fich.ft = (cycle - 1) as u8;
            for u in 0..per_frame {
                c.units.push(seq[fnum * per_frame + u].clone());
            }
            if p.dt == 0 || p.dt == 2 {
                let kind = if p.dt == 0 { 1 } else { 2 };
                for s in 0..5 {
                    c.voice.push(VoiceUnit {
                        kind,
                        bytes: voice_bytes(p.seed, k, s, kind),
                    });
                }
            }
        }
        emit(c, frames);
    }
    let mut t = h;
    t.fich.fi = 2;
    emit(t, frames);
    bits
}

fn rc(t: f64) -> f64 {
    const ALPHA: f64 = 0.35;
    let a = t.abs();
    if a >= 4.0 {
        return 0.0;
    }
    let s = if a < 1e-9 {
        1.0
    } else {
        (PI * t).sin() / (PI * t)
    };
    let d = 1.0 - 4.0 * ALPHA * ALPHA * t * t;
    let c = if d.abs() < 1e-6 {
        PI / 4.0
    } else {
        (PI * ALPHA * t).cos() / d
    };
    s * c
}

pub struct FusionGen {
    txs: Vec<GenParams>,
    idx: usize,
    m: FmMod,
    rng: Rng,
    var: f32,
}

impl FusionGen {
    /// `snr_db`: noise in 12.5 kHz (None: clean).
    pub fn new(txs: Vec<GenParams>, snr_db: Option<f32>, seed: u64) -> FusionGen {
        let mut m = FmMod::new(FS, 0.5);
        m.silence((0.2 * FS) as usize);
        FusionGen {
            txs,
            idx: 0,
            m,
            rng: Rng::new(seed),
            var: snr_db.map_or(0.0, |s| noise_var(0.5, s, 12_500.0, FS)),
        }
    }
}

impl Generator for FusionGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let (txs, idx) = (&self.txs, &mut self.idx);
        self.m.generate(out, |m| {
            if txs.is_empty() {
                m.silence(4800);
                return;
            }
            let p = &txs[*idx % txs.len()];
            let mut frames = Vec::new();
            let bits = transmission_bits(p, &mut frames);
            // 40 symbols of +1 level before and after (the idle carrier), as the C++ modulator
            let idle = 40;
            let nsym = bits.len() / 2;
            let mut lvl = vec![0f64; nsym + 2 * idle + 8];
            for i in 0..nsym {
                lvl[idle + 4 + i] = f64::from(dibit_level(bits[2 * i] * 2 + bits[2 * i + 1]));
            }
            let sps = 10.0;
            let total = (lvl.len() as f64 * sps) as usize;
            for n in 0..total {
                let t = n as f64 / sps;
                let c = t.floor() as i64;
                let mut f = 0.0;
                for k in c - 4..=c + 4 {
                    if k >= 0 && (k as usize) < lvl.len() {
                        f += lvl[k as usize] * 900.0 * rc(t - (k as f64 + 0.5));
                    }
                }
                m.push(f as f32);
            }
            m.silence((p.gap_s * FS) as usize);
            *idx += 1;
        });
        add_noise(&mut self.rng, out, self.var);
    }
}
