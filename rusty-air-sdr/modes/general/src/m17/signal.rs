// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! M17 test signal (port of `core/src/m17/m17_gen.cpp`): whole transmissions as RRC-shaped 4FSK (800 Hz per level), a voice stream
//! with a text META and Codec 2 speech of a synthetic voice, an SMS packet, a voice + data stream with a moving GNSS position, and an
//! encrypted stream, with gaps between them.

use super::proto::{self as p, Gnss, Lsf};
use super::rx::{FS, ID};
use crate::common::{FmMod, Rng, add_noise, noise_var, rrc_taps};
use codec2::{Codec2, Codec2Mode};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

const SPS: usize = 10;

/// A synthetic voice at 8 kHz: a glottal pulse train (pitch gliding 100 - 170 Hz) through three formant resonators that move between
/// vowels, with a syllable rhythm: something speech-like for Codec 2 to code.
struct Voice {
    t: f64,
    ph: f64,
    y1: [f64; 3],
    y2: [f64; 3],
    rng: Rng,
}

impl Voice {
    fn new(seed: u64) -> Voice {
        Voice {
            t: 0.0,
            ph: 0.0,
            y1: [0.0; 3],
            y2: [0.0; 3],
            rng: Rng::new(seed),
        }
    }
    fn next(&mut self) -> i16 {
        const F: [[f64; 3]; 5] = [
            [730.0, 1090.0, 2440.0],
            [270.0, 2290.0, 3010.0],
            [530.0, 1840.0, 2480.0],
            [570.0, 840.0, 2410.0],
            [300.0, 870.0, 2240.0],
        ];
        let fs = 8000.0;
        self.t += 1.0 / fs;
        let pitch = 135.0 + 35.0 * (2.0 * PI * 0.7 * self.t).sin();
        self.ph += pitch / fs;
        let mut x = 0.0;
        if self.ph >= 1.0 {
            self.ph -= 1.0;
            x = 1.0;
        }
        x += 0.02 * f64::from(self.rng.gauss());
        let seg = self.t * 4.0;
        let a = (seg as usize) % 5;
        let b = (a + 1) % 5;
        let f = seg - seg.floor();
        let mut out = 0.0;
        for k in 0..3 {
            let fc = F[a][k] * (1.0 - f) + F[b][k] * f;
            let bw = 80.0 + 40.0 * k as f64;
            let r = (-PI * bw / fs).exp();
            let c = 2.0 * r * (2.0 * PI * fc / fs).cos();
            let y = x + c * self.y1[k] - r * r * self.y2[k];
            self.y2[k] = self.y1[k];
            self.y1[k] = y;
            out += y * [1.0, 0.6, 0.3][k];
        }
        let env = 0.25 + 0.75 * (2.0 * PI * 1.9 * self.t).sin().abs().powf(0.6);
        (out * env * 1400.0).clamp(-32000.0, 32000.0) as i16
    }
}

/// One transmission of the test schedule.
#[derive(Clone, Debug, Default)]
pub struct GenTx {
    pub packet: bool,
    pub src: String,
    pub dst: String,
    pub can: u16,
    /// 1 data, 2 voice 3200, 3 voice + data 1600.
    pub data_type: u16,
    /// 0 none, 2 AES.
    pub enc: u16,
    pub enc_sub: u16,
    /// META: 0 text, 1 GNSS, 2 extended callsigns.
    pub meta: u16,
    pub text: String,
    pub gnss: Gnss,
    pub ext1: String,
    pub ext2: String,
    pub dur_s: f64,
    pub gap_s: f64,
}

pub fn test_schedule() -> Vec<GenTx> {
    vec![
        GenTx {
            src: "N0CALL".into(),
            dst: "@ALL".into(),
            data_type: 2,
            text: "RustyAirSDR M17 test signal, 73".into(),
            dur_s: 3.0,
            gap_s: 0.8,
            ..GenTx::default()
        },
        GenTx {
            packet: true,
            src: "N0CALL".into(),
            dst: "TEST1".into(),
            text: "Hello from the RustyAirSDR M17 test signal".into(),
            gap_s: 0.8,
            ..GenTx::default()
        },
        GenTx {
            src: "N0CALL/P".into(),
            dst: "ECHO".into(),
            can: 3,
            data_type: 3,
            meta: 1,
            gnss: Gnss {
                source: 15,
                station: 1,
                pos_valid: true,
                alt_valid: true,
                vel_valid: true,
                radius: 2,
                lat: 48.2085,
                lon: 16.3725,
                alt_m: 180.0,
                speed_kmh: 36.0,
                bearing: 90,
            },
            dur_s: 2.4,
            gap_s: 0.8,
            ..GenTx::default()
        },
        GenTx {
            src: "N0CALL".into(),
            dst: "@ALL".into(),
            can: 5,
            data_type: 2,
            enc: 2,
            enc_sub: 2,
            dur_s: 1.2,
            gap_s: 1.2,
            ..GenTx::default()
        },
    ]
}

/// The symbols of one transmission: preamble, LSF, stream or packet frames, end of transmission.
pub fn tx_symbols(tx: &GenTx, seed: u64) -> Vec<i8> {
    let mut sym: Vec<i8> = (0..192).map(|i| if i % 2 == 1 { -3 } else { 3 }).collect();
    let mut rng = Rng::new(seed.wrapping_mul(7919).wrapping_add(3));
    let clear = tx.packet || tx.enc == 0;
    let mut l = Lsf {
        src: p::encode_callsign(&tx.src),
        dst: p::encode_callsign(&tx.dst),
        typ: if tx.packet {
            p::make_type(false, 0, 0, 0, tx.can)
        } else {
            p::make_type(
                true,
                tx.data_type,
                tx.enc,
                if clear { tx.meta } else { tx.enc_sub },
                tx.can,
            )
        },
        meta: [0; 14],
    };
    let set_meta = |l: &mut Lsf, rng: &mut Rng, superframe: usize| {
        l.meta = [0; 14];
        if !clear {
            l.meta.iter_mut().for_each(|b| *b = rng.byte()); // a nonce
            return;
        }
        if tx.packet {
            return;
        }
        match tx.meta {
            0 if !tx.text.is_empty() => p::text_block_pack(
                &tx.text,
                superframe % p::text_block_count(&tx.text),
                &mut l.meta,
            ),
            1 => {
                let mut g = tx.gnss;
                if g.vel_valid {
                    let d = g.speed_kmh / 3.6 * superframe as f64 * 0.24; // move along the bearing
                    let br = f64::from(g.bearing) * PI / 180.0;
                    g.lat += d * br.cos() / 111_320.0;
                    g.lon += d * br.sin() / (111_320.0 * (g.lat * PI / 180.0).cos());
                }
                l.meta = p::gnss_pack(&g);
            }
            2 => {
                let a = p::encode_callsign(&tx.ext1);
                let b = if tx.ext2.is_empty() {
                    0
                } else {
                    p::encode_callsign(&tx.ext2)
                };
                for i in 0..6 {
                    l.meta[i] = (a >> (40 - 8 * i)) as u8;
                    l.meta[6 + i] = (b >> (40 - 8 * i)) as u8;
                }
            }
            _ => {}
        }
    };
    set_meta(&mut l, &mut rng, 0);
    let mut lsf = p::lsf_pack(&l);
    sym.extend_from_slice(&p::frame_symbols(p::SYNC_LSF, &p::build_lsf(&lsf)));
    if tx.packet {
        let mut d = vec![0x05u8];
        d.extend_from_slice(tx.text.as_bytes());
        d.push(0);
        let c = p::crc16(&d);
        d.push((c >> 8) as u8);
        d.push(c as u8);
        let nf = d.len().div_ceil(25);
        for k in 0..nf {
            let mut ch = [0u8; 25];
            let o = k * 25;
            let n = 25.min(d.len() - o);
            ch[..n].copy_from_slice(&d[o..o + n]);
            let eof = k == nf - 1;
            let bits = p::build_packet(&ch, eof, if eof { n } else { k });
            sym.extend_from_slice(&p::frame_symbols(p::SYNC_PACKET, &bits));
        }
    } else {
        let nf = ((tx.dur_s / 0.04).round() as usize).max(1);
        let mut c2 = if clear && tx.data_type >= 2 {
            Some(Codec2::new(if tx.data_type == 3 {
                Codec2Mode::MODE_1600
            } else {
                Codec2Mode::MODE_3200
            }))
        } else {
            None
        };
        let mut v = Voice::new(seed);
        let data_text = b"M17 data stream from the RustyAirSDR test signal. ";
        let mut dpos = 0;
        for fnum in 0..nf {
            if fnum > 0 && fnum % 6 == 0 {
                set_meta(&mut l, &mut rng, fnum / 6); // a new META at each superframe
                lsf = p::lsf_pack(&l);
            }
            let mut pl = [0u8; 16];
            if !clear {
                pl.iter_mut().for_each(|b| *b = rng.byte());
            } else if let Some(c) = c2.as_mut() {
                let spf = c.samples_per_frame();
                let mut pcm = vec![0i16; spf];
                let per = if tx.data_type == 3 { 1 } else { 2 };
                for k in 0..per {
                    pcm.iter_mut().for_each(|s| *s = v.next());
                    c.encode(&mut pl[8 * k..8 * k + 8], &pcm);
                }
                if tx.data_type == 3 {
                    for k in 0..8 {
                        pl[8 + k] = data_text[dpos % data_text.len()];
                        dpos += 1;
                    }
                }
            } else {
                for k in 0..16 {
                    pl[k] = data_text[dpos % data_text.len()];
                    dpos += 1;
                }
            }
            let fnw = (fnum as u16 & 0x7FFF) | if fnum == nf - 1 { 0x8000 } else { 0 };
            let bits = p::build_stream(&lsf, fnum % 6, fnw, &pl);
            sym.extend_from_slice(&p::frame_symbols(p::SYNC_STREAM, &bits));
        }
    }
    let eot = p::sync_symbols(p::SYNC_EOT);
    for _ in 0..24 {
        sym.extend_from_slice(&eot);
    }
    sym
}

pub struct M17Gen {
    txs: Vec<GenTx>,
    idx: usize,
    seed: u64,
    rrc: Vec<f32>,
    gain: f32,
    m: FmMod,
    rng: Rng,
    var: f32,
    /// Deviation scale (1.0 = 800 Hz per level).
    pub dev_scale: f32,
}

impl M17Gen {
    /// `snr_db`: noise in 9 kHz (None: clean).
    pub fn new(txs: Vec<GenTx>, snr_db: Option<f32>, seed: u64) -> M17Gen {
        let rrc = rrc_taps(SPS, 8, 0.5);
        let s: f32 = rrc.iter().sum();
        let mut m = FmMod::new(FS, 0.5);
        m.silence((0.2 * FS) as usize);
        M17Gen {
            txs,
            idx: 0,
            seed,
            gain: SPS as f32 / s, // a constant symbol gives its own value
            rrc,
            m,
            rng: Rng::new(seed ^ 0x17),
            var: snr_db.map_or(0.0, |s| noise_var(0.5, s, 9_000.0, FS)),
            dev_scale: 1.0,
        }
    }
}

impl Generator for M17Gen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let (txs, rrc, gain, dev) = (&self.txs, &self.rrc, self.gain, 800.0 * self.dev_scale);
        let (idx, seed) = (&mut self.idx, self.seed);
        self.m.generate(out, |m| {
            if txs.is_empty() {
                m.silence(4800);
                return;
            }
            let tx = &txs[*idx % txs.len()];
            let sym = tx_symbols(tx, seed + *idx as u64);
            let l = rrc.len();
            let mut y = vec![0f32; sym.len() * SPS + l];
            for (k, &s) in sym.iter().enumerate() {
                for j in 0..l {
                    y[k * SPS + j] += f32::from(s) * rrc[j] * gain;
                }
            }
            for v in y {
                m.push(v * dev);
            }
            m.silence((tx.gap_s * FS) as usize);
            *idx += 1;
        });
        add_noise(&mut self.rng, out, self.var);
    }
}
