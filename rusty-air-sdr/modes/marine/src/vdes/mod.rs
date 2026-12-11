// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! VDES (ITU-R M.2092): ASM messages on channels 2027 / 2028 (161.950 / 162.000 MHz, GMSK 9.6 kbit/s with the AIS
//! framing, CRC checked) decoded, AIS-like ones with their position; VDE-TER bursts on the 100 kHz channels of
//! 157.2 and 161.8 MHz detected with bandwidth (25 / 50 / 100 kHz from the 25 kHz sub-channels they occupy), level,
//! carrier offset and modulation class (pi/4-QPSK, 8PSK or 16QAM from the symbol statistics); VDE-TER content is
//! not decoded. Port of core/src/vdes (vdes_rx.cpp, vdes_gen.cpp); the ASM physical layer is the AIS one (gmsk.rs).
//!
//! Input: 480 kHz complex centred on the tuned frequency (161.9 MHz by default: the ASM channels at +50 and +100
//! kHz, the 161.8 MHz VDE-TER channel at -100 kHz). Channels outside the span are skipped.

pub use rusty_air_sdr_ais_phy as gmsk;

#[cfg(test)]
mod tests;

use crate::util::Rng;
use rusty_air_sdr_core::{
    Complex32, Decode, Generator, Hz, ModeId, Receiver, RxOutput, RxStatus, TableOut,
};
use rusty_air_sdr_dsp::{FirDecimator, Mixer};
use rusty_air_sdr_mode_cw::common::FftPlan;
use rusty_air_sdr_proto::mmsi::acceptable_ais;
use rusty_air_sdr_proto::msg::{Msg, decode_message};
use std::collections::VecDeque;
use std::f64::consts::PI;

mod bands;
mod burst;
mod generator;

pub use bands::*;
pub use generator::*;

pub const ID: ModeId = ModeId("vdes");
pub const RATE: f64 = 480_000.0;
pub const DEFAULT_DIAL: f64 = 161.9e6;
pub const ASM_HZ: [f64; 2] = [161.950e6, 162.000e6];
pub const VDE_BAND_HZ: [f64; 2] = [157.2e6, 161.8e6];
pub const SYM_RATE_25: f64 = 19_200.0;
pub const ROLLOFF: f64 = 0.3;

// ---- ASM
const KW: usize = 24;
const RING: usize = 1 << 15;
const NB_BLOCK: usize = 960;
const NB_BLOCKS: usize = 64;
const MAX_BURST: usize = 14_400;
const PRE: usize = 480;
const POST: usize = 120;

// ---- VDE-TER
const WORK: f64 = 240_000.0;
const NF: usize = 256;
const HOP: usize = 128;
const DF: f64 = WORK / NF as f64;
const VRING: usize = 1 << 17;
const WARM_FRAMES: usize = 300;
const ON_RATIO: f64 = 3.2;
const OFF_RATIO: f64 = 2.0;
const END_FRAMES: i32 = 4;
const MIN_FRAMES: i32 = 12;
const MAX_FRAMES: i32 = 900;

pub const MOD_NAMES: [&str; 4] = ["unknown", "pi/4-QPSK", "8PSK", "16QAM"];

/// One ASM channel: mixed to 0 Hz, 48 kHz, a power detector cutting bursts for the AIS physical layer.
struct AsmChan {
    letter: char,
    on: bool,
    mix: Mixer,
    dec: FirDecimator<Complex32>,
    buf: Vec<Complex32>,
    ring: Vec<Complex32>,
    total: usize,
    pw: VecDeque<f32>,
    pw_sum: f64,
    blk_sum: f64,
    blk_n: usize,
    blocks: VecDeque<f64>,
    nf: f64,
    burst: Option<usize>,
    pending: VecDeque<(usize, usize)>,
}

impl AsmChan {
    fn new(letter: char) -> AsmChan {
        AsmChan {
            letter,
            on: false,
            mix: Mixer::new(RATE, 0.0),
            dec: FirDecimator::new(10, 0.8),
            buf: Vec::new(),
            ring: vec![Complex32::default(); RING],
            total: 0,
            pw: VecDeque::new(),
            pw_sum: 0.0,
            blk_sum: 0.0,
            blk_n: 0,
            blocks: VecDeque::new(),
            nf: 0.0,
            burst: None,
            pending: VecDeque::new(),
        }
    }

    /// The samples in, the bursts out: (segment, core start, core end, SNR dB).
    fn process(&mut self, x: &[Complex32], cut: &mut Vec<(Vec<Complex32>, usize, usize, f64)>) {
        let mut m = std::mem::take(&mut self.buf);
        self.mix.process(x, &mut m);
        let mut y = Vec::new();
        self.dec.process(&m, &mut y);
        self.buf = m;
        for v in y {
            self.ring[self.total % RING] = v;
            self.total += 1;
            let p = v.norm_sqr();
            self.pw.push_back(p);
            self.pw_sum += f64::from(p);
            if self.pw.len() > KW {
                self.pw_sum -= f64::from(self.pw.pop_front().unwrap_or(0.0));
            }
            let ps = (self.pw_sum / KW as f64).max(0.0);
            self.blk_sum += f64::from(p);
            self.blk_n += 1;
            if self.blk_n == NB_BLOCK {
                self.blocks.push_back(self.blk_sum / NB_BLOCK as f64);
                if self.blocks.len() > NB_BLOCKS {
                    self.blocks.pop_front();
                }
                self.nf = self.blocks.iter().copied().fold(f64::INFINITY, f64::min);
                self.blk_sum = 0.0;
                self.blk_n = 0;
            }
            if self.blocks.is_empty() || !(self.nf > 0.0) {
                continue;
            }
            let i = self.total - 1;
            match self.burst {
                None => {
                    if ps > 5.0 * self.nf {
                        self.burst = Some(i.saturating_sub(KW));
                    }
                }
                Some(s) => {
                    if ps < 2.0 * self.nf || i - s > MAX_BURST {
                        self.pending.push_back((s, i));
                        self.burst = None;
                    }
                }
            }
            while let Some(&(s, e)) = self.pending.front() {
                if self.total < e + POST {
                    break;
                }
                self.pending.pop_front();
                if e < s + 40 {
                    continue;
                }
                let oldest = self.total.saturating_sub(RING);
                let s0 = s.saturating_sub(PRE).max(oldest);
                let e0 = (e + POST).min(self.total);
                if e0 <= s0 + 200 {
                    continue;
                }
                let seg: Vec<Complex32> = (s0..e0).map(|k| self.ring[k % RING]).collect();
                let (c0, c1) = (s - s0.min(s), e - s0);
                let a = (c0 + KW).min(seg.len());
                let b = c1.saturating_sub(KW).min(seg.len());
                let snr = if b > a + 10 {
                    let p = seg[a..b]
                        .iter()
                        .map(|v| f64::from(v.norm_sqr()))
                        .sum::<f64>()
                        / (b - a) as f64;
                    10.0 * ((p - self.nf).max(1e-12) / self.nf).log10()
                } else {
                    0.0
                };
                cut.push((seg, c0, c1, snr));
            }
        }
    }
}

pub struct VdesReceiver {
    dial: Hz,
    asm: [AsmChan; 2],
    band: [Band; 2],
    taps: Vec<f32>,
    mf: [Vec<f32>; 3],
    fft: FftPlan,
    win: Vec<f32>,
    w_norm: f64,
    n_in: u64,
    level: f32,
    asm_ok: [u64; 2],
    /// The lock: good ASM frames, held for seconds of input.
    lock_hold: rusty_air_sdr_core::lock::LockHold,
    asm_bad: u64,
    vde: u64,
    vde_by_mod: [u64; 4],
    bursts: VecDeque<VdeBurst>,
    asms: VecDeque<Vec<String>>,
    nmea_seq: u32,
    last_snr: Option<f64>,
}

impl Default for VdesReceiver {
    fn default() -> Self {
        Self::new()
    }
}

fn hex_of(bits: &[u8]) -> String {
    bits.chunks(8)
        .map(|c| {
            let v = c
                .iter()
                .enumerate()
                .fold(0u8, |a, (k, &b)| a | ((b & 1) << (7 - k)));
            format!("{v:02X}")
        })
        .collect()
}

fn to_nmea(bits: &[u8], ch: char, seq: u32) -> Vec<String> {
    use rusty_air_sdr_proto::nmea;
    let mut chars = vec![0u8; bits.len().div_ceil(6)];
    let Some((n, fill)) = nmea::armour(bits, &mut chars) else {
        return Vec::new();
    };
    let all = &chars[..n];
    let cnt = all.len().div_ceil(60).max(1);
    (0..cnt)
        .map(|i| {
            let part = &all[(i * 60).min(all.len())..((i + 1) * 60).min(all.len())];
            let f = if i + 1 == cnt { fill } else { 0 };
            let seq_s = if cnt > 1 {
                (seq % 10).to_string()
            } else {
                String::new()
            };
            let body = format!(
                "AIVDM,{},{},{},{},{},{}",
                cnt,
                i + 1,
                seq_s,
                ch,
                String::from_utf8_lossy(part),
                f
            );
            format!("!{}*{:02X}", body, nmea::checksum(body.as_bytes()))
        })
        .collect()
}

impl VdesReceiver {
    pub fn new() -> VdesReceiver {
        let win: Vec<f32> = (0..NF)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / NF as f64).cos()) as f32)
            .collect();
        let w_norm = win.iter().map(|&w| f64::from(w * w)).sum();
        let mut r = VdesReceiver {
            dial: DEFAULT_DIAL,
            asm: [AsmChan::new('A'), AsmChan::new('B')],
            band: [Band::new(), Band::new()],
            taps: gmsk::narrow_taps(),
            mf: [0, 1, 2].map(|i| rrc_taps(WORK / (SYM_RATE_25 * f64::from(1 << i)), ROLLOFF)),
            fft: FftPlan::new(NF),
            win,
            w_norm,
            n_in: 0,
            level: -200.0,
            asm_ok: [0; 2],
            lock_hold: rusty_air_sdr_core::lock::LockHold::new(10.0),
            asm_bad: 0,
            vde: 0,
            vde_by_mod: [0; 4],
            bursts: VecDeque::new(),
            asms: VecDeque::new(),
            nmea_seq: 0,
            last_snr: None,
        };
        r.plan();
        r
    }

    fn plan(&mut self) {
        for (k, a) in self.asm.iter_mut().enumerate() {
            let f = ASM_HZ[k] - self.dial;
            a.on = f.abs() + 20_000.0 <= 0.46 * RATE;
            a.mix.set_shift(-f);
        }
        for (k, b) in self.band.iter_mut().enumerate() {
            let f = VDE_BAND_HZ[k] - self.dial;
            b.on = f.abs() + 62_000.0 <= 0.46 * RATE;
            b.mix.set_shift(-f);
        }
    }

    fn now(&self) -> f64 {
        self.n_in as f64 / RATE
    }
}

impl Receiver for VdesReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        self.lock_hold.count(self.asm_ok[0] + self.asm_ok[1], iq.len() as f64 / RATE);
        if iq.is_empty() {
            return;
        }
        let x: Vec<Complex32> = iq.iter().map(|v| crate::util::clean(*v)).collect();
        let p = x.iter().map(|v| f64::from(v.norm_sqr())).sum::<f64>() / x.len() as f64;
        self.level = crate::util::db(p) as f32;
        self.n_in += x.len() as u64;
        for ch in 0..2 {
            if !self.asm[ch].on {
                continue;
            }
            let mut cut = Vec::new();
            self.asm[ch].process(&x, &mut cut);
            for (seg, c0, c1, snr) in cut {
                let r = gmsk::decode_burst(&seg, c0, c1, &self.taps);
                self.asm_bad += r.bad.max(0) as u64;
                for f in r.frames {
                    self.on_asm(ch, &f, snr, r.cfo_hz, out);
                }
            }
        }
        for b in 0..2 {
            if self.band[b].on {
                self.feed_band(b, &x, out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let ok = self.asm_ok[0] + self.asm_ok[1];
        let bands: Vec<String> = (0..2)
            .filter(|&b| self.band[b].on)
            .map(|b| format!("{:.1}", VDE_BAND_HZ[b] / 1e6))
            .collect();
        RxStatus {
            locked: self.lock_hold.locked(),
            level_db: self.level,
            snr_db: self.last_snr.map(|v| v as f32),
            text: format!(
                "ASM {} on A, {} on B, {} failed the check; VDE-TER ({} MHz) {} bursts: {} pi/4-QPSK, {} 8PSK, {} 16QAM, {} unclassified",
                self.asm_ok[0],
                self.asm_ok[1],
                self.asm_bad,
                if bands.is_empty() {
                    "out of the span".to_owned()
                } else {
                    bands.join(", ")
                },
                self.vde,
                self.vde_by_mod[1],
                self.vde_by_mod[2],
                self.vde_by_mod[3],
                self.vde_by_mod[0]
            ),
            decodes: ok + self.vde,
        }
    }

    fn reset(&mut self) {
        let dial = self.dial;
        *self = VdesReceiver::new();
        self.dial = dial;
        self.plan();
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let f = center + offset;
        if f.is_finite() && f > 0.0 && (f - self.dial).abs() > 1.0 {
            self.dial = f;
            let d = self.dial;
            *self = VdesReceiver::new();
            self.dial = d;
            self.plan();
        }
    }
}
