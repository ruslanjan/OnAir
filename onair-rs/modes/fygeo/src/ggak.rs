// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Elektro-L GGAK space-weather telemetry (port of core/src/elektro/elektro_ggak.cpp; copied from the
//! wxsat crate, which uses it for Arktika-M, with the mode id made a field). BPSK (PCM/PM) at 5 ksym/s, 224-byte frames after the CCSDS sync
//! word, no convolutional code and no Reed-Solomon: each frame is sent twice (FEC-ski) and carries a
//! CRC-16 (0x8005, init 0xFFFF) over bytes 4 .. 221 in its last two bytes. The C++ app calls this link
//! experimental (the format comes from public reverse-engineering notes); a frame is reported only when
//! its CRC checks.

use crate::demod::{Demod, Mod};
use crate::util::{PulseTable, Rng};
use onair_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("arktika_m_ggak");
pub const RATE: f64 = 48_000.0;
pub const SYM_RATE: f64 = 5000.0;
pub const FRAME_BYTES: usize = 224;
pub const ASM: u32 = 0x1ACF_FC1D;
const ALPHA: f64 = 0.5;

pub fn crc16(d: &[u8]) -> u16 {
    let mut c: u16 = 0xFFFF;
    for &b in d {
        c ^= (b as u16) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ 0x8005
            } else {
                c << 1
            };
        }
    }
    c
}

pub fn crc_ok(f: &[u8; FRAME_BYTES]) -> bool {
    u16::from_be_bytes([f[FRAME_BYTES - 2], f[FRAME_BYTES - 1]]) == crc16(&f[4..FRAME_BYTES - 2])
}

#[derive(Clone, Debug, PartialEq)]
pub struct GgakFrame {
    pub marker: u8,
    pub sub: u8,
    pub timestamp: u64,
    pub bx: i16,
    pub by: i16,
    pub bz: i16,
    /// The first triple looks like a magnetometer reading (unverified, as in the C++).
    pub mag_ok: bool,
}

pub fn parse(f: &[u8; FRAME_BYTES]) -> GgakFrame {
    let be = |o: usize| i16::from_be_bytes([f[o], f[o + 1]]);
    let (bx, by, bz) = (be(13), be(15), be(17));
    let m = ((bx as f32).powi(2) + (by as f32).powi(2) + (bz as f32).powi(2)).sqrt();
    GgakFrame {
        marker: f[4] >> 4,
        sub: f[4] & 15,
        timestamp: f[5..13].iter().fold(0u64, |a, &b| a << 8 | b as u64),
        bx,
        by,
        bz,
        mag_ok: m > 10.0 && m < 65000.0,
    }
}

pub fn build_test_frame(
    marker: u8,
    sub: u8,
    timestamp: u64,
    bx: i16,
    by: i16,
    bz: i16,
) -> [u8; FRAME_BYTES] {
    let mut o = [0xAAu8; FRAME_BYTES];
    o[..4].copy_from_slice(&ASM.to_be_bytes());
    o[4] = (marker & 15) << 4 | (sub & 15);
    o[5..13].copy_from_slice(&timestamp.to_be_bytes());
    for k in 0..13 {
        o[13 + k * 6..15 + k * 6].copy_from_slice(&bx.to_be_bytes());
        o[15 + k * 6..17 + k * 6].copy_from_slice(&by.to_be_bytes());
        o[17 + k * 6..19 + k * 6].copy_from_slice(&bz.to_be_bytes());
    }
    let c = crc16(&o[4..FRAME_BYTES - 2]);
    o[FRAME_BYTES - 2..].copy_from_slice(&c.to_be_bytes());
    o
}

pub struct GgakReceiver {
    pub id: ModeId,
    rate: f64,
    dem: Demod,
    reg: u32,
    collected: usize,
    fill_bits: u32,
    polarity: i8,
    frame: [u8; FRAME_BYTES],
    last: Option<[u8; FRAME_BYTES]>,
    pub ok: u64,
    pub bad: u64,
    pub dup: u64,
    last_frame: Option<GgakFrame>,
    last_ok_at: f64,
    n_in: u64,
    syms: Vec<(f32, f32)>,
    pending: Vec<Decode>,
}

impl GgakReceiver {
    pub fn new(rate: f64) -> Self {
        let rate = if rate.is_finite() && rate >= 2.0 * SYM_RATE {
            rate
        } else {
            RATE
        };
        GgakReceiver {
            id: ID,
            rate,
            dem: Demod::new(rate, SYM_RATE, Mod::Bpsk, ALPHA),
            reg: 0,
            collected: 0,
            fill_bits: 0,
            polarity: 0,
            frame: [0; FRAME_BYTES],
            last: None,
            ok: 0,
            bad: 0,
            dup: 0,
            last_frame: None,
            last_ok_at: -1e9,
            n_in: 0,
            syms: Vec::new(),
            pending: Vec::new(),
        }
    }

    fn now(&self) -> f64 {
        self.n_in as f64 / self.rate
    }

    fn bit(&mut self, hard: u8) {
        self.reg = self.reg << 1 | hard as u32;
        if self.collected == 0 {
            let e = (self.reg ^ ASM).count_ones();
            let ei = (self.reg ^ !ASM).count_ones();
            if e <= 2 || ei <= 2 {
                self.polarity = if e <= 2 { 1 } else { -1 };
                self.collected = 4;
                self.fill_bits = 0;
                self.frame = [0; FRAME_BYTES];
                self.frame[..4].copy_from_slice(&ASM.to_be_bytes());
            }
            return;
        }
        let b = if self.polarity < 0 { hard ^ 1 } else { hard };
        let c = &mut self.frame[self.collected];
        *c = *c << 1 | b;
        self.fill_bits += 1;
        if self.fill_bits >= 8 {
            self.fill_bits = 0;
            self.collected += 1;
            if self.collected >= FRAME_BYTES {
                self.collected = 0;
                self.polarity = 0;
                let f = self.frame;
                self.accept(&f);
            }
        }
    }

    fn accept(&mut self, f: &[u8; FRAME_BYTES]) {
        if self.last.as_ref() == Some(f) {
            self.dup += 1;
            return;
        }
        self.last = Some(*f);
        if !crc_ok(f) {
            self.bad += 1;
            return;
        }
        self.ok += 1;
        self.last_ok_at = self.now();
        let p = parse(f);
        let mut d = Decode::new(
            self.id,
            format!(
                "GGAK frame, marker {} sub {}, time {}",
                p.marker, p.sub, p.timestamp
            ),
        )
        .field("marker", p.marker)
        .field("sub", p.sub)
        .field("timestamp", p.timestamp);
        if p.mag_ok {
            d = d.field("bx", p.bx).field("by", p.by).field("bz", p.bz);
        }
        self.pending.push(d);
        self.last_frame = Some(p);
    }
}

impl Receiver for GgakReceiver {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut syms = std::mem::take(&mut self.syms);
        for chunk in iq.chunks(4096) {
            syms.clear();
            self.dem.feed(chunk, &mut |i, q| syms.push((i, q)));
            for &(i, _) in &syms {
                self.bit((i < 0.0) as u8);
            }
            self.n_in += chunk.len() as u64;
        }
        self.syms = syms;
        out.decodes.append(&mut self.pending);
    }
    fn status(&self) -> RxStatus {
        let locked = self.now() - self.last_ok_at < 2.0;
        let mut text = format!(
            "experimental; {} frames ok, {} CRC bad, {} repeats, carrier {:+.0} Hz",
            self.ok,
            self.bad,
            self.dup,
            self.dem.current_cfo()
        );
        if let Some(p) = &self.last_frame {
            text.push_str(&format!("; last marker {} time {}", p.marker, p.timestamp));
            if p.mag_ok {
                text.push_str(&format!(", B ({}, {}, {})", p.bx, p.by, p.bz));
            }
        }
        RxStatus {
            locked,
            level_db: 10.0
                * self
                    .dem
                    .agc
                    .max(1e-10)
                    .recip()
                    .powi(2)
                    .log10()
                    .clamp(-200.0, 100.0),
            snr_db: Some(self.dem.snr_db()),
            text,
            decodes: self.ok,
        }
    }
    fn reset(&mut self) {
        let id = self.id;
        *self = GgakReceiver::new(self.rate);
        self.id = id;
    }
    fn params(&self) -> Vec<Param> {
        Vec::new()
    }
    fn set_param(&mut self, key: &str, _value: &str) -> Result<()> {
        Err(Error::Unsupported(format!("no setting \"{key}\"")))
    }
}

/// BPSK test signal: each frame twice, marker counting 0 .. 7.
pub struct GgakGen {
    pub id: ModeId,
    pulse: PulseTable,
    ring: [f32; 64],
    sym_n: i64,
    out_n: i64,
    step: f64,
    frame: [u8; FRAME_BYTES],
    bit_i: usize,
    copy: u8,
    marker: u8,
    ts: u64,
    scale: f64,
    sigma: f32,
    phase: f64,
    dph: f64,
    rng: Rng,
}

impl GgakGen {
    pub fn new(rate: f64, snr_db: f64, cfo_hz: f64, clock_ppm: f64, seed: u64) -> Self {
        let pulse = PulseTable::new(ALPHA, 8);
        let amp = 0.2;
        let scale = amp / pulse.energy.sqrt();
        let sigma = if snr_db < 99.0 {
            ((amp * amp / (10f64.powf(snr_db / 10.0) * SYM_RATE)) * rate / 2.0).sqrt() as f32
        } else {
            0.0
        };
        let mut g = GgakGen {
            id: ID,
            pulse,
            ring: [0.0; 64],
            sym_n: 0,
            out_n: 0,
            step: SYM_RATE * (1.0 + clock_ppm * 1e-6) / rate,
            frame: [0; FRAME_BYTES],
            bit_i: 0,
            copy: 0,
            marker: 0,
            ts: 1,
            scale,
            sigma,
            phase: 0.0,
            dph: 2.0 * PI * cfo_hz / rate,
            rng: Rng::new(seed),
        };
        g.next_frame();
        g
    }
    fn next_frame(&mut self) {
        let m = self.marker;
        self.frame = build_test_frame(m, if m == 7 { 7 } else { 0 }, self.ts, 12000, -3400, 21000);
        self.marker = (m + 1) & 7;
        self.ts += 1;
        self.bit_i = 0;
    }
    fn next_bit(&mut self) -> u8 {
        let b = self.frame[self.bit_i / 8] >> (7 - self.bit_i % 8) & 1;
        self.bit_i += 1;
        if self.bit_i >= FRAME_BYTES * 8 {
            self.bit_i = 0;
            self.copy += 1;
            if self.copy >= 2 {
                self.copy = 0;
                self.next_frame();
            }
        }
        b
    }
    pub fn fill(&mut self, out: &mut [Complex32]) {
        let span = self.pulse.span;
        for o in out.iter_mut() {
            let t = self.out_n as f64 * self.step;
            self.out_n += 1;
            let k0 = t.floor() as i64;
            while self.sym_n <= k0 + span + 1 {
                let b = self.next_bit();
                self.ring[(self.sym_n & 63) as usize] = if b != 0 { -1.0 } else { 1.0 };
                self.sym_n += 1;
            }
            let mut acc = 0f32;
            for k in (k0 - span).max(0)..=k0 + span + 1 {
                acc += self.ring[(k & 63) as usize] * self.pulse.h(t - k as f64);
            }
            let a = acc as f64 * self.scale;
            let (s, c) = self.phase.sin_cos();
            let mut v = Complex32::new((a * c) as f32, (a * s) as f32);
            self.phase = (self.phase + self.dph) % (2.0 * PI);
            if self.sigma > 0.0 {
                v += self.rng.cgauss(self.sigma);
            }
            *o = v;
        }
    }
}

impl Generator for GgakGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.fill(out);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(snr: f64, cfo: f64, ppm: f64, sec: f64, block: usize) -> (GgakReceiver, Vec<Decode>) {
        let mut g = GgakGen::new(RATE, snr, cfo, ppm, 5);
        let mut rx = GgakReceiver::new(RATE);
        let mut out = RxOutput::default();
        let mut buf = vec![Complex32::new(0.0, 0.0); block];
        let mut left = (sec * RATE) as usize;
        while left > 0 {
            let n = left.min(block);
            g.fill(&mut buf[..n]);
            rx.process(&buf[..n], &mut out);
            left -= n;
        }
        (rx, out.decodes)
    }

    #[test]
    fn frame_round_trip() {
        let f = build_test_frame(3, 0, 77, 1, -2, 3);
        assert!(crc_ok(&f));
        let p = parse(&f);
        assert_eq!((p.marker, p.timestamp, p.bx, p.by, p.bz), (3, 77, 1, -2, 3));
        let mut g = f;
        g[100] ^= 4;
        assert!(!crc_ok(&g));
    }

    #[test]
    fn decodes_with_offsets() {
        // 224 bytes twice at 5 ksym/s: a new frame every 0.72 s
        let (rx, d) = run(8.0, 400.0, 50.0, 12.0, 4096);
        assert!(d.len() >= 12, "{} decodes, {}", d.len(), rx.status().text);
        assert!(
            d.iter()
                .all(|x| x.fields.iter().any(|(k, v)| k == "bx" && v == "12000"))
        );
        let ts: Vec<u64> = d.iter().map(|x| x.fields[2].1.parse().unwrap()).collect();
        // uncoded: at 8 dB a frame now and then has both copies hit, never one reported twice or out of order
        assert!(ts.windows(2).all(|w| w[1] > w[0]), "{ts:?}");
    }

    #[test]
    fn block_sizes_agree() {
        let a = run(10.0, -200.0, 0.0, 5.0, 1).1.len();
        assert!(a > 0);
        assert_eq!(a, run(10.0, -200.0, 0.0, 5.0, 37).1.len());
        assert_eq!(a, run(10.0, -200.0, 0.0, 5.0, 4096).1.len());
    }

    #[test]
    fn junk_does_not_panic() {
        let mut rx = GgakReceiver::new(RATE);
        let mut out = RxOutput::default();
        let mut r = Rng::new(9);
        let mut v: Vec<Complex32> = (0..200_000).map(|_| r.cgauss(1.0)).collect();
        v[3] = Complex32::new(f32::NAN, f32::INFINITY);
        rx.process(&v, &mut out);
        rx.process(&[], &mut out);
        assert!(out.decodes.is_empty());
        let _ = rx.status();
    }
}
