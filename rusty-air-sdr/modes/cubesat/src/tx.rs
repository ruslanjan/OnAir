// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CubeSat telemetry test signal: made-up satellites send one frame of each framing on one FM channel at 96 kHz, in an endless cycle:
//! AX.25 at 1200 baud AFSK and 9600 baud G3RUH, AX100 Mode 5 (GMSK 9600 and 4800), AX100 Mode 6 (G3RUH 9600), CCSDS RS (GMSK 9600),
//! U482C (AFSK 4800 on 3600 Hz), CCSDS concatenated (GMSK 9600), USP (FSK 9600), NGHam (FSK 4800), Mobitex-NX (GMSK 4800). Options:
//! only one framing, a carrier offset, a Doppler ramp (Hz/s) and a transmitter clock error.
//!
//! Port of `core/src/cubesat/cubesat_gen.cpp`. Nothing is transmitted: the samples only exist in memory.

use crate::demod::RATE;
use crate::fec::{bits_of, crc16_x25};
use crate::framing::*;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

/// One frame of the cycle, as the receiver reports it.
#[derive(Clone, Debug)]
pub struct GenFrame {
    pub framing: Framing,
    pub baud: u32,
    /// AX.25 source callsign ("" for the others).
    pub from: &'static str,
    /// What the receiver reports as the frame's bytes (`hex` field).
    pub data: Vec<u8>,
}

struct Item {
    f: GenFrame,
    /// Bytes to send (HDLC / ASM framing applied when sent).
    air: Vec<u8>,
    /// Code symbols sent as they are.
    bits: Vec<u8>,
    af_carrier: f64,
}

fn put_addr(o: &mut Vec<u8>, call: &str, last: bool) {
    let (c, ssid) = match call.split_once('-') {
        Some((c, s)) => (c, s.parse::<u8>().unwrap_or(0)),
        None => (call, 0),
    };
    let b = c.as_bytes();
    for i in 0..6 {
        o.push(b.get(i).copied().unwrap_or(b' ').to_ascii_uppercase() << 1);
    }
    o.push(0x60 | ((ssid & 0x0F) << 1) | last as u8);
}

/// An AX.25 UI frame with its FCS (low byte first).
pub fn ax25_frame(from: &str, to: &str, info: &str) -> Vec<u8> {
    let mut o = Vec::new();
    put_addr(&mut o, to, false);
    put_addr(&mut o, from, true);
    o.push(0x03);
    o.push(0xF0);
    o.extend_from_slice(info.as_bytes());
    let c = crc16_x25(&o);
    o.extend_from_slice(&c.to_le_bytes());
    o
}

fn csp(src: u8, dst: u8, dport: u8, sport: u8, p: &str) -> Vec<u8> {
    build_csp(
        &CspHeader {
            prio: 2,
            src,
            dst,
            dport,
            sport,
            flags: 0,
        },
        p.as_bytes(),
    )
}

fn items() -> Vec<Item> {
    let mut v = Vec::new();
    let mut push = |framing, baud, from, data: Vec<u8>, air: Vec<u8>, bits: Vec<u8>, af| {
        v.push(Item {
            f: GenFrame {
                framing,
                baud,
                from,
                data,
            },
            air,
            bits,
            af_carrier: af,
        })
    };
    let a = ax25_frame("RS0ISS", "CQ", ">CubeSat test: 1200 baud AFSK packet");
    push(
        Framing::Ax25Afsk1200,
        1200,
        "RS0ISS",
        a[..a.len() - 2].to_vec(),
        a,
        vec![],
        0.0,
    );
    let a = ax25_frame(
        "TSTSAT-1",
        "BEACON",
        "TLM bat=7.92V temp=+12.5C mode=nominal uptime=123456",
    );
    push(
        Framing::Ax25G3ruh,
        9600,
        "TSTSAT-1",
        a[..a.len() - 2].to_vec(),
        a,
        vec![],
        0.0,
    );
    let d = csp(
        1,
        10,
        31,
        0,
        "AX100 mode 5 beacon: obc ok, eps 8.1 V, 4 boots",
    );
    push(
        Framing::Ax100Mode5,
        9600,
        "",
        d.clone(),
        ax100_mode5_encode(&d),
        vec![],
        0.0,
    );
    let d = csp(5, 10, 8, 1, "AX100 mode 6: RS inside HDLC, G3RUH scrambled");
    push(
        Framing::Ax100Mode6,
        9600,
        "",
        d.clone(),
        ax100_mode6_encode(&d),
        vec![],
        0.0,
    );
    let mut d = b"CCSDS frame: virtual channel 0, housekeeping".to_vec();
    d.resize(223, 0);
    push(
        Framing::CcsdsRs,
        9600,
        "",
        d.clone(),
        ccsds_encode(&d, 255),
        vec![],
        0.0,
    );
    let d = csp(1, 10, 31, 0, "AX100 at 4800 baud");
    push(
        Framing::Ax100Mode5,
        4800,
        "",
        d.clone(),
        ax100_mode5_encode(&d),
        vec![],
        0.0,
    );
    let d = csp(
        3,
        10,
        31,
        0,
        "U482C beacon: AFSK 4800 on 3600 Hz, RS + scrambler",
    );
    push(
        Framing::U482c,
        4800,
        "",
        d.clone(),
        u482c_encode(&d, U482C_RS | U482C_SCRAMBLER),
        vec![],
        3600.0,
    );
    let mut d = b"CCSDS concatenated: Viterbi + Reed-Solomon, VC 1 housekeeping".to_vec();
    d.resize(223, 0x5A);
    let bits = ccsds_concat_encode(&d, &ConcatParams::default());
    push(Framing::CcsdsConcat, 9600, "", d, vec![], bits, 0.0);
    let mut ax = ax25_frame(
        "RS20S",
        "CQ",
        "USP test frame: PLS, CCSDS conv + RS, AX.25 inside",
    );
    ax.truncate(ax.len() - 2); // the RS code protects it
    let bits = usp_encode(&ax);
    push(Framing::Usp, 9600, "RS20S", ax, vec![], bits, 0.0);
    let d = b"NGHam test payload: size tag, RS(47,31), CRC-16".to_vec();
    push(
        Framing::Ngham,
        4800,
        "",
        d.clone(),
        ngham_encode(&d, 0, true),
        vec![],
        0.0,
    );
    let mut mf = MobitexFrame {
        control: [0x20, 0x01],
        callsign: "DP0TST".into(),
        ..MobitexFrame::default()
    };
    for b in 0..4u8 {
        let mut d = format!("Mobitex block {b} data").into_bytes();
        d.resize(18, b);
        mf.blocks.push(d);
    }
    let air = mobitex_encode(&mf, true, MobitexVariant::Default);
    let data = mobitex_decode(&air[2..], MobitexVariant::Default)
        .map(|f| f.reframed)
        .unwrap_or_default();
    push(Framing::Mobitex, 4800, "DP0TST", data, air, vec![], 0.0);
    v
}

/// HDLC bits (LSB first, stuffed) between flags.
fn hdlc_bits(bytes: &[u8], pre: usize, post: usize) -> Vec<u8> {
    let flag = [0u8, 1, 1, 1, 1, 1, 1, 0];
    let mut v = Vec::new();
    for _ in 0..pre {
        v.extend_from_slice(&flag);
    }
    let mut ones = 0;
    for &b in bytes {
        for k in 0..8 {
            let bit = (b >> k) & 1;
            v.push(bit);
            if bit == 1 {
                ones += 1;
                if ones == 5 {
                    v.push(0);
                    ones = 0;
                }
            } else {
                ones = 0;
            }
        }
    }
    for _ in 0..post {
        v.extend_from_slice(&flag);
    }
    v
}

fn nrzi(bits: &[u8]) -> Vec<u8> {
    let mut lv = 1u8;
    bits.iter()
        .map(|&b| {
            if b == 0 {
                lv ^= 1;
            }
            lv
        })
        .collect()
}

/// The G3RUH scrambler (x^17 + x^12 + 1), state carried.
fn scramble(bits: &[u8], sr: &mut u32) -> Vec<u8> {
    bits.iter()
        .map(|&b| {
            let s = (b as u32 ^ (*sr >> 11) ^ (*sr >> 16)) & 1;
            *sr = ((*sr << 1) | s) & 0x1FFFF;
            s as u8
        })
        .collect()
}

struct Mod {
    out: Vec<Complex32>,
    theta: f64,
}

impl Mod {
    fn silence(&mut self, sec: f64) {
        self.out.extend(std::iter::repeat_n(
            Complex32::default(),
            (sec * RATE) as usize,
        ));
    }
    fn push(&mut self, dev: f64) {
        self.theta += 2.0 * PI * dev / RATE;
        if self.theta > PI {
            self.theta -= 2.0 * PI;
        } else if self.theta < -PI {
            self.theta += 2.0 * PI;
        }
        self.out.push(Complex32::new(
            self.theta.cos() as f32,
            self.theta.sin() as f32,
        ));
    }
    fn afsk(&mut self, levels: &[u8]) {
        let mut ph = 0.0f64;
        for &lv in levels {
            for _ in 0..80 {
                ph += 2.0 * PI * if lv != 0 { 1200.0 } else { 2200.0 } / RATE;
                if ph > 2.0 * PI {
                    ph -= 2.0 * PI;
                }
                self.push(2800.0 * ph.sin());
            }
        }
    }
    /// Audio FSK on FM: the tones `carrier` +- `dev`, continuous phase, 2.8 kHz FM deviation.
    fn audio_fsk(&mut self, levels: &[u8], baud: u32, carrier: f64, dev: f64) {
        let mut ph = 0.0f64;
        let spb = RATE / baud as f64;
        let mut acc = 0.0;
        for &lv in levels {
            acc += spb;
            let n = acc.floor();
            acc -= n;
            for _ in 0..n as usize {
                ph += 2.0 * PI * (carrier + if lv != 0 { dev } else { -dev }) / RATE;
                if ph > 2.0 * PI {
                    ph -= 2.0 * PI;
                }
                self.push(2800.0 * ph.sin());
            }
        }
    }
    /// Levels -> +-1, Gaussian filter BT 0.5, deviation `dev`.
    fn fsk(&mut self, levels: &[u8], baud: u32, dev: f64) {
        let sps = (RATE / baud as f64).round() as usize;
        let sigma = (2f64.ln()).sqrt() / (2.0 * PI * 0.5 * baud as f64) * RATE;
        let half = (3.0 * sigma).ceil() as i64;
        let mut g: Vec<f64> = (-half..=half)
            .map(|i| (-0.5 * (i * i) as f64 / (sigma * sigma)).exp())
            .collect();
        let s: f64 = g.iter().sum();
        g.iter_mut().for_each(|x| *x /= s);
        let n = (levels.len() * sps) as i64;
        let nrz = |i: i64| {
            if levels[(i.clamp(0, n - 1) as usize) / sps] != 0 {
                1.0
            } else {
                -1.0
            }
        };
        for i in 0..n {
            let mut acc = 0.0;
            for k in -half..=half {
                acc += g[(k + half) as usize] * nrz(i + k);
            }
            self.push(dev * acc);
        }
    }
}

/// The frames and the baseband of one cycle (only `only` when given).
pub fn cycle(only: Option<Framing>) -> (Vec<GenFrame>, Vec<Complex32>) {
    let mut m = Mod {
        out: Vec::new(),
        theta: 0.0,
    };
    m.silence(0.6);
    let mut frames = Vec::new();
    let mut scr = 0u32;
    for it in items() {
        if only.is_some_and(|o| o != it.f.framing) {
            continue;
        }
        match it.f.framing {
            Framing::Ax25Afsk1200 => {
                m.afsk(&nrzi(&hdlc_bits(&it.air, 24, 4)));
                m.silence(0.25);
            }
            Framing::Ax25G3ruh | Framing::Ax100Mode6 => {
                let lv = scramble(&nrzi(&hdlc_bits(&it.air, 60, 6)), &mut scr);
                m.fsk(&lv, it.f.baud, 3000.0);
                m.silence(0.15);
            }
            _ => {
                // the sync word framings: a 0101 preamble, the frame, a few bytes of tail
                let lv = if it.bits.is_empty() {
                    let mut by = vec![0x55u8; 48];
                    by.extend_from_slice(&it.air);
                    by.extend([0x55u8; 4]);
                    bits_of(&by)
                } else {
                    let mut lv = bits_of(&[0x55u8; 48]);
                    lv.extend_from_slice(&it.bits);
                    lv.extend(bits_of(&[0x55u8; 8]));
                    lv
                };
                if it.af_carrier > 0.0 {
                    m.audio_fsk(&lv, it.f.baud, it.af_carrier, 1200.0);
                } else {
                    m.fsk(&lv, it.f.baud, it.f.baud as f64 / 4.0 * 1.25);
                }
                m.silence(0.15);
            }
        }
        frames.push(it.f);
    }
    (frames, m.out)
}

/// The generator.
pub struct CubesatGen {
    id: ModeId,
    bb: Vec<Complex32>,
    pos: f64,
    step: f64,
    cfo: f64,
    drift: f64,
    t: f64,
    phase: f64,
    amp: f32,
}

impl CubesatGen {
    pub fn new(id: ModeId, only: Option<Framing>) -> Self {
        Self::with_options(id, only, 0.0, 0.0, 0.0)
    }
    /// `cfo_hz` carrier offset, `drift_hz_s` a Doppler ramp, `ppm` the transmitter clock error.
    pub fn with_options(
        id: ModeId,
        only: Option<Framing>,
        cfo_hz: f64,
        drift_hz_s: f64,
        ppm: f64,
    ) -> Self {
        let (_, bb) = cycle(only);
        CubesatGen {
            id,
            bb,
            pos: 0.0,
            step: 1.0 + ppm * 1e-6,
            cfo: cfo_hz,
            drift: drift_hz_s,
            t: 0.0,
            phase: 0.0,
            amp: 0.5,
        }
    }
    pub fn cycle_len(&self) -> usize {
        self.bb.len()
    }
}

impl Generator for CubesatGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let len = self.bb.len();
        if len < 2 {
            out.fill(Complex32::default());
            return;
        }
        for o in out.iter_mut() {
            let i0 = self.pos as usize;
            let fr = (self.pos - i0 as f64) as f32;
            let a = self.bb[i0 % len];
            let b = self.bb[(i0 + 1) % len];
            let f = self.cfo + self.drift * self.t;
            *o = (a + (b - a) * fr)
                * Complex32::new(self.phase.cos() as f32, self.phase.sin() as f32)
                * self.amp;
            self.phase = (self.phase + 2.0 * PI * f / RATE) % (2.0 * PI);
            self.t += 1.0 / RATE;
            self.pos += self.step;
            if self.pos >= len as f64 {
                self.pos -= len as f64;
                self.t = 0.0;
            }
        }
    }
}
