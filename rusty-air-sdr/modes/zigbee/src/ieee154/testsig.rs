// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The 802.15.4 test signal: a schedule of frames as O-QPSK (2 Mchip/s half-sine) or sub-GHz BPSK (raised cosine) at any sample
//! rate, each with its own carrier offset, plus white noise at a stated SNR (in 2 MHz for O-QPSK, in the chip rate for BPSK), a
//! common carrier offset and a clock-rate error. Port of core/src/zigbee/zigbee_gen.cpp (the Zigbee schedule); the Thread schedule
//! and the BPSK waveform are new.

use super::bpsk::{bpsk_chips, rc_pulse};
use super::mac::{
    self, BEACON, COMMAND, DATA, MacBuild, NwkBuild, build_mac, build_nwk, zb_beacon_payload,
};
use super::oqpsk::{chips, oqpsk_at};
use super::rx::Phy;
use super::thread;
use crate::util::{Rng, noise_sigma};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::collections::VecDeque;
use std::f64::consts::PI;

/// One frame of the schedule.
#[derive(Clone, Debug)]
pub struct GenFrame {
    pub psdu: Vec<u8>,
    pub gap_sec: f64,
    pub cfo_hz: f64,
}

#[derive(Clone, Debug)]
pub struct GenConfig {
    pub rate: f64,
    pub phy: Phy,
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    pub amp: f64,
    pub seed: u64,
    pub lead_sec: f64,
    pub preamble_syms: usize,
    pub frames: Vec<GenFrame>,
}

impl GenConfig {
    pub fn new(rate: f64, frames: Vec<GenFrame>) -> GenConfig {
        GenConfig {
            rate,
            phy: Phy::Oqpsk,
            snr_db: 30.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            amp: 0.5,
            seed: 1,
            lead_sec: 0.0005,
            preamble_syms: 8,
            frames,
        }
    }
}

pub struct Ieee154Gen {
    id: ModeId,
    cfg: GenConfig,
    rng: Rng,
    sigma: f64,
    q: VecDeque<Complex32>,
    idx: usize,
    ph: f64,
}

impl Ieee154Gen {
    pub fn new(id: ModeId, cfg: GenConfig) -> Self {
        let (bw,) = (match cfg.phy {
            Phy::Oqpsk => 2e6,
            Phy::Bpsk868 => 300e3,
            Phy::Bpsk915 => 600e3,
        },);
        let sigma = noise_sigma(cfg.amp * cfg.amp, cfg.snr_db, bw, cfg.rate);
        let mut g = Ieee154Gen {
            id,
            rng: Rng::new(cfg.seed),
            sigma,
            q: VecDeque::new(),
            idx: 0,
            ph: 0.0,
            cfg,
        };
        let n = (g.cfg.lead_sec * g.cfg.rate).round() as usize;
        g.q.extend(std::iter::repeat_n(Complex32::new(0.0, 0.0), n));
        g
    }

    fn refill(&mut self) {
        if self.cfg.frames.is_empty() || self.cfg.rate <= 0.0 {
            self.q
                .extend(std::iter::repeat_n(Complex32::new(0.0, 0.0), 1000));
            return;
        }
        let f = self.cfg.frames[self.idx % self.cfg.frames.len()].clone();
        self.idx = (self.idx + 1) % self.cfg.frames.len();
        let rate = self.cfg.rate;
        let off = self.cfg.cfo_hz + f.cfo_hz;
        let amp = self.cfg.amp as f32;
        let frac = self.rng.uniform();
        let clock = 1.0 + self.cfg.clock_ppm * 1e-6;
        match self.cfg.phy {
            Phy::Oqpsk => {
                let c = chips(&f.psdu, self.cfg.preamble_syms);
                let cps = 2e6 * clock / rate;
                let pad = 3.0;
                let ns = ((c.len() as f64 + 2.0 + 2.0 * pad) / cps).ceil() as usize;
                for i in 0..ns {
                    let u = (i as f64 - frac) * cps - pad;
                    let s = oqpsk_at(&c, u);
                    self.ph = (self.ph + 2.0 * PI * off / rate) % (2.0 * PI);
                    self.q.push_back(
                        amp * s * Complex32::new(self.ph.cos() as f32, self.ph.sin() as f32),
                    );
                }
            }
            Phy::Bpsk868 | Phy::Bpsk915 => {
                let chip = if self.cfg.phy == Phy::Bpsk868 {
                    300e3
                } else {
                    600e3
                };
                let c = bpsk_chips(&f.psdu);
                let cps = chip * clock / rate;
                let pad = 6.0;
                let ns = ((c.len() as f64 + 2.0 * pad) / cps).ceil() as usize;
                for i in 0..ns {
                    let u = (i as f64 - frac) * cps - pad;
                    let n0 = u.floor() as i64;
                    let mut v = 0f64;
                    for n in n0 - 4..=n0 + 5 {
                        if n >= 0 && (n as usize) < c.len() {
                            v += c[n as usize] as f64 * rc_pulse(u - n as f64);
                        }
                    }
                    self.ph = (self.ph + 2.0 * PI * off / rate) % (2.0 * PI);
                    self.q.push_back(
                        amp * v as f32 * Complex32::new(self.ph.cos() as f32, self.ph.sin() as f32),
                    );
                }
            }
        }
        let n = (f.gap_sec * rate).round() as usize;
        self.q
            .extend(std::iter::repeat_n(Complex32::new(0.0, 0.0), n));
    }

    /// Fill `out` (also used by the tests through the trait).
    pub fn fill(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            if self.q.is_empty() {
                self.refill();
            }
            let s = self.q.pop_front().unwrap_or_default();
            *o = if self.sigma > 0.0 {
                s + self.rng.noise(self.sigma)
            } else {
                s
            };
        }
    }
}

impl Generator for Ieee154Gen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.fill(out);
    }
}

fn add(v: &mut Vec<GenFrame>, psdu: Vec<u8>, gap: f64, cfo: f64) {
    v.push(GenFrame {
        psdu,
        gap_sec: gap,
        cfo_hz: cfo,
    });
}

/// The Zigbee test schedule of the C++ generator: scan, beacon, association, Device_annce, link status, encrypted NWK traffic, a
/// second network.
pub fn zigbee_schedule() -> Vec<GenFrame> {
    let mut v = Vec::new();
    let coord_ext = 0x0012_4B00_0102_0304u64;
    let hue_ext = 0x0017_8801_0A0B_0C0Du64;
    let lumi_ext = 0x0015_8DFF_FE12_3456u64;
    let ikea_ext = 0x14B4_57FF_FE65_4321u64;
    let ext_pan = 0xDDDD_DDDD_DDDD_1A62u64;
    let mut seq = 0x40u8;
    let mut next = || {
        let s = seq;
        seq = seq.wrapping_add(1);
        s
    };
    let b = MacBuild {
        ftype: COMMAND,
        dest_mode: 2,
        src_mode: 0,
        dest_pan: 0xFFFF,
        dest_short: 0xFFFF,
        seq: next(),
        payload: vec![7],
        ..MacBuild::default()
    };
    add(&mut v, build_mac(&b), 0.002, 8e3);
    let mut p = vec![0xFF, 0xCF, 0x00, 0x00];
    p.extend(zb_beacon_payload(2, 2, true, true, 0, ext_pan, 3));
    let b = MacBuild {
        ftype: BEACON,
        dest_mode: 0,
        src_mode: 2,
        src_pan: 0x1A62,
        src_short: 0,
        seq: next(),
        payload: p,
        ..MacBuild::default()
    };
    add(&mut v, build_mac(&b), 0.003, -12e3);
    let b = MacBuild {
        ftype: COMMAND,
        ack_req: true,
        dest_mode: 2,
        src_mode: 3,
        dest_pan: 0x1A62,
        dest_short: 0,
        src_pan: 0xFFFF,
        src_ext: hue_ext,
        seq: next(),
        payload: vec![1, 0x8E],
        pan_compress: false,
        ..MacBuild::default()
    };
    add(&mut v, build_mac(&b), 0.002, 25e3);
    let b = MacBuild {
        ftype: COMMAND,
        ack_req: true,
        dest_mode: 3,
        src_mode: 3,
        dest_pan: 0x1A62,
        dest_ext: hue_ext,
        src_ext: coord_ext,
        seq: next(),
        payload: vec![2, 0x34, 0x12, 0x00],
        ..MacBuild::default()
    };
    add(&mut v, build_mac(&b), 0.002, -12e3);
    let dr_seq = next();
    let b = MacBuild {
        ftype: COMMAND,
        ack_req: true,
        dest_mode: 2,
        src_mode: 2,
        dest_pan: 0x1A62,
        dest_short: 0,
        src_short: 0x5A5A,
        seq: dr_seq,
        payload: vec![4],
        ..MacBuild::default()
    };
    add(&mut v, build_mac(&b), 0.002, 25e3);
    let b = MacBuild {
        ftype: mac::ACK,
        dest_mode: 0,
        src_mode: 0,
        seq: dr_seq,
        ..MacBuild::default()
    };
    add(&mut v, build_mac(&b), 0.002, -12e3);
    let n = NwkBuild {
        dest: 0xFFFD,
        src: 0x1234,
        radius: 30,
        seq: 7,
        payload: vec![
            0x08, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00, 0x09, 0x07, 0x34, 0x12, 0x0D, 0x0C, 0x0B,
            0x0A, 0x01, 0x88, 0x17, 0x00, 0x8E,
        ],
        ..NwkBuild::default()
    };
    let b = MacBuild {
        ftype: DATA,
        dest_pan: 0x1A62,
        dest_short: 0xFFFF,
        src_short: 0x1234,
        seq: next(),
        payload: build_nwk(&n),
        ..MacBuild::default()
    };
    add(&mut v, build_mac(&b), 0.002, 25e3);
    let n = NwkBuild {
        ntype: 1,
        dest: 0xFFFC,
        src: 0,
        radius: 1,
        seq: 21,
        route: false,
        payload: vec![0x08, 0xC0, 0x34, 0x12, 0x33, 0x00],
        ..NwkBuild::default()
    };
    let b = MacBuild {
        ftype: DATA,
        dest_pan: 0x1A62,
        dest_short: 0xFFFF,
        src_short: 0,
        seq: next(),
        payload: build_nwk(&n),
        ..MacBuild::default()
    };
    add(&mut v, build_mac(&b), 0.002, -12e3);
    for k in 0..3u8 {
        let dest = if k == 1 { 0x1234 } else { 0 };
        let src = if k == 1 {
            0
        } else if k == 0 {
            0x7A12
        } else {
            0x1234
        };
        let mut aux = vec![0x28, 0x10 + k, 0, 0, 0];
        let s = if k == 0 { lumi_ext } else { coord_ext };
        aux.extend_from_slice(&s.to_le_bytes());
        aux.push(0);
        for i in 0..(14 + 3 * k as usize) {
            aux.push((0x9D * i + 0x31 * k as usize + 7) as u8);
        }
        let n = NwkBuild {
            secured: true,
            dest,
            src,
            radius: 30,
            seq: 40 + k as i32,
            src_ext: (k == 0).then_some(lumi_ext),
            payload: aux,
            ..NwkBuild::default()
        };
        let b = MacBuild {
            ftype: DATA,
            ack_req: true,
            dest_pan: 0x1A62,
            dest_short: dest,
            src_short: src,
            seq: next(),
            payload: build_nwk(&n),
            ..MacBuild::default()
        };
        add(
            &mut v,
            build_mac(&b),
            0.002,
            if k == 0 { 40e3 } else { -30e3 },
        );
    }
    let mut p = vec![0xFF, 0x4F, 0x00, 0x00];
    p.extend(zb_beacon_payload(
        2,
        2,
        false,
        true,
        0,
        0xA1B2_C3D4_E5F6_0718,
        0,
    ));
    let b = MacBuild {
        ftype: BEACON,
        dest_mode: 0,
        src_mode: 2,
        src_pan: 0x3C2D,
        src_short: 0,
        seq: next(),
        payload: p,
        ..MacBuild::default()
    };
    add(&mut v, build_mac(&b), 0.003, 15e3);
    let b = MacBuild {
        ftype: DATA,
        dest_mode: 3,
        src_mode: 3,
        dest_pan: 0x3C2D,
        dest_ext: coord_ext,
        src_ext: ikea_ext,
        seq: next(),
        payload: vec![0xDE, 0xAD, 0xBE, 0xEF],
        ..MacBuild::default()
    };
    add(&mut v, build_mac(&b), 0.003, 15e3);
    v
}

/// The Thread test schedule: a Thread beacon, an MLE Discovery Request (6LoWPAN IPHC, compressed UDP), a CoAP TMF message, a Matter
/// message on an unsecured session, link-layer encrypted data and a MAC data request.
pub fn thread_schedule() -> Vec<GenFrame> {
    let mut v = Vec::new();
    let leader = 0x1EC0_FFEE_0000_0001u64;
    let joiner = 0x8CF6_81FF_FE00_ABCDu64;
    let pan = 0xFACE;
    let mut p = vec![0xFF, 0xCF, 0x00, 0x00];
    p.extend(thread::beacon_payload(
        "OnAirHome",
        0xDEAD_00BE_EF00_CAFE,
        2,
        true,
    ));
    let b = MacBuild {
        ftype: BEACON,
        version: 1,
        dest_mode: 0,
        src_mode: 3,
        src_pan: pan,
        src_ext: leader,
        seq: 0x11,
        payload: p,
        ..MacBuild::default()
    };
    add(&mut v, build_mac(&b), 0.002, 10e3);
    // MLE Discovery Request: IPHC (TF 11, NH 1, HLIM 11 / SAM 11 from the MAC, M 1 DAM 11: ff02::2), UDP 19788 > 19788, MLE 0xFF, 16
    let mut pl = vec![
        0x7F, 0x3B, 0x02, 0xF0, 0x4D, 0x4C, 0x4D, 0x4C, 0x12, 0x34, 0xFF, 16, 0x80, 0x00,
    ];
    let b = MacBuild {
        ftype: DATA,
        version: 1,
        dest_mode: 2,
        src_mode: 3,
        dest_pan: 0xFFFF,
        dest_short: 0xFFFF,
        src_ext: joiner,
        seq: 0x22,
        payload: pl.clone(),
        ..MacBuild::default()
    };
    add(&mut v, build_mac(&b), 0.002, -20e3);
    // CoAP POST on the Thread management port (uncompressed UDP header after IPHC with NH 0)
    pl = vec![
        0x7B, 0x33, 17, 0xF0, 0xBF, 0xF0, 0xBF, 0x00, 0x0C, 0x00, 0x00, 0x50, 0x02, 0x12, 0x34,
    ];
    let b = MacBuild {
        ftype: DATA,
        dest_mode: 2,
        src_mode: 2,
        dest_pan: pan,
        dest_short: 0x0400,
        src_short: 0x0401,
        seq: 0x23,
        payload: pl,
        ..MacBuild::default()
    };
    add(&mut v, build_mac(&b), 0.002, 30e3);
    // a Matter message on an unsecured session (UDP 5540)
    pl = vec![0x7F, 0x33, 0xF0, 0x15, 0xA4, 0x15, 0xA4, 0x00, 0x00];
    pl.extend_from_slice(&[0x04, 0x00, 0x00, 0x00, 0x78, 0x56, 0x34, 0x12]);
    pl.extend_from_slice(&0x0102_0304_0506_0708u64.to_le_bytes());
    pl.extend_from_slice(&[0x05, 0x20, 0x01, 0x00]);
    let b = MacBuild {
        ftype: DATA,
        dest_mode: 2,
        src_mode: 2,
        dest_pan: pan,
        dest_short: 0x0400,
        src_short: 0x0402,
        seq: 0x24,
        payload: pl,
        ..MacBuild::default()
    };
    add(&mut v, build_mac(&b), 0.002, -5e3);
    // link-layer encrypted data: security level 5, key id mode 1, key index 2
    let mut aux = vec![0x0D, 0x44, 0x33, 0x22, 0x11, 0x02];
    for i in 0..30u32 {
        aux.push((i * 77 + 3) as u8);
    }
    let b = MacBuild {
        ftype: DATA,
        version: 1,
        secured: true,
        ack_req: true,
        dest_mode: 2,
        src_mode: 3,
        dest_pan: pan,
        dest_short: 0x0400,
        src_ext: leader,
        seq: 0x25,
        payload: aux,
        ..MacBuild::default()
    };
    add(&mut v, build_mac(&b), 0.002, 15e3);
    let b = MacBuild {
        ftype: COMMAND,
        dest_mode: 2,
        src_mode: 2,
        dest_pan: pan,
        dest_short: 0x0400,
        src_short: 0x0403,
        seq: 0x26,
        payload: vec![4],
        ..MacBuild::default()
    };
    add(&mut v, build_mac(&b), 0.003, -15e3);
    v
}
