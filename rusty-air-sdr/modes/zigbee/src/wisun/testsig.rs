// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Wi-SUN FAN test signal: a schedule of frames, each on its own channel: preamble (0x55 octets), the start-of-frame
//! delimiter 0x904E, the PHR, the PSDU (FCS added, PN9 whitened); 2-GFSK (BT 0.5) at the frame's bit rate and modulation index,
//! continuous phase, separated by silence, over white noise across the whole rate (SNR: carrier to noise in 400 kHz). Port of
//! core/src/wisun/wisun_gen.cpp.

use super::proto::*;
use crate::util::{Rng, erf};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_wisun::phy;
use std::f64::consts::PI;

const PULSE_RES: usize = 64;
const PULSE_SPAN: i64 = 3;

#[derive(Clone)]
pub struct GenFrame {
    /// MAC frame without the FCS.
    pub mpdu: Vec<u8>,
    pub mhz: f64,
    pub bit_rate: u32,
    pub mod_index: f64,
    pub gap_sec: f64,
    pub amp_scale: f64,
    pub cfo_hz: f64,
    pub preamble_octets: usize,
    pub fcs2: bool,
    pub whiten: bool,
    /// Tests: the last FCS octet sent wrong.
    pub bad_fcs: bool,
}

impl GenFrame {
    pub fn new(mpdu: Vec<u8>, mhz: f64, bit_rate: u32) -> Self {
        GenFrame {
            mpdu,
            mhz,
            bit_rate,
            mod_index: if bit_rate == 50_000 { 1.0 } else { 0.5 },
            gap_sec: 0.004,
            amp_scale: 1.0,
            cfo_hz: 0.0,
            preamble_octets: 8,
            fcs2: false,
            whiten: true,
            bad_fcs: false,
        }
    }
}

#[derive(Clone)]
pub struct GenConfig {
    pub rate: f64,
    /// The radio's centre (where the channels lie in the samples).
    pub center_mhz: f64,
    /// Carrier to noise in 400 kHz; >= 99: no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    pub amp: f64,
    pub lead_sec: f64,
    pub looping: bool,
    pub seed: u64,
    pub frames: Vec<GenFrame>,
}

impl GenConfig {
    pub fn new(rate: f64, center_mhz: f64, frames: Vec<GenFrame>) -> Self {
        GenConfig {
            rate,
            center_mhz,
            snr_db: 30.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            amp: 0.3,
            lead_sec: 0.002,
            looping: true,
            seed: 1,
            frames,
        }
    }
}

/// The bits of a PPDU as sent, first bit first.
pub fn ppdu_bits(f: &GenFrame) -> Vec<u8> {
    let mut psdu = f.mpdu.clone();
    add_fcs(&mut psdu, f.fcs2);
    if f.bad_fcs
        && let Some(l) = psdu.last_mut()
    {
        *l ^= 0x5A;
    }
    let phr = phy::Phr {
        mode_switch: 0,
        fcs2: f.fcs2 as u8,
        whitened: f.whiten as u8,
        length: psdu.len() as i32,
    };
    if f.whiten {
        phy::whiten(&mut psdu);
    }
    let mut bits: Vec<u8> = (0..f.preamble_octets * 8).map(|i| (i & 1) as u8).collect();
    bits.extend((0..16).rev().map(|i| (SFD_UNCODED >> i & 1) as u8));
    let p = phy::build_phr(&phr);
    bits.extend((0..16).rev().map(|i| (p >> i & 1) as u8));
    for o in psdu {
        bits.extend((0..8).map(|j| (o >> j) & 1));
    }
    bits
}

/// A small FAN network on the ANZ channels around `center_mhz` within +-`span_mhz`: a border router and a router advertising,
/// a node soliciting and joining (EAPOL), PAN configurations and data (encrypted), unicast data with enhanced acks reporting the
/// level (RSL), a 50 kbit/s frame on the 200 kHz plan.
pub fn test_schedule(center_mhz: f64, span_mhz: f64) -> Vec<GenFrame> {
    let plans = plans_of("ANZ");
    let (p1, p2) = (plans[0], plans[1]);
    let mut chs: Vec<f64> = (0..p2.channels)
        .map(|c| channel_mhz(&p2, c))
        .filter(|f| (f - center_mhz).abs() <= span_mhz)
        .collect();
    if chs.is_empty() {
        chs.push(center_mhz);
    }
    let mut hop = 0usize;
    let mut v = Vec::new();
    let br: u64 = 0x0012_4BFF_FE1A_2B3C;
    let router: u64 = 0x000D_6FFF_FE44_5566;
    let meter: u64 = 0x02A1_B2FF_FEC3_D4E5;
    let pan: u16 = 0x7A31;
    let mut add = |b: &Build, rate: u32, gap: f64, amp: f64, cfo: f64| {
        hop = (hop * 7 + 3) % chs.len();
        let next = chs[hop];
        let mhz = if rate == 50_000 {
            channel_mhz(&p1, channel_of(&p1, next) + 1)
        } else {
            next
        };
        let mut f = GenFrame::new(build_mpdu(b), mhz, rate);
        f.gap_sec = gap;
        f.amp_scale = amp;
        f.cfo_hz = cfo;
        v.push(f);
    };
    let us = Schedule {
        present: 1,
        dwell_ms: 255,
        ch_plan: 0,
        reg_domain: 0x08,
        op_class: 2,
        ch_function: 2,
        ..Schedule::default()
    };
    let net = "RustyAirSDR-Test-FAN".to_string();
    let (mut fc_br, mut fc_router, mut fc_meter) = (417_967u32, 736_547u32, 10u32);
    add(
        &Build {
            utt: UTT_PA,
            src: br,
            src_pan_present: true,
            pan,
            ufsi: 0x1234,
            us: Some(us),
            pan_ie: true,
            pan_size: 3,
            routing_cost: 0,
            tps_version: 2,
            net_name: net.clone(),
            phy_modes: vec![0x03, 0x05],
            ..Build::default()
        },
        150_000,
        0.004,
        1.0,
        3e3,
    );
    add(
        &Build {
            utt: UTT_PA,
            src: router,
            src_pan_present: true,
            pan,
            ufsi: 0x4321,
            us: Some(us),
            pan_ie: true,
            pan_size: 3,
            routing_cost: 128,
            tps_version: 2,
            net_name: net.clone(),
            ..Build::default()
        },
        150_000,
        0.004,
        0.6,
        -5e3,
    );
    add(
        &Build {
            utt: UTT_PAS,
            src: meter,
            src_pan_present: true,
            pan: 0xFFFF,
            us: Some(us),
            net_name: net,
            ..Build::default()
        },
        150_000,
        0.004,
        0.4,
        8e3,
    );
    add(
        &Build {
            utt: UTT_EAPOL,
            src: meter,
            dst: router,
            seq: Some(1),
            ea: br,
            mpx_id: Some(1),
            kmp_id: Some(1),
            payload: vec![0x03, 0x00, 0x00, 0x05, 0x02, 0x01, 0x00, 0x05, 0x01],
            ..Build::default()
        },
        150_000,
        0.004,
        0.4,
        8e3,
    );
    add(
        &Build {
            utt: UTT_EAPOL,
            src: router,
            dst: meter,
            seq: Some(2),
            ea: br,
            mpx_id: Some(1),
            kmp_id: Some(1),
            payload: vec![0x03, 0x00, 0x00, 0x06, 0x01, 0x02, 0x00, 0x06, 0x0D, 0x20],
            ..Build::default()
        },
        150_000,
        0.004,
        0.6,
        -5e3,
    );
    add(
        &Build {
            utt: UTT_PCS,
            src: meter,
            src_pan_present: true,
            pan,
            ..Build::default()
        },
        150_000,
        0.004,
        0.4,
        8e3,
    );
    for k in 0..2u8 {
        let fc = if k == 1 {
            fc_router += 1;
            fc_router - 1
        } else {
            fc_br += 1;
            fc_br - 1
        };
        add(
            &Build {
                utt: UTT_PC,
                secured: true,
                frame_counter: fc,
                src: if k == 1 { router } else { br },
                src_pan_present: true,
                pan,
                bt: true,
                bsn: 0x3995 + k as u16,
                bio: 0xB5,
                lbc: true,
                payload: (0..77u8)
                    .map(|i| 0x6Bu8.wrapping_mul(i).wrapping_add(0x11 * k + 3))
                    .collect(),
                ..Build::default()
            },
            150_000,
            0.004,
            if k == 1 { 0.6 } else { 1.0 },
            if k == 1 { -5e3 } else { 3e3 },
        );
    }
    for k in 0..3u8 {
        add(
            &Build {
                utt: UTT_DATA,
                secured: true,
                frame_counter: fc_meter,
                src: meter,
                dst: router,
                seq: Some(10 + k),
                ack_req: true,
                ufsi: 0x10000 * k as u32,
                payload: (0..40 + 10 * k)
                    .map(|i| 0x3Du8.wrapping_mul(i).wrapping_add(k))
                    .collect(),
                ..Build::default()
            },
            150_000,
            0.002,
            0.4,
            8e3,
        );
        fc_meter += 1;
        add(
            &Build {
                utt: UTT_ACK,
                src: router,
                dst: meter,
                seq: Some(10 + k),
                rsl_dbm: Some(-88 + k as i32),
                ..Build::default()
            },
            150_000,
            0.004,
            0.6,
            -5e3,
        );
    }
    add(
        &Build {
            utt: UTT_DATA,
            secured: true,
            frame_counter: fc_br,
            src: br,
            seq: Some(0x55),
            bt: true,
            bsn: 0x3996,
            bio: 0x16,
            payload: (0..90u8)
                .map(|i| 0x29u8.wrapping_mul(i).wrapping_add(5))
                .collect(),
            ..Build::default()
        },
        150_000,
        0.004,
        1.0,
        3e3,
    );
    add(
        &Build {
            utt: UTT_PCS,
            src: router,
            src_pan_present: true,
            pan,
            ..Build::default()
        },
        50_000,
        0.006,
        0.6,
        -5e3,
    );
    v
}

pub struct WisunGen {
    id: ModeId,
    c: GenConfig,
    sigma: f64,
    rng: Rng,
    q: Vec<Complex32>,
    qpos: usize,
    idx: usize,
    done: bool,
    ph: f64,
    pulse: Vec<f32>,
}

impl WisunGen {
    pub fn new(id: ModeId, c: GenConfig) -> Self {
        let sigma = if c.snr_db < 99.0 {
            (c.amp * c.amp / 10f64.powf(c.snr_db / 10.0) * c.rate / 400e3 / 2.0).sqrt()
        } else {
            0.0
        };
        let k = 2.0 * PI * 0.5 / 2f64.ln().sqrt() / 2f64.sqrt();
        let pulse = (0..=2 * PULSE_SPAN as usize * PULSE_RES)
            .map(|i| {
                let t = i as f64 / PULSE_RES as f64 - PULSE_SPAN as f64;
                (0.5 * (erf(k * (t + 0.5)) - erf(k * (t - 0.5)))) as f32
            })
            .collect();
        let mut g = WisunGen {
            id,
            rng: Rng::new(c.seed),
            c,
            sigma,
            q: Vec::new(),
            qpos: 0,
            idx: 0,
            done: false,
            ph: 0.0,
            pulse,
        };
        g.silence(g.c.lead_sec);
        g
    }

    fn silence(&mut self, sec: f64) {
        let n = (sec * self.c.rate).round().max(1.0) as usize;
        self.q.resize(self.q.len() + n, Complex32::new(0.0, 0.0));
    }

    fn frame(&mut self, f: &GenFrame) {
        let bits = ppdu_bits(f);
        let rate = self.c.rate;
        let br = f.bit_rate as f64 * (1.0 + self.c.clock_ppm * 1e-6);
        let dev = f.mod_index * f.bit_rate as f64 / 2.0;
        let off = (f.mhz - self.c.center_mhz) * 1e6 + self.c.cfo_hz + f.cfo_hz;
        let n = ((bits.len() + 1) as f64 / br * rate).ceil() as usize;
        let a = self.c.amp * f.amp_scale;
        let np = self.pulse.len() as i64;
        for s in 0..n {
            let b = s as f64 / rate * br - 0.5;
            let c = (b + 0.5).floor() as i64;
            let mut fr = 0.0;
            for j in c - PULSE_SPAN..=c + PULSE_SPAN {
                if j < 0 || j >= bits.len() as i64 {
                    continue;
                }
                let t = b - j as f64;
                let k = ((t + PULSE_SPAN as f64) * PULSE_RES as f64).round() as i64;
                if k < 0 || k >= np {
                    continue;
                }
                fr +=
                    if bits[j as usize] != 0 { 1.0 } else { -1.0 } * self.pulse[k as usize] as f64;
            }
            let edge = (s as f64 / rate * br)
                .min((n - s) as f64 / rate * br)
                .min(1.0);
            self.ph += 2.0 * PI * (off + dev * fr) / rate;
            if self.ph > PI {
                self.ph -= 2.0 * PI * ((self.ph + PI) / (2.0 * PI)).floor();
            }
            if self.ph < -PI {
                self.ph += 2.0 * PI * ((PI - self.ph) / (2.0 * PI)).floor();
            }
            self.q.push(Complex32::new(
                (a * edge * self.ph.cos()) as f32,
                (a * edge * self.ph.sin()) as f32,
            ));
        }
    }

    fn refill(&mut self) {
        if self.done {
            self.silence(0.01);
            return;
        }
        if self.idx >= self.c.frames.len() {
            if !self.c.looping || self.c.frames.is_empty() {
                self.done = true;
                self.silence(0.01);
                return;
            }
            self.idx = 0;
        }
        let f = self.c.frames[self.idx].clone();
        self.idx += 1;
        self.frame(&f);
        self.silence(f.gap_sec);
    }

    pub fn fill(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            while self.qpos >= self.q.len() {
                self.q.clear();
                self.qpos = 0;
                self.refill();
            }
            *o = self.q[self.qpos];
            self.qpos += 1;
            if self.sigma > 0.0 {
                *o += self.rng.noise(self.sigma);
            }
        }
    }
}

impl Generator for WisunGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.fill(out);
    }
}
