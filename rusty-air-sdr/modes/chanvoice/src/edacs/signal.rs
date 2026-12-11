// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! EDACS control channel test signal (the control channel part of `edacs_gen.cpp`): a frame every 30 ms, the site ID every
//! tenth frame, idle filler words between, and call assignments repeated every third frame while a call lasts, followed by
//! a call end. The voice channels are not generated (they are outside the control channel).

use super::proto::*;
use crate::common::{Rng, add_noise};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

pub const RATE: f64 = 76_800.0;

#[derive(Clone, Debug)]
pub struct Call {
    pub lcn: i32,
    pub gid: i32,
    pub lid: i32,
    pub group: bool,
    pub emergency: bool,
    pub start_s: f64,
    pub end_s: f64,
}

pub struct Scene {
    pub layout: Layout,
    pub site: i32,
    pub system: i32,
    pub control_lcn: i32,
    pub dur_s: f64,
    pub calls: Vec<Call>,
}

pub fn demo_scene() -> Scene {
    let c = |lcn, gid, lid, group, emergency, start_s, end_s| Call {
        lcn,
        gid,
        lid,
        group,
        emergency,
        start_s,
        end_s,
    };
    Scene {
        layout: Layout::default(),
        site: 5,
        system: 1234,
        control_lcn: 1,
        dur_s: 6.0,
        calls: vec![
            c(3, 777, 4321, true, false, 0.5, 2.0),
            c(4, 1234, 4321, false, false, 2.5, 3.5),
            c(5, 100, 2001, true, true, 4.0, 5.0),
        ],
    }
}

/// The frame bits of a scene, lead-in included.
pub fn scene_bits(s: &Scene, seed: u64) -> Vec<u8> {
    let mut rng = Rng::new(seed);
    let mut bits: Vec<u8> = (0..400).map(|_| rng.bit()).collect();
    let lead = 400.0 / BAUD;
    let frame_s = FRAME_BITS as f64 / BAUD;
    let n = ((s.dur_s - lead) / frame_s) as usize;
    for k in 0..n {
        let t = lead + k as f64 * frame_s;
        let (mut a, mut b);
        if k % 10 == 0 {
            let m = Msg {
                typ: MsgType::SiteId,
                site: s.site,
                area: if s.layout.extended { s.system } else { -1 },
                lcn: s.control_lcn,
                priority: 1,
                ..Msg::default()
            };
            (a, b) = build(&m, &s.layout);
            if !s.layout.extended {
                b = (rng.next_u64() & 0x0FF_FFFF) as u32;
            }
        } else {
            let top = if s.layout.extended {
                0xF70_0000u32
            } else {
                0xFFE_0000
            };
            let mask = if s.layout.extended { 0x7FFFF } else { 0x1FFFF };
            a = top | (rng.next_u64() as u32 & mask);
            b = (rng.next_u64() & 0x0FF_FFFF) as u32;
        }
        for c in &s.calls {
            if t >= c.start_s - 0.05 && t < c.end_s && k % 3 == 1 {
                let m = Msg {
                    typ: if c.group {
                        MsgType::GroupAssign
                    } else {
                        MsgType::IndividualAssign
                    },
                    lcn: c.lcn,
                    emergency: c.emergency,
                    gid: if c.group {
                        c.gid & 0x7FF
                    } else {
                        c.gid & 0x3FFF
                    },
                    lid: c.lid & 0x3FFF,
                    source: c.lid & 0x3FFF,
                    individual: !c.group,
                    ..Msg::default()
                };
                (a, b) = build(&m, &s.layout);
            }
            if t >= c.end_s && t < c.end_s + 3.0 * frame_s && k % 3 == 2 {
                let m = Msg {
                    typ: MsgType::CallEnd,
                    lcn: c.lcn,
                    lid: 0,
                    ..Msg::default()
                };
                (a, b) = build(&m, &s.layout);
            }
        }
        bits.extend(encode_frame(a, b));
    }
    bits
}

/// The looping control channel.
pub struct EdacsGen {
    id: ModeId,
    bits: Vec<u8>,
    pos: f64,
    step: f64,
    lev: f64,
    a: f64,
    phase: f64,
    dev: f64,
    off: f64,
    amp: f32,
    rng: Rng,
    noise_var: f32,
}

impl EdacsGen {
    /// SNR in 12.5 kHz.
    pub fn new(id: ModeId, scene: &Scene, snr_db: f64, cfo_hz: f64, ppm: f64) -> EdacsGen {
        let amp = 0.1f32;
        let nb = f64::from(amp * amp) / 10f64.powf(snr_db / 10.0);
        EdacsGen {
            id,
            bits: scene_bits(scene, 1),
            pos: 0.0,
            step: BAUD * (1.0 + ppm * 1e-6) / RATE,
            lev: 0.0,
            a: 1.0 - (-2.0 * PI * 0.75 * BAUD / RATE).exp(),
            phase: 0.0,
            dev: 1400.0,
            off: cfo_hz,
            amp,
            rng: Rng::new(5),
            noise_var: (nb * RATE / 12_500.0) as f32,
        }
    }
}

impl Generator for EdacsGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let n = self.bits.len().max(1);
        for o in out.iter_mut() {
            let k = (self.pos as usize) % n;
            let target = if self.bits.get(k).copied().unwrap_or(0) == 1 {
                1.0
            } else {
                -1.0
            };
            self.lev += self.a * (target - self.lev);
            self.phase =
                (self.phase + 2.0 * PI * (self.lev * self.dev + self.off) / RATE) % (2.0 * PI);
            *o = Complex32::new(
                self.amp * self.phase.cos() as f32,
                self.amp * self.phase.sin() as f32,
            );
            self.pos += self.step;
            if self.pos >= n as f64 {
                self.pos -= n as f64;
            }
        }
        add_noise(&mut self.rng, out, self.noise_var);
    }
}
