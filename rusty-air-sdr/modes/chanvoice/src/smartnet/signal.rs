// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Motorola Type II control channel test signal (the control channel part of `smartnet_gen.cpp`): grants and their 0.25 s
//! updates, the system ID with the control channel every 24th idle period, the site broadcast (with a lone idle inside it)
//! at period 12, the Type II status at period 6, idles otherwise. FM with 1200 Hz deviation and 3 kHz edge smoothing. The
//! voice channels are not generated (they are outside the control channel).

use super::proto::*;
use crate::common::{Rng, add_noise};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const RATE: f64 = 36_000.0;

#[derive(Clone, Debug)]
pub struct Call {
    pub tg: i32,
    pub src: i32,
    pub options: i32,
    pub chan: i32,
    pub group: bool,
    pub digital: bool,
    pub start_s: f64,
    pub end_s: f64,
}

pub struct Scene {
    pub system: i32,
    pub site: i32,
    pub site_band: i32,
    pub features: i32,
    pub control_chan: i32,
    pub idle_inside: bool,
    pub dur_s: f64,
    pub calls: Vec<Call>,
}

pub fn demo_scene() -> Scene {
    let c = |tg, src, options, chan, group, digital, start_s, end_s| Call {
        tg,
        src,
        options,
        chan,
        group,
        digital,
        start_s,
        end_s,
    };
    Scene {
        system: 0x4A2C,
        site: 3,
        site_band: 3,
        features: 0x15,
        control_chan: 0x014,
        idle_inside: true,
        dur_s: 8.0,
        calls: vec![
            c(0x1230, 12345, 0, 0x010, true, false, 0.6, 2.2),
            c(0x2340, 2222, 8, 0x020, true, true, 2.8, 4.2),
            c(0x0450, 777, 2, 0x030, true, false, 4.8, 6.2),
        ],
    }
}

pub fn grant_osws(c: &Call) -> [Osw; 2] {
    [
        Osw {
            addr: c.src,
            group: c.group,
            cmd: if c.digital { 0x321 } else { 0x308 },
        },
        Osw {
            addr: (c.tg & 0xFFF0) | (c.options & 0xF),
            group: c.group,
            cmd: c.chan,
        },
    ]
}

/// The frame bits of a scene, a random lead-in included.
pub fn scene_bits(s: &Scene, seed: u64) -> Vec<u8> {
    let mut rng = Rng::new(seed);
    let mut bits: Vec<u8> = (0..200).map(|_| rng.bit()).collect();
    let frame_s = FRAME_BITS as f64 / BAUD;
    let lead = 200.0 / BAUD;
    let n = ((s.dur_s - lead) / frame_s).max(0.0) as usize;
    let mut pending: VecDeque<Osw> = VecDeque::new();
    let mut next_update = vec![0.0; s.calls.len()];
    let mut granted = vec![false; s.calls.len()];
    let mut period = 0;
    for f in 0..n {
        let t = lead + f as f64 * frame_s;
        if pending.len() < 3 {
            for (i, k) in s.calls.iter().enumerate() {
                if !granted[i] && t >= k.start_s - 0.05 && t < k.end_s {
                    granted[i] = true;
                    next_update[i] = t + 0.25;
                    pending.extend(grant_osws(k));
                } else if granted[i] && t < k.end_s && t >= next_update[i] {
                    next_update[i] = t + 0.25;
                    pending.push_back(Osw {
                        addr: (k.tg & 0xFFF0) | (k.options & 0xF),
                        group: true,
                        cmd: k.chan,
                    });
                }
            }
            if pending.is_empty() {
                period += 1;
                let idle = Osw {
                    addr: 0,
                    group: false,
                    cmd: 0x2F8,
                };
                if period % 24 == 0 {
                    pending.push_back(Osw {
                        addr: s.system,
                        group: true,
                        cmd: 0x308,
                    });
                    pending.push_back(Osw {
                        addr: 0x1F00 | 0x12,
                        group: false,
                        cmd: s.control_chan,
                    });
                } else if period % 24 == 12 {
                    pending.push_back(Osw {
                        addr: s.system,
                        group: true,
                        cmd: 0x308,
                    });
                    pending.push_back(Osw {
                        addr: ((s.site - 1) << 10) | ((s.site_band & 7) << 7) | (s.features & 0x3F),
                        group: true,
                        cmd: 0x320,
                    });
                    if s.idle_inside {
                        pending.push_back(idle);
                    }
                    pending.push_back(Osw {
                        addr: 0x6000 | s.control_chan,
                        group: false,
                        cmd: 0x30B,
                    });
                } else if period % 24 == 6 {
                    pending.push_back(Osw {
                        addr: (1 << 13) | 0x1000 | 0x25,
                        group: false,
                        cmd: 0x3C0,
                    });
                } else {
                    pending.push_back(idle);
                }
            }
        }
        let o = pending.pop_front().unwrap_or_default();
        bits.extend(frame_bits(&o));
    }
    bits
}

/// The looping control channel.
pub struct SmartnetGen {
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

impl SmartnetGen {
    /// SNR in 12.5 kHz.
    pub fn new(id: ModeId, scene: &Scene, snr_db: f64, cfo_hz: f64, ppm: f64) -> SmartnetGen {
        let amp = 0.1f32;
        let nb = f64::from(amp * amp) / 10f64.powf(snr_db / 10.0);
        SmartnetGen {
            id,
            bits: scene_bits(scene, 1),
            pos: 0.0,
            step: BAUD * (1.0 + ppm * 1e-6) / RATE,
            lev: 0.0,
            a: 1.0 - (-2.0 * PI * 3000.0 / RATE).exp(),
            phase: 0.0,
            dev: 1200.0,
            off: cfo_hz,
            amp,
            rng: Rng::new(7),
            noise_var: (nb * RATE / 12_500.0) as f32,
        }
    }
}

impl Generator for SmartnetGen {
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
