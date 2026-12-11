// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! P25 Phase 2 test signal (a port of `p25p2_gen.cpp`): a base station downlink of two logical channels, differential QPSK through
//! a root raised cosine. Idle channels send MAC_SIGNAL bursts with the system messages round robin; a call sends MAC_PTT, voice
//! bursts with the ESS, MAC_ACTIVE in the SACCH and MAC_END_PTT. The voice frames are a known pattern (there is no free AMBE+2
//! encoder). The MAC PDUs use the coding of the standard (the C++ program's earlier private layout is not ported).

use super::proto::*;
use crate::common::{Rng, add_noise};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

pub const RATE: f64 = 48_000.0;
pub const SPS: usize = 8;

#[derive(Clone, Debug)]
pub struct Call {
    pub channel: usize,
    pub start_sf: usize,
    pub n_sf: usize,
    pub src: u32,
    pub group: u32,
    pub alg: i32,
    pub key: u32,
    pub unit_to_unit: bool,
    pub svc: u8,
}

#[derive(Clone, Debug)]
pub struct Scene {
    pub superframes: usize,
    pub lead: usize,
    pub nac: u32,
    pub scramble: bool,
    pub wacn: u32,
    pub sys: u32,
    pub seed: u64,
    pub calls: Vec<Call>,
    pub sys_msgs: Vec<Vec<u8>>,
}

pub const WACN: u32 = 0xBEE00;
pub const SYS: u32 = 0x3A5;
pub const NAC: u32 = 0x293;

pub fn demo_scene() -> Scene {
    Scene {
        superframes: 14,
        lead: 13,
        nac: NAC,
        scramble: false,
        wacn: WACN,
        sys: SYS,
        seed: 7,
        calls: vec![
            Call {
                channel: 1,
                start_sf: 1,
                n_sf: 5,
                src: 1_234_567,
                group: 1001,
                alg: ALG_CLEAR,
                key: 0,
                unit_to_unit: false,
                svc: 0,
            },
            Call {
                channel: 2,
                start_sf: 4,
                n_sf: 6,
                src: 7_654_321,
                group: 2002,
                alg: 0x84,
                key: 0x1234,
                unit_to_unit: false,
                svc: 0x80,
            },
        ],
        sys_msgs: vec![
            msg_net_sts(1, u64::from(WACN), u64::from(SYS), 0x1001, 0x70),
            msg_rfss_sts(1, u64::from(SYS), 1, 2, 0x1001, 0x70),
            msg_iden_up(1, 100, 0x100 | 180, 100, 851_006_250 / 5),
            msg_adj_sts(1, u64::from(SYS), 1, 3, 0x1020, 0x70),
            msg_grp_v_grant(0, 0x1010, 3003, 5555),
        ],
    }
}

fn mix(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^ (x >> 31)
}

#[derive(PartialEq, Eq, Clone, Copy)]
enum Kind {
    V4,
    V2,
    Sig,
}
fn kind_of(channel: usize, p: usize) -> Kind {
    if p == 5 {
        Kind::Sig
    } else if (channel == 1 && p == 4) || (channel == 2 && p == 3) {
        Kind::V2
    } else {
        Kind::V4
    }
}
const SLOT_OF: [[usize; 6]; 2] = [[0, 2, 4, 6, 8, 11], [1, 3, 5, 7, 9, 10]];

fn call_at(s: &Scene, ch: usize, sf: usize) -> Option<&Call> {
    s.calls
        .iter()
        .find(|k| k.channel == ch && sf >= k.start_sf && sf < k.start_sf + k.n_sf)
}
fn carries_voice(k: &Call, sf: usize, p: usize) -> bool {
    !(sf == k.start_sf && p == 0) && p != 5
}

pub fn voice_bits(channel: usize, index: usize) -> [u8; 72] {
    let mut x = mix(((channel as u64) << 32) ^ index as u64);
    let mut b = [0u8; 72];
    for (i, v) in b.iter_mut().enumerate() {
        if i % 64 == 0 && i > 0 {
            x = mix(x);
        }
        *v = ((x >> (i % 64)) & 1) as u8;
    }
    b
}

/// The voice frames a call puts on the air.
pub fn voice_frames(s: &Scene, channel: usize) -> usize {
    let mut n = 0;
    for k in s.calls.iter().filter(|k| k.channel == channel) {
        for sf in k.start_sf..(k.start_sf + k.n_sf).min(s.superframes) {
            for p in 0..6 {
                if carries_voice(k, sf, p) {
                    n += if kind_of(channel, p) == Kind::V4 {
                        4
                    } else {
                        2
                    };
                }
            }
        }
    }
    n
}

pub fn dibits(c: &Scene) -> Vec<u8> {
    let mut out = Vec::new();
    let mut rs = mix(c.seed);
    let mut rnd = move || {
        rs = mix(rs);
        (rs & 3) as u8
    };
    for _ in 0..c.lead {
        out.push(rnd());
    }
    let seq = if c.scramble {
        scramble_seq(c.wacn, c.sys, c.nac)
    } else {
        vec![0u8; SCRAMBLE_DIBITS]
    };
    let mut vidx = [0usize; 3];
    let mut ess_part = [0usize; 3];
    let mut sys_idx = 0;
    for sf in 0..c.superframes {
        let mut burst = [[0u8; BURST]; SLOTS];
        for ch in 1..=2usize {
            for p in 0..6 {
                let b = &mut burst[SLOT_OF[ch - 1][p]];
                for v in b.iter_mut() {
                    *v = rnd();
                }
                let sig = |b: &mut [u8; BURST], facch: bool, mac: &[u8]| {
                    payload_put(&mac_encode_air(facch, mac), b);
                    duid_put(if facch { DUID_FACCH } else { DUID_SACCH }, b);
                };
                let Some(call) = call_at(c, ch, sf) else {
                    let facch = p != 5;
                    let n = if facch {
                        FACCH_AIR_BYTES
                    } else {
                        SACCH_AIR_BYTES
                    };
                    let m = if c.sys_msgs.is_empty() {
                        mac_idle(n)
                    } else {
                        let m = mac_signal(
                            n,
                            std::slice::from_ref(&c.sys_msgs[sys_idx % c.sys_msgs.len()]),
                        );
                        sys_idx += 1;
                        m
                    };
                    sig(b, facch, &m);
                    continue;
                };
                let first = sf == call.start_sf;
                let last = sf == call.start_sf + call.n_sf - 1;
                let mut mi = [0u8; 9];
                if call.alg != ALG_CLEAR {
                    for (i, m) in mi.iter_mut().enumerate() {
                        *m = 0x11 * (i as u8 + 1);
                    }
                }
                let key = if call.alg == ALG_CLEAR { 0 } else { call.key };
                if first && p == 0 {
                    sig(
                        b,
                        true,
                        &mac_ptt(
                            FACCH_AIR_BYTES,
                            call.src,
                            call.group,
                            call.alg,
                            key,
                            Some(&mi),
                        ),
                    );
                    continue;
                }
                if last && p == 5 {
                    sig(
                        b,
                        true,
                        &mac_end_ptt(FACCH_AIR_BYTES, call.src, call.group, c.nac),
                    );
                    continue;
                }
                if p == 5 {
                    let m = if call.unit_to_unit {
                        mac_active_uu(SACCH_AIR_BYTES, call.svc, call.group, call.src)
                    } else {
                        mac_active(SACCH_AIR_BYTES, call.svc, call.group, call.src)
                    };
                    sig(b, false, &m);
                    continue;
                }
                let (eb, ea) = ess_encode(call.alg, key as i32, &mi);
                let v4 = kind_of(ch, p) == Kind::V4;
                for k in 0..(if v4 { 4 } else { 2 }) {
                    let v = voice_bits(ch, vidx[ch]);
                    vidx[ch] += 1;
                    voice_put(&v, VOICE_OFF[k], b);
                }
                if v4 {
                    if ess_part[ch] >= 4 {
                        ess_part[ch] = 0;
                    }
                    hexbits_put(
                        &eb[4 * ess_part[ch]..4 * ess_part[ch] + 4],
                        &mut b[ESS_B_POS..],
                    );
                    ess_part[ch] += 1;
                } else {
                    hexbits_put(&ea[..16], &mut b[ESS_A1_POS..]);
                    hexbits_put(&ea[16..], &mut b[ESS_A2_POS..]);
                    ess_part[ch] = 0;
                }
                duid_put(if v4 { DUID_4V } else { DUID_2V }, b);
            }
        }
        for (s, b) in burst.iter_mut().enumerate() {
            for i in ISCH..BURST {
                if !is_duid_pos(i) {
                    b[i] ^= seq[s * BURST + i];
                }
            }
            if s & 2 != 0 {
                isch_sync(b);
            } else {
                isch_info(
                    isch_info_of((s & 1) as i32, (s / 4) as i32, 0, (sf & 3) as i32),
                    b,
                );
            }
            out.extend_from_slice(b);
        }
    }
    out
}

/// Unit-power samples of the dibits at 48 kHz.
pub fn modulate(d: &[u8]) -> Vec<Complex32> {
    let span = 6usize;
    let g: Vec<f64> = (0..=2 * span * SPS)
        .map(|i| rrc_impulse((i as f64 - (span * SPS) as f64) / SPS as f64, ROLL_OFF))
        .collect();
    let n_out = (d.len() + 2 * span) * SPS;
    let mut y = vec![(0f64, 0f64); n_out];
    let mut ph8 = 0i32;
    for (k, &v) in d.iter().enumerate() {
        ph8 += dibit_step(v);
        let a = f64::from(ph8) * PI / 4.0;
        let (s, c) = a.sin_cos();
        let centre = (k + span) * SPS;
        for (j, gj) in g.iter().enumerate() {
            let o = &mut y[centre + j - span * SPS];
            o.0 += c * gj;
            o.1 += s * gj;
        }
    }
    let pw: f64 = y.iter().map(|v| v.0 * v.0 + v.1 * v.1).sum::<f64>() / n_out.max(1) as f64;
    let sc = if pw > 0.0 { 1.0 / pw.sqrt() } else { 1.0 };
    y.iter()
        .map(|v| Complex32::new((v.0 * sc) as f32, (v.1 * sc) as f32))
        .collect()
}

pub struct P25p2Gen {
    id: ModeId,
    iq: Vec<Complex32>,
    pos: f64,
    adv: f64,
    rot: f64,
    step: f64,
    amp: f32,
    rng: Rng,
    noise_var: f32,
}

impl P25p2Gen {
    /// SNR in 12.5 kHz.
    pub fn new(id: ModeId, scene: &Scene, snr_db: f64, cfo_hz: f64, ppm: f64) -> P25p2Gen {
        let amp = 0.1f32;
        let nb = f64::from(amp * amp) / 10f64.powf(snr_db / 10.0);
        let mut iq = modulate(&dibits(scene));
        if iq.is_empty() {
            iq.push(Complex32::new(0.0, 0.0));
        }
        P25p2Gen {
            id,
            iq,
            pos: 0.0,
            adv: 1.0 + ppm * 1e-6,
            rot: 0.0,
            step: 2.0 * PI * cfo_hz / RATE,
            amp,
            rng: Rng::new(11),
            noise_var: (nb * RATE / 12_500.0) as f32,
        }
    }
    /// Samples in one pass of the scene.
    pub fn len(&self) -> usize {
        self.iq.len()
    }
    pub fn is_empty(&self) -> bool {
        self.iq.is_empty()
    }
}

impl Generator for P25p2Gen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let len = self.iq.len();
        for o in out.iter_mut() {
            let i0 = self.pos as usize;
            let fr = (self.pos - i0 as f64) as f32;
            let (a, b) = (self.iq[i0 % len], self.iq[(i0 + 1) % len]);
            let r = Complex32::new(self.rot.cos() as f32, self.rot.sin() as f32);
            *o = (a + (b - a) * fr) * r * self.amp;
            self.rot = (self.rot + self.step) % (2.0 * PI);
            self.pos += self.adv;
            if self.pos >= len as f64 {
                self.pos -= len as f64;
            }
        }
        add_noise(&mut self.rng, out, self.noise_var);
    }
}
