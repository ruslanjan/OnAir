// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TETRAPOL test signal (a port of `tetrapol_gen.cpp`): PAS 0001-2 frames on a GMSK (BT 0.25, h 0.5) 8 kbit/s carrier.
//! Scene 0 is a control channel superframe of 200 frames (D_SYSTEM_INFO on the BCH, the PCH paging the clear group, RCH
//! acknowledgements, a clear and an encrypted D_GROUP_ACTIVATION and D_NEIGHBOURING_CELL on the SDCH, fill frames); scenes 1 and 2
//! are a traffic channel with a clear or an encrypted call (D_CALL_START x3, the talking party, D_START_SPEECH, 150 voice frames,
//! D_CALL_END x2, D_CHANNEL_FREE, fill frames).

use super::codec::*;
use super::link::*;
use crate::common::{Rng, add_noise};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

pub const BAUD: f64 = 8000.0;
pub const SPS: usize = 8;
pub const RATE: f64 = BAUD * SPS as f64;

pub const COUNTRY: i32 = 33;
pub const SYSTEM: i32 = 7;
pub const BN: i32 = 2;
pub const CELL: i32 = 18;
pub const RSW: i32 = 3;
pub const LA: i32 = 101;
pub const SCRAMBLE: i32 = 5;
pub const GROUP: i32 = 1234;
pub const CHANNEL: i32 = 40;
pub const KEY_CLEAR: i32 = 0x00;
pub const KEY_CIPH: i32 = 0x13;
pub const VOICE_FRAMES: u32 = 150;
pub const NEIGHBOUR_CH: i32 = 52;
pub const TALKER: &str = "290-2-84-509";
pub const RCH_X: i32 = 0x123;

type Frames = Vec<[u8; FRAME_BITS]>;

fn frames(block: &[u8], scr: i32, band: i32, asb0: u8) -> Frames {
    block_frames(block, scr, asb0)
        .iter()
        .map(|f| encode_data_frame(f, band))
        .collect()
}

fn ui(t: &[u8]) -> Vec<u8> {
    let nb = ui_block_bytes(t.len());
    build_hdlc(0, 7, 0xfff, CMD_UI, &ui_info(t, nb), nb)
}

fn stuffing() -> Vec<u8> {
    vec![0x70, 0x00, 0x03, 0x48, 0x57, 0x63, 0xe6, 0x90]
}

fn tp_address() -> Vec<u8> {
    let info = [
        0x01, 0xa0, 0x12, 0x90, 0x28, 0x45, 0x09, 0xff, 0xff, 0xff, 0xff,
    ];
    build_hdlc(0, 7, 0xfff, CMD_UI_CD, &info, 16)
}

fn vch(codop: u8) -> Vec<u8> {
    build_hdlc(0, 7, 0xfff, CMD_UI_VCH, &[codop, 0, 1], 8)
}

fn neighbours() -> Vec<u8> {
    vec![
        0x94,
        0x02,
        0x00,
        (0x20 | (NEIGHBOUR_CH >> 8)) as u8,
        (NEIGHBOUR_CH & 255) as u8,
        0x83,
        0x20,
        41,
        0x83,
        0x02,
        0x04,
        19,
        0x30,
        20,
        0x30,
    ]
}

fn control_superframe(scr: i32, band: i32) -> Vec<u8> {
    let mut sf: Vec<Option<[u8; FRAME_BITS]>> = vec![None; 200];
    let mut si = SysInfo {
        country: COUNTRY,
        system_id: SYSTEM,
        loc_area: LA,
        bn_id: BN,
        bs_id: CELL,
        rsw_id: RSW,
        u_scramble: scr,
        ..SysInfo::default()
    };
    for half in 0..2usize {
        si.bch = half as i32;
        for (k, f) in frames(&ui(&build_sys_info(&si)), scr, band, 0)
            .into_iter()
            .enumerate()
        {
            sf[100 * half + k] = Some(f);
        }
        let mut pch = vec![0u8; 16];
        pch[0] = 0x28;
        pch[8] = (GROUP >> 8) as u8;
        pch[9] = (GROUP & 255) as u8;
        for i in 1..4 {
            pch[8 + 2 * i] = 0x70;
        }
        let pf = frames(&pch, scr, band, 0);
        sf[100 * half + 98] = pf.first().copied();
        sf[100 * half + 99] = pf.get(1).copied();
    }
    for f in (14..200).step_by(25) {
        let mut r = vec![
            (0x10 | (RCH_X >> 8)) as u8,
            (RCH_X & 255) as u8,
            0x70,
            0x00,
            0xc0,
            0x00,
        ];
        append_fcs(&mut r);
        sf[f] = frames(&r, scr, band, 0).first().copied();
    }
    let mut q: Vec<Frames> = Vec::new();
    for _ in 0..3 {
        q.push(frames(
            &ui(&build_group_activation(GROUP, CHANNEL, scr, KEY_CLEAR)),
            scr,
            band,
            0,
        ));
        q.push(frames(
            &ui(&build_group_activation(
                GROUP + 1,
                CHANNEL + 1,
                scr + 1,
                KEY_CIPH,
            )),
            scr,
            band,
            0,
        ));
        q.push(frames(&ui(&neighbours()), scr, band, 0));
    }
    let fill = frames(&stuffing(), scr, band, 0)[0];
    let mut qi = 0;
    let mut f = 0;
    while f < 200 {
        if sf[f].is_some() {
            f += 1;
            continue;
        }
        let room = sf[f..].iter().take_while(|x| x.is_none()).count();
        if qi < q.len() && q[qi].len() <= room {
            for (k, fr) in q[qi].iter().enumerate() {
                sf[f + k] = Some(*fr);
            }
            f += q[qi].len();
            qi += 1;
        } else {
            sf[f] = Some(fill);
            f += 1;
        }
    }
    sf.into_iter().flat_map(|f| f.unwrap_or(fill)).collect()
}

/// The frame bits (before the transmission differential) of one cycle of a scene.
pub fn cycle_bits(scene: u32, scr: i32, band: i32) -> Vec<u8> {
    if scene == 0 {
        return control_superframe(scr, band);
    }
    let mut x: Vec<u8> = Vec::new();
    let key = match scene {
        1 => KEY_CLEAR,
        2 => KEY_CIPH,
        _ => -1,
    };
    let raw = |x: &mut Vec<u8>, b: &[u8], asb0: u8| {
        for f in frames(b, scr, band, asb0) {
            x.extend_from_slice(&f);
        }
    };
    for _ in 0..3 {
        raw(&mut x, &ui(&build_call_start(key)), 0);
    }
    raw(&mut x, &tp_address(), 1);
    raw(&mut x, &vch(3), 1);
    for i in 0..VOICE_FRAMES {
        let v = VoiceFrame {
            codec: known_voice_bits(i),
            scramble: scr,
            ..VoiceFrame::default()
        };
        x.extend_from_slice(&encode_voice_frame(&v, band));
    }
    for _ in 0..2 {
        raw(&mut x, &ui(&build_call_end()), 0);
    }
    raw(&mut x, &vch(0), 1);
    while x.len() < FRAME_BITS * 200 {
        raw(&mut x, &stuffing(), 0);
    }
    x
}

/// GMSK, BT 0.25, h 0.5, 8 samples a symbol, as one closed loop.
fn gmsk(e: &[u8], invert: bool) -> Vec<Complex32> {
    let n = e.len() * SPS;
    if n == 0 {
        return vec![Complex32::new(1.0, 0.0)];
    }
    let nrz: Vec<f64> = (0..n)
        .map(|i| {
            if (e[i / SPS] & 1) ^ u8::from(invert) == 1 {
                -1.0
            } else {
                1.0
            }
        })
        .collect();
    let sigma = 2f64.ln().sqrt() / (2.0 * PI * 0.25) * SPS as f64;
    let half = 2 * SPS as i64;
    let mut g: Vec<f64> = (-half..=half)
        .map(|k| (-0.5 * (k * k) as f64 / (sigma * sigma)).exp())
        .collect();
    let s: f64 = g.iter().sum();
    g.iter_mut().for_each(|v| *v /= s);
    let mut out = Vec::with_capacity(n);
    let mut ph = 0f64;
    for i in 0..n {
        let mut f = 0.0;
        for (j, gk) in g.iter().enumerate() {
            let idx = (i as i64 + n as i64 + j as i64 - half) as usize % n;
            f += gk * nrz[idx];
        }
        ph += (PI / 2.0) / SPS as f64 * f;
        out.push(Complex32::new(ph.cos() as f32, ph.sin() as f32));
    }
    out
}

pub struct TetrapolGen {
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

impl TetrapolGen {
    /// SNR in 12.5 kHz; `scene` 0 control channel, 1 clear call, 2 encrypted call.
    pub fn new(
        id: ModeId,
        scene: u32,
        band: i32,
        invert: bool,
        snr_db: f64,
        cfo_hz: f64,
        ppm: f64,
    ) -> TetrapolGen {
        let mut e = cycle_bits(scene, SCRAMBLE, band);
        let last = e.last().copied().unwrap_or(0) & 1;
        diff_encode(&mut e, last);
        let amp = 0.1f32;
        let nb = f64::from(amp * amp) / 10f64.powf(snr_db / 10.0);
        TetrapolGen {
            id,
            iq: gmsk(&e, invert),
            pos: 0.0,
            adv: 1.0 + ppm * 1e-6,
            rot: 0.0,
            step: 2.0 * PI * cfo_hz / RATE,
            amp,
            rng: Rng::new(9),
            noise_var: (nb * RATE / 12_500.0) as f32,
        }
    }
}

impl Generator for TetrapolGen {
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
