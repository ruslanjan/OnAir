// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TETRA DMO test signal (a port of `tetradmo_gen.cpp`): calls of DSBs with DM-SETUP in slot 1 of consecutive frames,
//! then traffic DNBs (random speech bits, scrambled with the DM colour code) in slot 1 of frames 1 - 17 with a DSB
//! DM-OCCUPIED in frame 18, then DM-TX CEASED. The other slots are silent. pi/4-DQPSK at 18 ksym/s, 72 kHz.

use super::proto::*;
use crate::common::{Rng, add_noise, noise_var};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_mode_dmr::tetra::phy::{
    BSCH, Modulator, SCH_HD, SPS, encode_channel, scramble, scrambler_init,
};
use std::f64::consts::PI;

pub const RATE: f64 = 72_000.0;
/// The modulator's delay, symbols (its filter half-length).
const MOD_DELAY: usize = 8;

#[derive(Clone, Copy, Debug)]
pub struct CallCfg {
    pub src: u32,
    pub dest: u32,
    pub mni: u32,
    pub group: bool,
    pub e2e: bool,
    pub ai_enc_state: u32,
    pub comm_type: u32,
    pub traffic_frames: usize,
    pub setup_repeats: usize,
    pub release: bool,
}

impl Default for CallCfg {
    fn default() -> Self {
        CallCfg {
            src: 0x1A2B3C,
            dest: 0x4D5E6F,
            mni: (262 << 14) | 1001,
            group: true,
            e2e: false,
            ai_enc_state: 0,
            comm_type: 0,
            traffic_frames: 40,
            setup_repeats: 4,
            release: true,
        }
    }
}

/// The test scene: a clear group call, then an end-to-end encrypted individual call.
pub fn demo_calls() -> Vec<CallCfg> {
    vec![
        CallCfg::default(),
        CallCfg {
            src: 2001,
            dest: 3003,
            group: false,
            e2e: true,
            traffic_frames: 20,
            ..CallCfg::default()
        },
    ]
}

/// Baseband at 72 kHz (unit power while a burst is on, 0 otherwise) of the calls, with silent slots around them.
pub fn scene_iq(calls: &[CallCfg], seed: u64) -> Vec<Complex32> {
    let mut rng = Rng::new(seed);
    let mut mod_ = Modulator::new();
    let mut base: Vec<Complex32> = Vec::new();
    let mut gate: Vec<bool> = Vec::new(); // per symbol
    let (mut frame, mut tn) = (1u32, 1u32);
    let advance = |frame: &mut u32, tn: &mut u32| {
        *tn += 1;
        if *tn > 4 {
            *tn = 1;
            *frame += 1;
            if *frame > 18 {
                *frame = 1;
            }
        }
    };
    let mut send = |burst: Option<&[u8]>, base: &mut Vec<Complex32>, gate: &mut Vec<bool>| {
        let mut slot: Vec<u8> = (0..510).map(|i| (i & 1) as u8).collect();
        if let Some(b) = burst {
            slot[BURST_START_BIT..BURST_START_BIT + BURST_BITS].copy_from_slice(b);
        }
        mod_.push(&slot, base);
        for s in 0..255 {
            let bit = 2 * s;
            gate.push(
                burst.is_some() && (BURST_START_BIT..BURST_START_BIT + BURST_BITS).contains(&bit),
            );
        }
    };
    let z = scrambler_init(0, 0, 0);
    for c in calls {
        let dcc = dcc_init(c.mni, c.src);
        let dsb_slot = |t: u32, fc: u32, frame: u32, tn: u32| {
            let s = SyncS {
                comm_type: c.comm_type,
                slot: tn,
                frame,
                ai_enc_state: c.ai_enc_state,
                tvp: 0x12345,
                ksg: 2,
                key_number: 3,
                ..SyncS::default()
            };
            let m = DmMessage {
                frame_countdown: fc,
                dest: c.dest,
                src: c.src,
                mni: c.mni,
                message_type: t,
                setup_known: t == DM_SETUP,
                group_call: c.group,
                e2e_encrypted: c.e2e,
                circuit_mode: 1,
                priority: 2,
                power_class: 4,
                timing_flag: true,
                ..DmMessage::default()
            };
            let bs = encode_channel(&encode_sync_s(&s), BSCH, z);
            let bh = encode_channel(&encode_sync_h(&m, c.comm_type), SCH_HD, z);
            dsb(&bs, &bh)
        };
        for _ in 0..8 {
            send(None, &mut base, &mut gate);
            advance(&mut frame, &mut tn);
        }
        for r in 0..c.setup_repeats {
            while tn != 1 {
                send(None, &mut base, &mut gate);
                advance(&mut frame, &mut tn);
            }
            let b = dsb_slot(DM_SETUP, (c.setup_repeats - 1 - r) as u32 & 3, frame, tn);
            send(Some(&b), &mut base, &mut gate);
            advance(&mut frame, &mut tn);
        }
        let mut sent = 0;
        while sent < c.traffic_frames {
            if tn == 1 && frame < 18 {
                let mut t5: Vec<u8> = (0..432).map(|_| (rng.next_u64() >> 40) as u8 & 1).collect();
                scramble(&mut t5, dcc);
                let b = dnb(&t5[..216], &t5[216..], false);
                send(Some(&b), &mut base, &mut gate);
                sent += 1;
            } else if tn == 1 {
                let b = dsb_slot(DM_OCCUPIED, 0, frame, tn);
                send(Some(&b), &mut base, &mut gate);
            } else {
                send(None, &mut base, &mut gate);
            }
            advance(&mut frame, &mut tn);
        }
        if c.release {
            while tn != 1 {
                send(None, &mut base, &mut gate);
                advance(&mut frame, &mut tn);
            }
            let b = dsb_slot(DM_TX_CEASED, 0, frame, tn);
            send(Some(&b), &mut base, &mut gate);
            advance(&mut frame, &mut tn);
        }
        for _ in 0..24 {
            send(None, &mut base, &mut gate);
            advance(&mut frame, &mut tn);
        }
    }
    for (i, v) in base.iter_mut().enumerate() {
        let s = i / SPS;
        let on = s >= MOD_DELAY && gate.get(s - MOD_DELAY).copied().unwrap_or(false);
        if !on {
            *v = Complex32::new(0.0, 0.0);
        }
    }
    base
}

pub struct DmoGen {
    id: ModeId,
    base: Vec<Complex32>,
    pos: f64,
    step: f64,
    ph: f64,
    dph: f64,
    amp: f32,
    rng: Rng,
    nvar: f32,
}

impl DmoGen {
    /// `snr_db` in 18 kHz (Es/N0 while a burst is on), `cfo_hz` carrier offset, `ppm` symbol clock error.
    pub fn new(id: ModeId, snr_db: f64, cfo_hz: f64, ppm: f64) -> DmoGen {
        let amp = 0.5f32;
        DmoGen {
            id,
            base: scene_iq(&demo_calls(), 5),
            pos: 0.0,
            step: 1.0 + ppm * 1e-6,
            ph: 0.0,
            dph: 2.0 * PI * cfo_hz / RATE,
            amp,
            rng: Rng::new(31),
            nvar: noise_var(f64::from(amp * amp), snr_db, RATE, 18_000.0),
        }
    }
}

impl Generator for DmoGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let n = self.base.len();
        if n < 2 {
            out.fill(Complex32::new(0.0, 0.0));
            return;
        }
        for o in out.iter_mut() {
            let k = self.pos as usize;
            let fr = (self.pos - k as f64) as f32;
            let a = self.base[k % n];
            let b = self.base[(k + 1) % n];
            let v = a * (1.0 - fr) + b * fr;
            let r = Complex32::new(self.ph.cos() as f32, self.ph.sin() as f32);
            *o = v * r * self.amp;
            self.ph = (self.ph + self.dph) % (2.0 * PI);
            self.pos += self.step;
            if self.pos >= n as f64 {
                self.pos -= n as f64;
            }
        }
        add_noise(&mut self.rng, out, self.nvar);
    }
}
