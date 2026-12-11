// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Test signals of the extra links, from the generators of tests/xlink: a scene per protocol that repeats, with noise. Only
//! for tests and the demo source: nothing here transmits.

use super::*;
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug)]
pub struct GenCfg {
    pub id: ModeId,
    /// Complex noise, standard deviation per component.
    pub sigma: f64,
    /// Added to every carrier.
    pub cfo_hz: f64,
    pub seed: u64,
}

impl GenCfg {
    pub fn new(id: ModeId) -> Self {
        let sigma = match id {
            MIOTY_ID => 0.5,
            WINMOR_ID => 0.05,
            _ => 0.01,
        };
        GenCfg {
            id,
            sigma,
            cfo_hz: 0.0,
            seed: 5,
        }
    }
}

pub const WFB_LINK_A: u32 = 0x12_3456 << 8 | 1;
pub const WFB_LINK_B: u32 = 0xAB_CDEF << 8 | 16;

fn push(a: &mut Vec<Complex32>, b: &[Complex32], gap: usize) {
    a.extend_from_slice(b);
    a.resize(a.len() + gap, Complex32::default());
}

/// The wfb-ng / OpenHD scene of test_xlink_wfb.cpp: a session packet and FEC blocks 1, 2 (fragment 5 lost) and 4 of link A,
/// one frame of link B, two OpenHD frames, an ordinary Wi-Fi broadcast (not ours).
pub fn wfb_scene() -> Vec<Complex32> {
    use super::ht::ht_ppdu;
    use super::wfb::*;
    let mut s = vec![Complex32::default(); 3000];
    push(
        &mut s,
        &ht_ppdu(&wfb_session(WFB_LINK_A), 1, false, 0x5D),
        1500,
    );
    for b in [1u64, 2, 4] {
        for fr in 0..12u8 {
            if b == 2 && fr == 5 {
                continue;
            }
            push(
                &mut s,
                &ht_ppdu(&wfb_data(WFB_LINK_A, b, fr, 500), 2, false, 0x5D),
                700,
            );
        }
    }
    push(
        &mut s,
        &ht_ppdu(&wfb_data(WFB_LINK_B, 7, 0, 800), 3, true, 0x5D),
        900,
    );
    push(
        &mut s,
        &ht_ppdu(&openhd(1, 13, 0x1122_3344_5566_7788, 1200), 3, false, 0x5D),
        900,
    );
    push(
        &mut s,
        &ht_ppdu(&openhd(2, 14, 42, 300), 1, false, 0x5D),
        900,
    );
    let mut f = vec![
        0x08, 0x02, 0, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 2, 0, 0, 0, 0, 1, 2, 0, 0, 0, 0, 1,
        0, 0,
    ];
    f.resize(100, 0x5A);
    push(&mut s, &ht_ppdu(&with_fcs(f), 3, false, 0x5D), 1000);
    s.resize(s.len() + 5000, Complex32::default());
    s
}

/// A mioty MPDU of the C++ test: short address 1234, data only.
pub fn mioty_mpdu(n: usize, seed: u64) -> Vec<u8> {
    let mut r = Rng::new(seed);
    let mut m: Vec<u8> = (0..n).map(|_| r.next_u32() as u8).collect();
    m[0] = 0;
    m[1] = 0x12;
    m[2] = 0x34;
    m
}

/// NR+ test headers: a Type 1 and a Type 2 field.
pub fn nr_headers() -> [nrplus::Header; 2] {
    [
        nrplus::Header {
            kind: 1,
            length: 3,
            network_id: 0x5A,
            tx_id: 0xBEEF,
            power: 7,
            mcs: 2,
            ..Default::default()
        },
        nrplus::Header {
            kind: 2,
            format: 1,
            length_type: 1,
            length: 1,
            network_id: 0x21,
            tx_id: 0x1234,
            power: 3,
            mcs: 4,
            rx_id: 0xCAFE,
            rv: 2,
            harq: 5,
            fb_format: 1,
            fb_info: 0x123,
            ..Default::default()
        },
    ]
}

fn rotate(x: &mut [Complex32], f: f64, fs: f64) {
    if f == 0.0 {
        return;
    }
    for (i, v) in x.iter_mut().enumerate() {
        let ph = 2.0 * PI * f * i as f64 / fs;
        *v *= Complex32::new(ph.cos() as f32, ph.sin() as f32);
    }
}

/// One period of the clean scene of a mode, every carrier moved by `cfo`.
pub fn scene(id: ModeId, cfo: f64) -> Vec<Complex32> {
    let fs = rate_of(id);
    let mut x = match id {
        WFB_ID => wfb_scene(),
        MIOTY_ID => {
            let t = mioty::SPS as i64;
            let mut x = vec![Complex32::default(); (16_000 * t) as usize];
            mioty::add_frame(
                &mut x,
                &mioty_mpdu(16, 1),
                0,
                fs,
                -12.0 * mioty::CARRIER_STEP - 11_000.0,
                50 * t,
                0,
            );
            mioty::add_frame(
                &mut x,
                &mioty_mpdu(24, 2),
                9,
                fs,
                -12.0 * mioty::CARRIER_STEP + 14_000.0,
                1500 * t,
                0,
            );
            x
        }
        NRPLUS_ID => {
            let mut x = vec![Complex32::default(); 4000];
            for (i, h) in nr_headers().iter().enumerate() {
                let p = nrplus::tx_packet(
                    &nrplus::header_bits(h),
                    10 + 5 * i,
                    3 + i as u64,
                    if i == 1 { 0x5555 } else { 0 },
                );
                push(&mut x, &p, 6000);
            }
            x
        }
        NPR_ID => {
            let mut x = vec![Complex32::default(); 4000];
            let mut r = Rng::new(9);
            for (net, sps, off) in [(5usize, 4usize, 30e3), (12, 20, -6e3)] {
                let pay: Vec<u8> = (0..120).map(|_| r.next_u32() as u8).collect();
                let mut f = npr::tx_frame(net, &pay, sps);
                rotate(&mut f, off, fs);
                push(&mut x, &f, 8000);
            }
            x
        }
        _ => {
            let mut x = vec![Complex32::default(); 9000];
            push(
                &mut x,
                &winmor::tx_pilot_frame(24, &[1, 6, 3, 4], 0.0, 12),
                30_000,
            );
            x
        }
    };
    rotate(&mut x, cfo, fs);
    x
}

/// The looping test signal of one extra-link mode.
pub struct XlGen {
    id: ModeId,
    scene: Vec<Complex32>,
    pos: usize,
    rng: Rng,
    sigma: f64,
}

impl XlGen {
    pub fn new(id: ModeId, c: GenCfg) -> Self {
        XlGen {
            id,
            scene: scene(c.id, c.cfo_hz),
            pos: 0,
            rng: Rng::new(c.seed),
            sigma: c.sigma,
        }
    }
}

impl Generator for XlGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            *o = self.scene.get(self.pos).copied().unwrap_or_default();
            self.pos += 1;
            if self.pos >= self.scene.len() {
                self.pos = 0;
            }
        }
        self.rng.add_noise(out, 2.0 * self.sigma * self.sigma);
    }
}
