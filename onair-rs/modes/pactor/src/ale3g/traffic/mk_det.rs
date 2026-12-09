// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Default for Pending {
    fn default() -> Self {
        Pending {
            id: -1,
            t: 0.0,
            noise: 1.0,
            snr: 0.0,
            hh: Cf::default(),
            stage: 0,
            ft: 0,
            packets: 0,
            good: 0,
            soft: Vec::new(),
            fail_soft: Default::default(),
            h_track: Cf::default(),
            h_known_prev: Cf::default(),
            nf: 1,
            f_off: [0.0; 3],
            f_h: [Cf::default(); 3],
        }
    }
}

#[derive(Default)]
pub(super) struct Reasm {
    pub(super) total: usize,
    pub(super) last_bytes: Option<usize>,
    pub(super) parts: BTreeMap<usize, Vec<u8>>,
}

/// Most packets a datagram may have (bounded memory against a corrupt sequence number with a good CRC).
pub(super) const REASM_MAX: usize = 4096;

pub struct TrafficRx {
    pub(super) y: Vec<Cf>,
    pub(super) y0: i64,
    pub(super) ny: i64,
    pub(super) scan: i64,
    pub(super) det: [Det; 3],
    pub(super) pend: Pending,
    pub(super) cfo: f64,
    pub(super) ph_ref: f64,
    pub(super) ph_pos: f64,
    pub bursts: u64,
    pub good: u64,
    pub(super) bw3_failed: [Vec<f32>; 4],
    pub(super) reasm: [Reasm; 2],
    pub out: Vec<Pdu>,
}

impl Default for TrafficRx {
    fn default() -> Self {
        Self::new()
    }
}

pub(super) fn mk_det(id: i32, seq: &'static [u8], len: usize, full: usize) -> Det {
    let rh = (0..HYP)
        .map(|h| {
            let f = -80.0 + 40.0 * h as f64;
            (0..len)
                .map(|k| {
                    let a = -2.0 * PI * f * k as f64 / BAUD;
                    psk8(seq[k]).conj() * Cf::new(a.cos() as f32, a.sin() as f32)
                })
                .collect()
        })
        .collect();
    Det {
        id,
        seq,
        len,
        full,
        rh,
        cand_m: 0.0,
        cand_t: -1,
        cand_c: Cf::default(),
        cand_h: 2,
    }
}
