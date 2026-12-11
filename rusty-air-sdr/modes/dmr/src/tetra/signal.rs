// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TETRA test signal (after core/src/tetra/tetra_gen.cpp and tetra_pdu.cpp, test scene 0): one base station carrier, the
//! continuous downlink with its synchronisation bursts (SYNC on the BSCH, SYSINFO on the BNCH) in frame 18, the access
//! assignment in every slot, D-NWRK-BROADCAST (neighbour cells and network time) in frame 1, air-interface encrypted
//! signalling in frames 5 and 11, null PDUs elsewhere, and random bits as the traffic of timeslot 3.

use super::phy::{
    BSCH, Modulator, RATE, SCH_F, SCH_HD, encode_aach, encode_channel, normal_burst,
    scrambler_init, sync_burst,
};
use crate::common::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

pub const MCC: u64 = 901;
pub const MNC: u64 = 16;
pub const CC: u64 = 5;
pub const LA: u64 = 1001;
pub const CARRIER: u64 = 3696;
pub const TRAFFIC_TS: usize = 3;
/// Network time sent: 2026-10-12 09:30:00 UTC, local +03:00.
pub const TIME_TEXT: &str = "2026-10-12 09:30:00 UTC, local +03:00";

struct W(Vec<u8>);
impl W {
    fn put(&mut self, v: u64, n: usize) {
        for i in (0..n).rev() {
            self.0.push(((v >> i) & 1) as u8);
        }
    }
}

fn net_time(doy: u64, hh: u64, mm: u64, ss: u64, year: u64, offs15: u64) -> u64 {
    let utc2 = (doy * 86400 + hh * 3600 + mm * 60 + ss) / 2;
    (utc2 << 24) | (offs15 << 17) | ((year - 2000) << 11) | 0x7FF
}

fn encode_sync(tn: usize, fn_: usize, mn: usize) -> Vec<u8> {
    let mut w = W(Vec::new());
    w.put(2, 4); // system code
    w.put(CC, 6);
    w.put((tn - 1) as u64, 2);
    w.put(fn_ as u64, 5);
    w.put(mn as u64, 6);
    w.put(0, 2);
    w.put(0, 3);
    w.put(0, 1);
    w.put(0, 1);
    w.put(0, 1);
    w.put(MCC, 10);
    w.put(MNC, 14);
    w.put(3, 2); // neighbour cell broadcast
    w.put(1, 2); // cell load
    w.put(1, 1); // late entry
    w.0
}

fn encode_sysinfo() -> Vec<u8> {
    let mut w = W(Vec::new());
    w.put(2, 2);
    w.put(0, 2);
    w.put(CARRIER, 12);
    w.put(3, 4); // band
    w.put(3, 2); // offset -6.25 kHz... (3: +12.5 kHz)
    w.put(0, 3);
    w.put(0, 1);
    w.put(0, 2);
    w.put(4, 3);
    w.put(3, 4);
    w.put(7, 4);
    w.put(6, 4);
    w.put(0, 1);
    w.put(1234, 16);
    w.put(3, 2);
    w.put(0xA0 << 12, 20); // extended services: authentication, security class 3
    w.put(LA, 14);
    w.put(0xFFFF, 16);
    w.put((1 << 11) | (1 << 6) | (1 << 5) | (1 << 2) | (1 << 1), 12);
    w.0
}

fn mac_null(type1: usize) -> Vec<u8> {
    let mut w = W(Vec::new());
    w.put(0, 2);
    w.put(0, 1);
    w.put(0, 1);
    w.put(0, 2);
    w.put(0, 1);
    w.put(2, 6);
    w.put(0, 3);
    w.0.resize(type1, 0);
    w.0
}

fn mac_broadcast_resource(mle: &[u8], type1: usize, enc: u64, rng: Option<&mut Rng>) -> Vec<u8> {
    let hdr = 2 + 1 + 1 + 2 + 1 + 6 + 3 + 24 + 3;
    let mut used = hdr + 4 + mle.len();
    let fill = !used.is_multiple_of(8);
    if fill {
        used += 1;
    }
    let mut li = used.div_ceil(8);
    if li * 8 > type1 {
        li = type1 / 8;
    }
    let mut h = W(Vec::new());
    h.put(0, 2);
    h.put(u64::from(fill), 1);
    h.put(0, 1);
    h.put(enc, 2);
    h.put(0, 1);
    h.put(li as u64, 6);
    h.put(1, 3);
    h.put(0xFF_FFFF, 24);
    h.put(0, 3);
    let mut sdu = W(Vec::new());
    sdu.put(2, 4);
    sdu.0.extend_from_slice(mle);
    if let Some(r) = rng {
        for v in sdu.0.iter_mut() {
            *v = r.bit();
        }
    }
    let mut out = h.0;
    out.extend(sdu.0);
    if fill {
        out.push(1);
    }
    out.resize(li * 8, 0);
    if out.len() + 16 <= type1 {
        out.extend(mac_null(16));
    }
    out.resize(type1, 0);
    out
}

fn mle_nwrk() -> Vec<u8> {
    let mut w = W(Vec::new());
    w.put(5, 3);
    w.put(2, 3);
    w.put(0x5A5A, 16);
    w.put(1, 2);
    w.put(1, 1);
    w.put(1, 1);
    w.put(net_time(284, 9, 30, 0, 2026, 12), 48);
    w.put(1, 1);
    // cell id, carrier, location area, synchronised, load
    let nbrs: [(u64, u64, u64, u64, u64); 2] = [(1, 3704, 1002, 1, 1), (2, 3710, 1003, 0, 2)];
    w.put(nbrs.len() as u64, 3);
    for (id, carrier, la, synced, load) in nbrs {
        w.put(id, 5);
        w.put(0, 2);
        w.put(synced, 1);
        w.put(load, 2);
        w.put(carrier, 12);
        w.put(1, 1);
        w.put(1, 1);
        w.put(3, 4);
        w.put(0, 2);
        w.put(0, 3);
        w.put(0, 1);
        w.put(0, 1);
        w.put(0, 1);
        w.put(1, 1);
        w.put(la, 14);
        w.put(0, 1);
        w.put(0, 1);
        w.put(0, 1);
        w.put(0, 1);
        w.put(0, 1);
        w.put(0, 1);
    }
    w.put(0, 1);
    w.0
}

/// The 510 bits of absolute slot `abs` of the cell.
pub fn cell_slot(abs: u32, rng: &mut Rng) -> Vec<u8> {
    let abs = abs % (60 * 72);
    let tn = (abs % 4) as usize + 1;
    let fn_ = ((abs / 4) % 18) as usize + 1;
    let mn = (abs / 72) as usize + 1;
    let scr = scrambler_init(MCC as i32, MNC as i32, CC as i32);
    let (mut hdr, mut f1, f2) = (0u16, 1u16, 1u16);
    if fn_ != 18 && tn != 1 {
        hdr = 1;
        f1 = if tn == TRAFFIC_TS { 5 } else { 0 };
    }
    let bb = encode_aach((hdr << 12) | (f1 << 6) | f2, scr);
    if fn_ == 18 {
        let si = encode_channel(&encode_sysinfo(), SCH_HD, scr);
        let nul = encode_channel(&mac_null(124), SCH_HD, scr);
        if tn == 4 - ((mn + 1) % 4) {
            let s = encode_channel(&encode_sync(tn, fn_, mn), BSCH, scrambler_init(0, 0, 0));
            return sync_burst(&s, &bb, &si);
        }
        if tn == 4 - ((mn + 3) % 4) {
            return normal_burst(&nul, &bb, &si, true);
        }
        return normal_burst(&nul, &bb, &nul, true);
    }
    if tn == TRAFFIC_TS {
        let a: Vec<u8> = (0..216).map(|_| rng.bit()).collect();
        let b: Vec<u8> = (0..216).map(|_| rng.bit()).collect();
        return normal_burst(&a, &bb, &b, false);
    }
    let t1 = if tn == 1 && fn_ == 1 {
        mac_broadcast_resource(&mle_nwrk(), 268, 0, None)
    } else if tn == 1 && (fn_ == 5 || fn_ == 11) {
        mac_broadcast_resource(&[0u8; 120], 268, 1, Some(rng))
    } else {
        mac_null(268)
    };
    let c = encode_channel(&t1, SCH_F, scr);
    normal_burst(&c[..216], &bb, &c[216..], false)
}

/// Options of the generator.
#[derive(Clone, Debug)]
pub struct GenOptions {
    pub amp: f32,
    pub offset_hz: f64,
    pub ppm: f64,
    pub seed: u64,
}

impl Default for GenOptions {
    fn default() -> Self {
        GenOptions {
            amp: 0.5,
            offset_hz: 0.0,
            ppm: 0.0,
            seed: 11,
        }
    }
}

pub struct TetraGen {
    opt: GenOptions,
    modu: Modulator,
    rng: Rng,
    abs: u32,
    buf: Vec<Complex32>,
    pos: f64,
    ph: f64,
}

impl TetraGen {
    pub fn new(opt: GenOptions) -> TetraGen {
        let rng = Rng::new(opt.seed);
        TetraGen {
            opt,
            modu: Modulator::new(),
            rng,
            abs: 4 * 18 * 7 + 4 * 3 + 1,
            buf: Vec::new(),
            pos: 0.0,
            ph: 0.0,
        }
    }
}

impl Generator for TetraGen {
    fn mode(&self) -> ModeId {
        super::ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let step = 1.0 + self.opt.ppm * 1e-6;
        let w = 2.0 * PI * self.opt.offset_hz / RATE;
        for o in out.iter_mut() {
            while self.pos as usize + 2 >= self.buf.len() {
                let drop = (self.pos as usize).min(self.buf.len());
                self.buf.drain(..drop);
                self.pos -= drop as f64;
                for _ in 0..8 {
                    let b = cell_slot(self.abs, &mut self.rng);
                    self.modu.push(&b, &mut self.buf);
                    self.abs = (self.abs + 1) % (60 * 72);
                }
            }
            let k = self.pos as usize;
            let f = (self.pos - k as f64) as f32;
            let v = self.buf[k] * (1.0 - f) + self.buf[k + 1] * f;
            *o = v * self.opt.amp * Complex32::new(self.ph.cos() as f32, self.ph.sin() as f32);
            self.ph = (self.ph + w) % (2.0 * PI);
            self.pos += step;
        }
    }
}
