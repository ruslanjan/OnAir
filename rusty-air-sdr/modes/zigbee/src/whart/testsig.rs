// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The WirelessHART test signal: a looping schedule of DLPDUs, one per 10 ms slot, each on the channel the slot's ASN hops to,
//! as 2.4 GHz O-QPSK at its place in a wide capture, plus white noise at a stated SNR (in 2 MHz). Port of
//! core/src/whart/whart_gen.cpp. The C++ schedule hops over channels 11 - 25, most of which lie outside its own 20 Msps window
//! at 2440 MHz; here the schedule only uses the channels the receiver listens to at the given centre and rate.

use super::proto::*;
use crate::ieee154::mac::channel_mhz;
use crate::ieee154::oqpsk::{chips, oqpsk_at};
use crate::util::{Rng, noise_sigma};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

const CHIP_RATE: f64 = 2e6;

#[derive(Clone, Debug)]
pub struct WhartFrame {
    pub psdu: Vec<u8>,
    pub channel: i32,
    pub cfo_hz: f64,
}

#[derive(Clone, Debug)]
pub struct WhartGenConfig {
    pub rate: f64,
    pub center_hz: f64,
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    pub amp: f64,
    pub slot_sec: f64,
    pub tx_offset_sec: f64,
    pub lead_sec: f64,
    pub seed: u64,
    pub frames: Vec<WhartFrame>,
}

impl WhartGenConfig {
    pub fn new(rate: f64, center_hz: f64, frames: Vec<WhartFrame>) -> Self {
        WhartGenConfig {
            rate,
            center_hz,
            snr_db: 30.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            amp: 0.3,
            slot_sec: 0.010,
            tx_offset_sec: 0.00212,
            lead_sec: 0.0005,
            seed: 1,
            frames,
        }
    }
}

struct Item {
    chips: Vec<u8>,
    start: f64,
    off_hz: f64,
    dur: f64,
}

pub struct WhartGen {
    id: ModeId,
    rate: f64,
    clock: f64,
    amp: f32,
    items: Vec<Item>,
    cycle: f64,
    pos: i64,
    sigma: f64,
    rng: Rng,
}

impl WhartGen {
    pub fn new(id: ModeId, c: WhartGenConfig) -> Self {
        let clock = 1.0 + c.clock_ppm * 1e-6;
        let mut items = Vec::new();
        for (slot, f) in c.frames.iter().enumerate() {
            let ch = chips(&f.psdu, 8);
            let dur = (ch.len() as f64 + 2.0) / (CHIP_RATE * clock);
            items.push(Item {
                chips: ch,
                start: c.lead_sec.max(0.0) + slot as f64 * c.slot_sec + c.tx_offset_sec,
                off_hz: channel_mhz(f.channel) * 1e6 - c.center_hz + c.cfo_hz + f.cfo_hz,
                dur,
            });
        }
        let rate = if c.rate.is_finite() && c.rate > 0.0 {
            c.rate
        } else {
            1.0
        };
        WhartGen {
            id,
            rate,
            clock,
            amp: c.amp as f32,
            cycle: (c.frames.len().max(1) as f64 * c.slot_sec).max(1e-3),
            items,
            pos: 0,
            sigma: noise_sigma(c.amp * c.amp, c.snr_db, 2e6, rate),
            rng: Rng::new(c.seed),
        }
    }

    pub fn fill(&mut self, out: &mut [Complex32]) {
        out.fill(Complex32::new(0.0, 0.0));
        let n = out.len() as i64;
        let rate = self.rate;
        let t0 = self.pos as f64 / rate;
        let t1 = (self.pos + n) as f64 / rate;
        let cps = CHIP_RATE * self.clock;
        for it in &self.items {
            let k0 = ((t0 - it.start - it.dur) / self.cycle).floor().max(0.0) as i64;
            let k1 = ((t1 - it.start) / self.cycle).floor() as i64;
            for k in k0..=k1 {
                let ts = it.start + k as f64 * self.cycle;
                if ts + it.dur < t0 || ts >= t1 {
                    continue;
                }
                let s0 = self.pos.max((ts * rate).ceil() as i64);
                let s1 = (self.pos + n).min(((ts + it.dur) * rate).floor() as i64 + 1);
                for s in s0..s1 {
                    let t = s as f64 / rate - ts;
                    let v = oqpsk_at(&it.chips, t * cps - 1.0);
                    let ph = 2.0 * PI * it.off_hz * t;
                    out[(s - self.pos) as usize] +=
                        self.amp * v * Complex32::new(ph.cos() as f32, ph.sin() as f32);
                }
            }
        }
        self.pos += n;
        if self.sigma > 0.0 {
            for o in out.iter_mut() {
                *o += self.rng.noise(self.sigma);
            }
        }
    }
}

impl Generator for WhartGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.fill(out);
    }
}

/// The channel a hopping network uses in slot `asn` (test signal only): a fixed permutation of 11 - 25.
pub fn hop_channel(asn: u64, offset: u64) -> i32 {
    11 + ((asn.wrapping_mul(7).wrapping_add(offset)) % 15) as i32
}

/// The C++ test schedule within the channels `first` ..= `last` (two networks: advertisements, a join, keep-alives, an ACK,
/// process data with graph, source and proxy routes, a disconnect).
pub fn schedule(first: i32, last: i32) -> Vec<WhartFrame> {
    let (first, last) = if (11..=25).contains(&first) && first <= last {
        (first, last.min(25))
    } else {
        (11, 25)
    };
    let mut v = Vec::new();
    let mut asn: u64 = 1000;
    let eui_mgr = 0x001B_1E00_0000_0001u64;
    let eui_dev1 = 0x001B_1E00_A000_0002u64;
    let eui_dev2 = 0x0020_7B00_C000_0003u64;
    let pick = |asn: &mut u64| {
        let mut ch = hop_channel(*asn, 0);
        while ch < first || ch > last {
            *asn += 1;
            ch = hop_channel(*asn, 0);
        }
        ch
    };
    let add = |v: &mut Vec<WhartFrame>,
               asn: &mut u64,
               mut b: DlBuild,
               cfo: f64,
               advert: Option<(u8, u16)>| {
        let ch = pick(asn);
        if let Some((jc, map)) = advert {
            b.payload = build_advertise(*asn, jc, map);
        }
        b.seq = *asn as u8;
        v.push(WhartFrame {
            psdu: build(&b),
            channel: ch,
            cfo_hz: cfo,
        });
        *asn += 1;
    };
    let adv = |net: u16, src: u16| DlBuild {
        network_id: net,
        ptype: ADVERTISE,
        priority: COMMAND,
        dest_short: 0xFFFF,
        src_short: src,
        ..DlBuild::default()
    };
    add(
        &mut v,
        &mut asn,
        adv(0x1A62, 0xF980),
        15e3,
        Some((0x01, 0x7FFF)),
    );
    add(
        &mut v,
        &mut asn,
        adv(0x1A62, 0xF981),
        -20e3,
        Some((0x01, 0x7FFF)),
    );
    // a device joins: command-priority data under the join key, EUI-64 addressed to the manager
    let n = NpduBuild {
        ttl: 32,
        graph_id: 0x0101,
        dest_short: 0xF980,
        src_long: true,
        src_ext: eui_dev1,
        secured: vec![
            0x01, 0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xAA,
        ],
        ..NpduBuild::default()
    };
    let b = DlBuild {
        network_id: 0x1A62,
        ptype: DATA,
        priority: COMMAND,
        dest_short: 0xF980,
        src_long: true,
        src_ext: eui_dev1,
        payload: build_npdu(&n),
        ..DlBuild::default()
    };
    add(&mut v, &mut asn, b, 8e3, None);
    for k in 0..2u16 {
        let b = DlBuild {
            network_id: 0x1A62,
            ptype: KEEP_ALIVE,
            priority: NORMAL,
            dest_short: 0xF980,
            src_short: 0x0010 + k,
            ..DlBuild::default()
        };
        add(&mut v, &mut asn, b, if k == 1 { -30e3 } else { 25e3 }, None);
    }
    let b = DlBuild {
        network_id: 0x1A62,
        ptype: ACK,
        priority: COMMAND,
        dest_short: 0x0010,
        src_short: 0xF980,
        payload: vec![0x00, 0x12, 0x00],
        ..DlBuild::default()
    };
    add(&mut v, &mut asn, b, -12e3, None);
    let prio = [PROCESS_DATA, ALARM, NORMAL, PROCESS_DATA];
    for k in 0..4usize {
        let mut n = NpduBuild {
            ttl: 30 - k as u8,
            graph_id: 0x0200 + k as u16,
            asn_snippet: asn.wrapping_sub(3) as u16,
            dest_short: 0xF981,
            src_short: 0x0020 + (k % 2) as u16,
            ..NpduBuild::default()
        };
        if k == 2 {
            n.dest_short = 0x0020;
            n.src_short = 0xF980;
            n.route = Some(vec![0x0010, 0x0011]);
        }
        n.secured = (0..14 + 2 * k)
            .map(|i| (0x9D * i + 17 * k + 5) as u8)
            .collect();
        let b = DlBuild {
            network_id: 0x1A62,
            ptype: DATA,
            priority: prio[k],
            dest_short: if k == 2 { 0x0011 } else { 0x0010 },
            src_short: if k == 2 {
                0xF980
            } else {
                0x0012 + (k % 2) as u16
            },
            payload: build_npdu(&n),
            ..DlBuild::default()
        };
        add(
            &mut v,
            &mut asn,
            b,
            if k % 2 == 1 { -25e3 } else { 18e3 },
            None,
        );
    }
    let n = NpduBuild {
        ttl: 20,
        graph_id: 0x0105,
        dest_long: true,
        src_long: true,
        dest_ext: eui_mgr,
        src_ext: eui_dev2,
        proxy: Some(0x0013),
        secured: vec![0x01, 0x07, 0xDE, 0xAD, 0xBE, 0xEF, 0x10, 0x20],
        ..NpduBuild::default()
    };
    let b = DlBuild {
        network_id: 0x1A62,
        ptype: DATA,
        priority: COMMAND,
        dest_long: true,
        src_long: true,
        dest_ext: eui_mgr,
        src_ext: eui_dev2,
        payload: build_npdu(&n),
        ..DlBuild::default()
    };
    add(&mut v, &mut asn, b, 40e3, None);
    add(
        &mut v,
        &mut asn,
        adv(0x2B3C, 0xF980),
        -8e3,
        Some((0x00, 0x1FFF)),
    );
    let n = NpduBuild {
        ttl: 16,
        graph_id: 0x0300,
        dest_short: 0xF981,
        src_short: 0x0003,
        secured: (1..=9).collect(),
        ..NpduBuild::default()
    };
    let b = DlBuild {
        network_id: 0x2B3C,
        ptype: DATA,
        priority: PROCESS_DATA,
        dest_short: 0x0001,
        src_short: 0x0002,
        payload: build_npdu(&n),
        ..DlBuild::default()
    };
    add(&mut v, &mut asn, b, 5e3, None);
    let b = DlBuild {
        network_id: 0x1A62,
        ptype: DISCONNECT,
        priority: NORMAL,
        dest_short: 0xF980,
        src_short: 0x0011,
        ..DlBuild::default()
    };
    add(&mut v, &mut asn, b, -5e3, None);
    v
}
