// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SCADA radio telemetry, the physical layer (port of `core/src/x40/x40_scada.cpp`). Receive only.
//!
//! Two FM discriminators at 96 kHz: a narrow channel (±8 kHz) for the 1200 baud audio FSK and the 4800 bit/s modes, a
//! wide one (±16 kHz) for 9600 and 19200 bit/s. Seven demodulator chains run side by side:
//!   audio FSK 1200 baud: the discriminator audio at 24 kHz is mixed down by 1700 Hz (the centre of Bell 202 and V.23)
//!     and put through a second discriminator; the steady tone frequencies name Bell 202 or V.23;
//!   direct 2-FSK at 4800, 9600 and 19200 bit/s and 4-FSK at 4800, 9600 and 19200 bit/s, straight from the discriminator.
//! Each chain: a boxcar of 3/4 of a symbol, a clock loop pulled towards the level crossings, a decision-directed centre
//! and deviation with an eye-quality lock; 4-FSK takes its levels from the eye's envelope until it locks. The bits go to
//! async framers (8N1, 8E1, 8O1, both polarities) and HDLC framers (NRZ both polarities, NRZI). A burst of bytes is cut at
//! an idle gap of about 3 character times, when the chain loses lock, or at 1024 bytes, and searched for Modbus RTU and
//! DNP3 frames (`scada_proto.rs`). Which chain and framer gave the valid frames names the link; the chain's levels give
//! the deviation. A burst the chain locked on that held no frame is kept as raw bits ("not recognised").

use crate::common::*;
use crate::scada_proto::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("scada");
pub const RATE: f64 = 96_000.0;

const WORK: f64 = 96_000.0;
const AUDIO: f64 = 24_000.0;
const AFSK_CENTRE: f64 = 1700.0;
const NARROW_HZ: f64 = 8000.0;
const WIDE_HZ: f64 = 16_000.0;
/// Idle mark bits that end a burst (Modbus RTU: 3.5 characters between frames, at most 1.5 inside one).
const GAP_BITS: i32 = 28;
const MAX_BURST: usize = 1024;
const DUP_SEC: f64 = 0.6;
/// A row is reported this long after its frame, so a stricter framing of the same frame can still name the link.
const HOLD_SEC: f64 = 1.0;
const TICK: u64 = 1024;

/// A frame a chain hands to the decoder: (frame, rank, from a valid framing).
struct Out {
    f: Frame,
    rank: i32,
    valid: bool,
}

#[derive(Clone)]
struct Cand {
    t0: f64,
    t1: f64,
    evm: f64,
    link: String,
    bits: Vec<u8>,
    nbits: usize,
}

struct Chain {
    /// 0 audio FSK, 1 2-FSK, 2 4-FSK.
    kind: i32,
    wide: bool,
    rate: f64,
    sym: f64,
    bit_rate: f64,
    nom_h: f64,
    h_min: f64,
    h_max: f64,
    l: usize,
    bx: Vec<f32>,
    bpos: usize,
    bsum: f64,
    ph: f64,
    step: f64,
    prev_side: bool,
    c: f64,
    h: f64,
    evm: f64,
    win: [f32; 24],
    win_n: usize,
    win_pos: usize,
    cross_ph: f64,
    cross_pending: bool,
    good_c: f64,
    good_h: f64,
    good_evm: f64,
    locked: bool,
    n_sym: u64,
    n_samp: u64,
    locked_syms: u64,
    last_sym: i32,
    steady_hi: f64,
    steady_lo: f64,
    have_hi: bool,
    have_lo: bool,
    uart: Vec<Uart>,
    hdlc: Vec<Hdlc>,
    lock_start: f64,
    evm_sum: f64,
    evm_n: u32,
    bit_log: Vec<u8>,
    out: Vec<Out>,
    cands: Vec<Cand>,
}

/// The audio modem's FM deviation and carrier offset: the samples of clean symbols only. The discriminator runs about a
/// symbol ahead of the tone decisions: a symbol's sums count only when it and the three after it were clean.
#[derive(Default)]
struct AfMeter {
    dc: f64,
    pow: f64,
    sum_v: f64,
    sum_y2: f64,
    n: u32,
    q: [(f64, f64, u32, bool); 4],
    qn: u64,
}

impl AfMeter {
    fn symbol(&mut self, clean: bool) {
        self.q[(self.qn % 4) as usize] = (self.sum_v, self.sum_y2, self.n, clean);
        self.qn += 1;
        if self.qn >= 4 {
            let all = self.q.iter().all(|x| x.3);
            let o = self.q[(self.qn % 4) as usize];
            if all && o.2 > 0 {
                self.dc += 0.02 * (o.0 / o.2 as f64 - self.dc);
                self.pow += 0.02 * (o.1 / o.2 as f64 - self.pow);
            }
        }
        self.sum_v = 0.0;
        self.sum_y2 = 0.0;
        self.n = 0;
    }
}

struct Recent {
    bytes: Vec<u8>,
    t: f64,
    id: u64,
    rank: i32,
}

pub struct Scada {
    dec: Option<Decimator>,
    narrow: Disc,
    wide: Disc,
    audio_dec: Decimator,
    lp_r: [Biquad; 2],
    lp_i: [Biquad; 2],
    nco: C32,
    rot: C32,
    prev_a: C32,
    dc_x: f64,
    dc_y: f64,
    af: AfMeter,
    chains: Vec<Chain>,
    recent: VecDeque<Recent>,
    cands: VecDeque<Cand>,
    last_accept: f64,
    last_link: String,
    phy: String,
    tr: Tracker,
    hold: VecDeque<(u64, f64)>,
    n_work: u64,
}

impl Decoder for Scada {
    fn configure(&mut self, fs: f64) -> bool {
        if !(fs >= WORK) {
            return false;
        }
        let d = (fs / WORK).round() as usize;
        if ((d as f64) * WORK - fs).abs() > 1e-6 * fs {
            return false;
        }
        self.dec = if d == 1 {
            None
        } else {
            let mut x = Decimator::default();
            if !x.configure(fs, d, 40_000.0) {
                return false;
            }
            Some(x)
        };
        if !self.audio_dec.configure(WORK, 4, 3500.0) {
            return false;
        }
        self.reset();
        true
    }
    fn reset(&mut self) {
        if let Some(d) = self.dec.as_mut() {
            d.reset();
        }
        self.narrow.reset();
        self.wide.reset();
        self.audio_dec.reset();
        for b in self.lp_r.iter_mut().chain(self.lp_i.iter_mut()) {
            b.clear();
        }
        self.nco = C32::new(1.0, 0.0);
        self.prev_a = C32::default();
        self.dc_x = 0.0;
        self.dc_y = 0.0;
        self.af = AfMeter::default();
        for c in self.chains.iter_mut() {
            c.reset();
        }
        self.recent.clear();
        self.cands.clear();
        self.last_accept = -1e9;
        self.hold.clear();
        self.tr.clear();
        self.phy.clear();
        self.last_link.clear();
        self.n_work = 0;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let a = match self.dec.as_mut() {
                None => Some(s),
                Some(d) => d.push(s),
            };
            if let Some(a) = a {
                self.work(a, out);
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        let c = self.tr.counts;
        let n_dev = self.tr.device_count();
        let best = self
            .chains
            .iter()
            .filter(|c| c.locked)
            .min_by(|a, b| a.evm.total_cmp(&b.evm));
        let total = c.modbus + c.dnp3 + c.unknown;
        t.headline = if total > 0 {
            format!(
                "{}: {total} messages ({} Modbus RTU, {} DNP3, {} not recognised), {n_dev} devices",
                if self.last_link.is_empty() {
                    "SCADA telemetry"
                } else {
                    &self.last_link
                },
                c.modbus,
                c.dnp3,
                c.unknown
            )
        } else if let Some(b) = best {
            format!("signal on {}, no frame yet", b.name())
        } else {
            "listening for Bell 202 / V.23 audio FSK at 1200 baud and 2-FSK / 4-FSK at 4800, 9600 and 19200 bit/s".into()
        };
        t.fact(
            "link",
            if self.phy.is_empty() {
                "nothing decoded yet".into()
            } else {
                self.phy.clone()
            },
        );
        if let Some(b) = best {
            t.fact(
                "locked now",
                format!("{}, eye error {:.2}", b.name(), b.evm),
            );
        }
        t.fact(
            "frames",
            format!(
                "{} Modbus RTU, {} DNP3, {} not recognised, {} CRC failed, {} pairs, {} DNP3 authentication (not decoded)",
                c.modbus, c.dnp3, c.unknown, c.crc_bad, c.paired, c.encrypted
            ),
        );
        t.fact("devices", n_dev.to_string());
        for d in self.tr.devices().iter().take(16) {
            let p = if d.proto == Proto::Modbus {
                "Modbus"
            } else {
                "DNP3"
            };
            let name = if d.addr < 0 {
                format!("{p} master")
            } else {
                format!("{p} {}", d.addr)
            };
            let mut s = format!(
                "{}; {} polls, {} replies, {} exceptions, {} CRC failed, {} unanswered, {} unsolicited",
                d.role, d.polls, d.replies, d.exceptions, d.crc_bad, d.unanswered, d.unsolicited
            );
            if d.rtt_n > 0 {
                s += &format!(", mean response {:.0} ms", d.rtt_sum_ms / d.rtt_n as f64);
            }
            if !d.last_iin.is_empty() {
                s += &format!(", IIN {}", d.last_iin);
            }
            let pts: Vec<String> = d
                .points
                .iter()
                .take(24)
                .map(|((tb, i), v)| format!("{} = {}", point_label(d.proto, *tb, *i), v.value))
                .collect();
            if !pts.is_empty() {
                s += &format!(
                    "; {}{}",
                    pts.join("; "),
                    if d.points.len() > 24 { "; ..." } else { "" }
                );
            }
            t.fact(&name, s);
        }
        t.fact(
            "note",
            "receive only; not verified on a live signal (simulated signals only)",
        );
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(ID, Kind::Decoder, RATE, Box::new(Scada::new())))
}

mod chain;
mod framing;
mod generator;
mod phy;
mod work;
pub use generator::*;
use phy::*;

#[cfg(test)]
mod tests;
