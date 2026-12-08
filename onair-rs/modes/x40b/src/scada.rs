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
use onair_core::{Generator, ModeId, Receiver};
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

/// Second-order low pass (RBJ cookbook), double precision, real signals.
#[derive(Clone, Copy, Default)]
struct Biquad {
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
    z1: f64,
    z2: f64,
}

impl Biquad {
    fn lowpass(fc: f64, fs: f64, q: f64) -> Self {
        let w = 2.0 * PI * fc / fs;
        let (al, c) = (w.sin() / (2.0 * q), w.cos());
        let a0 = 1.0 + al;
        Biquad {
            b0: (1.0 - c) / 2.0 / a0,
            b1: (1.0 - c) / a0,
            b2: (1.0 - c) / 2.0 / a0,
            a1: -2.0 * c / a0,
            a2: (1.0 - al) / a0,
            z1: 0.0,
            z2: 0.0,
        }
    }
    fn clear(&mut self) {
        self.z1 = 0.0;
        self.z2 = 0.0;
    }
    fn run(&mut self, x: f64) -> f64 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }
}

/// Channel filter (two cascaded sections) and FM discriminator; the output is the instantaneous frequency in Hz.
#[derive(Clone, Default)]
struct Disc {
    r: [Biquad; 2],
    i: [Biquad; 2],
    prev: C32,
    k: f64,
}

impl Disc {
    fn new(chan: f64, rate: f64) -> Self {
        let mk = |q| Biquad::lowpass(chan, rate, q);
        Disc {
            r: [mk(0.5412), mk(1.3066)],
            i: [mk(0.5412), mk(1.3066)],
            prev: C32::default(),
            k: rate / (2.0 * PI),
        }
    }
    fn reset(&mut self) {
        for b in self.r.iter_mut().chain(self.i.iter_mut()) {
            b.clear();
        }
        self.prev = C32::default();
    }
    fn push(&mut self, v: C32) -> f32 {
        let re = self.r[0].run(v.re as f64);
        let re = self.r[1].run(re);
        let im = self.i[0].run(v.im as f64);
        let im = self.i[1].run(im);
        let y = C32::new(re as f32, im as f32);
        let f = ((y * self.prev.conj()).arg() as f64 * self.k) as f32;
        self.prev = y;
        f
    }
}

#[derive(Clone, Copy, Default)]
struct ByteRec {
    b: u8,
    err: bool,
    locked: bool,
    /// The end of its stop bit.
    t: f64,
    /// Idle bits before its start bit.
    gap: i32,
    locked_syms: u64,
}

#[derive(Clone, Default)]
struct Uart {
    /// 0 none, 1 even, 2 odd.
    parity: i32,
    inv: bool,
    state: i32,
    nbit: i32,
    idle: i32,
    ones: i32,
    gap: i32,
    data: u16,
    buf: Vec<ByteRec>,
}

impl Uart {
    fn reset(&mut self) {
        self.state = 0;
        self.nbit = 0;
        self.idle = 0;
        self.ones = 0;
        self.data = 0;
        self.buf.clear();
    }
}

#[derive(Clone, Default)]
struct Hdlc {
    nrzi: bool,
    inv: bool,
    prev: i32,
    ones: i32,
    nb: i32,
    sr: u8,
    cur: u8,
    inside: bool,
    fr: Vec<u8>,
}

impl Hdlc {
    fn reset(&mut self) {
        self.prev = 0;
        self.ones = 0;
        self.nb = 0;
        self.sr = 0;
        self.cur = 0;
        self.inside = false;
        self.fr.clear();
    }
}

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

impl Chain {
    fn new(
        kind: i32,
        wide: bool,
        rate: f64,
        sym: f64,
        bps: f64,
        nom_h: f64,
        h_min: f64,
        h_max: f64,
    ) -> Self {
        let mut uart = Vec::new();
        // parity framers first: they win a tie
        for par in [1, 2, 0] {
            for inv in 0..if kind == 0 { 1 } else { 2 } {
                uart.push(Uart {
                    parity: par,
                    inv: inv == 1,
                    ..Default::default()
                });
            }
        }
        let mut hdlc = Vec::new();
        for inv in 0..if kind == 0 { 1 } else { 2 } {
            hdlc.push(Hdlc {
                inv: inv == 1,
                ..Default::default()
            });
        }
        hdlc.push(Hdlc {
            nrzi: true,
            ..Default::default()
        });
        // 4-FSK: a shorter boxcar, less ISI between its four levels
        let l = (((if kind == 2 { 0.5 } else { 0.75 }) * rate / sym).round() as usize).max(1);
        let mut ch = Chain {
            kind,
            wide,
            rate,
            sym,
            bit_rate: sym * bps,
            nom_h,
            h_min,
            h_max,
            l,
            bx: vec![0.0; l],
            bpos: 0,
            bsum: 0.0,
            ph: -0.5,
            step: sym / rate,
            prev_side: false,
            c: 0.0,
            h: nom_h,
            evm: 1.0,
            win: [0.0; 24],
            win_n: 0,
            win_pos: 0,
            cross_ph: 0.0,
            cross_pending: false,
            good_c: 0.0,
            good_h: nom_h,
            good_evm: 1.0,
            locked: false,
            n_sym: 0,
            n_samp: 0,
            locked_syms: 0,
            last_sym: 0,
            steady_hi: 0.0,
            steady_lo: 0.0,
            have_hi: false,
            have_lo: false,
            uart,
            hdlc,
            lock_start: 0.0,
            evm_sum: 0.0,
            evm_n: 0,
            bit_log: Vec::new(),
            out: Vec::new(),
            cands: Vec::new(),
        };
        ch.reset();
        ch
    }

    fn reset(&mut self) {
        self.bx = vec![0.0; self.l];
        self.bpos = 0;
        self.bsum = 0.0;
        self.ph = -0.5;
        self.prev_side = false;
        self.c = 0.0;
        self.h = self.nom_h;
        self.evm = 1.0;
        self.win_n = 0;
        self.win_pos = 0;
        self.cross_pending = false;
        self.good_c = 0.0;
        self.good_h = self.nom_h;
        self.good_evm = 1.0;
        self.locked = false;
        self.n_sym = 0;
        self.n_samp = 0;
        self.last_sym = 0;
        self.have_hi = false;
        self.have_lo = false;
        self.steady_hi = 0.0;
        self.steady_lo = 0.0;
        for u in self.uart.iter_mut() {
            u.reset();
        }
        for h in self.hdlc.iter_mut() {
            h.reset();
        }
        self.bit_log.clear();
        self.evm_sum = 0.0;
        self.evm_n = 0;
        self.out.clear();
        self.cands.clear();
    }

    fn t(&self) -> f64 {
        self.n_samp as f64 / self.rate
    }

    fn name(&self) -> String {
        match self.kind {
            0 => {
                if self.have_hi && self.have_lo {
                    let (mark, space) =
                        (AFSK_CENTRE + self.steady_lo, AFSK_CENTRE + self.steady_hi);
                    let bell = (mark - 1200.0).abs() + (space - 2200.0).abs()
                        <= (mark - 1300.0).abs() + (space - 2100.0).abs();
                    if bell {
                        "Bell 202 AFSK 1200 Bd"
                    } else {
                        "V.23 AFSK 1200 Bd"
                    }
                    .into()
                } else {
                    "AFSK 1200 Bd (Bell 202 or V.23)".into()
                }
            }
            1 => format!("2-FSK {:.0} bit/s", self.bit_rate),
            _ => format!(
                "4-FSK {:.0} bit/s ({:.0} symbols/s)",
                self.bit_rate, self.sym
            ),
        }
    }

    fn push(&mut self, v: f32, af: &mut AfMeter) {
        let v = if v.is_finite() { v } else { 0.0 };
        self.bsum += v as f64 - self.bx[self.bpos] as f64;
        self.bx[self.bpos] = v;
        self.bpos += 1;
        if self.bpos == self.bx.len() {
            self.bpos = 0;
        }
        self.n_samp += 1;
        if self.n_samp & 0xFFFFF == 0 {
            self.bsum = self.bx.iter().map(|&b| b as f64).sum();
        }
        let y = self.bsum / self.l as f64;
        let side = y > self.c;
        if side != self.prev_side {
            if self.kind == 2 {
                self.cross_ph = self.ph;
                self.cross_pending = true;
            } else {
                self.ph *= if self.locked { 0.85 } else { 0.6 };
            }
        }
        self.prev_side = side;
        self.ph += self.step;
        if self.ph >= 0.5 {
            self.ph -= 1.0;
            self.symbol(y, af);
        }
    }

    fn symbol(&mut self, y: f64, af: &mut AfMeter) {
        let wl = if self.kind == 2 { 24 } else { 16 };
        self.win[self.win_pos] = y as f32;
        self.win_pos = (self.win_pos + 1) % wl;
        self.win_n = (self.win_n + 1).min(wl);
        if self.kind != 0 && !self.locked && self.win_n == wl {
            let w = &self.win[..wl];
            let hi = w.iter().copied().fold(f32::MIN, f32::max) as f64;
            let lo = w.iter().copied().fold(f32::MAX, f32::min) as f64;
            self.c = 0.5 * (hi + lo);
            self.h = (0.5 * (hi - lo)).clamp(self.h_min, self.h_max);
        }
        let u = (y - self.c) / self.h;
        let (s, ideal) = if self.kind == 2 {
            let s = if u > 2.0 / 3.0 {
                3
            } else if u > 0.0 {
                1
            } else if u > -2.0 / 3.0 {
                -1
            } else {
                -3
            };
            (s, s as f64 / 3.0)
        } else {
            let s = if u > 0.0 { 1 } else { -1 };
            (s, s as f64)
        };
        let e = y - (self.c + self.h * ideal);
        self.h = (self.h + 0.03 * e * ideal).clamp(self.h_min, self.h_max);
        self.c += 0.01 * e;
        if self.kind == 0 {
            // the audio tones' centre never moves far from 1700 Hz
            self.c = self.c.clamp(-250.0, 250.0);
        }
        let half = if self.kind == 2 { self.h / 3.0 } else { self.h };
        let en = (e.abs() / half).min(2.0);
        self.evm += (en - self.evm) / 24.0;
        self.n_sym += 1;
        let top = if self.kind == 2 { 3 } else { 1 };
        // this symbol and the eye are clean: the measurements take it
        let clean = self.locked && self.evm < 0.3 && en < 0.25;
        if self.kind == 2 && self.cross_pending {
            // 4-FSK: only a crossing between opposite symbols sits at the symbol boundary
            if s == -self.last_sym {
                self.ph -= (1.0 - if self.locked { 0.85 } else { 0.6 }) * self.cross_ph;
            }
            self.cross_pending = false;
        }
        if clean {
            self.good_c = self.c;
            self.good_h = self.h;
            self.good_evm = self.evm;
        }
        if self.kind == 0 {
            af.symbol(clean);
        }
        if clean && s == self.last_sym && s == top {
            self.steady_hi = if self.have_hi {
                self.steady_hi + 0.1 * (y - self.steady_hi)
            } else {
                y
            };
            self.have_hi = true;
        }
        if clean && s == self.last_sym && s == -top {
            self.steady_lo = if self.have_lo {
                self.steady_lo + 0.1 * (y - self.steady_lo)
            } else {
                y
            };
            self.have_lo = true;
        }
        self.last_sym = s;
        let t = self.t();
        if !self.locked && self.n_sym > 32 && self.evm < 0.3 {
            // noise alone sits near 0.5 against the extremes of its own window
            self.locked = true;
            self.lock_start = t;
            self.bit_log.clear();
            self.evm_sum = 0.0;
            self.evm_n = 0;
        } else if self.locked && self.evm > 0.5 {
            self.locked = false;
            self.unlocked(t);
        }
        if self.locked {
            self.evm_sum += self.evm;
            self.evm_n += 1;
            self.locked_syms += 1;
        }
        // the bits: higher frequency = 1 for direct FSK; mark (the lower tone) = 1 for audio FSK; 4-FSK dibits +3 01,
        // +1 00, -1 10, -3 11
        let dib = |q: i32| [(q < 0) as u8, (q == 3 || q == -3) as u8];
        let (nb, ib, nbits) = match self.kind {
            2 => (dib(s), dib(-s), 2),
            1 => ([(s > 0) as u8, 0], [(s <= 0) as u8, 0], 1),
            _ => ([(s < 0) as u8, 0], [(s >= 0) as u8, 0], 1),
        };
        for k in 0..nbits {
            if self.locked && self.bit_log.len() < 8192 {
                self.bit_log.push(nb[k]);
            }
            for i in 0..self.uart.len() {
                let b = if self.uart[i].inv { ib[k] } else { nb[k] };
                self.uart_bit(i, b as i32, t);
            }
            for i in 0..self.hdlc.len() {
                let b = if self.hdlc[i].inv { ib[k] } else { nb[k] };
                self.hdlc_bit(i, b as i32, t);
            }
        }
        if self.locked && self.bit_log.len() >= 8192 {
            self.candidate(t);
            self.bit_log.clear();
            self.lock_start = t;
            self.evm_sum = 0.0;
            self.evm_n = 0;
        }
    }

    fn unlocked(&mut self, t: f64) {
        for i in 0..self.uart.len() {
            if !self.uart[i].buf.is_empty() {
                self.flush_uart(i);
            }
        }
        self.candidate(t);
        self.bit_log.clear();
    }

    fn candidate(&mut self, t: f64) {
        let n = self.bit_log.len();
        if n < 64 * if self.kind == 2 { 2 } else { 1 } {
            return;
        }
        let changes = self.bit_log.windows(2).filter(|w| w[0] != w[1]).count();
        if changes < 16.max(n / 16) {
            // an idle carrier, not a burst of data
            return;
        }
        let evm = if self.evm_n > 0 {
            self.evm_sum / self.evm_n as f64
        } else {
            1.0
        };
        if evm > 0.35 {
            return;
        }
        let bits = self
            .bit_log
            .chunks_exact(8)
            .map(|c| c.iter().fold(0u8, |a, &b| (a << 1) | b))
            .collect();
        if self.cands.len() < 64 {
            self.cands.push(Cand {
                t0: self.lock_start,
                t1: t,
                evm,
                link: self.name(),
                bits,
                nbits: n,
            });
        }
    }

    fn uart_bit(&mut self, i: usize, b: i32, t: f64) {
        let (locked, ls) = (self.locked, self.locked_syms);
        let u = &mut self.uart[i];
        match u.state {
            0 => {
                if b != 0 {
                    u.state = 1;
                    u.idle = 1;
                }
            }
            1 => {
                if b != 0 {
                    u.idle += 1;
                    if u.idle == GAP_BITS && !u.buf.is_empty() {
                        self.flush_uart(i);
                    }
                } else {
                    u.state = 2;
                    u.nbit = 0;
                    u.data = 0;
                    u.ones = 0;
                    u.gap = u.idle;
                }
            }
            _ => {
                u.nbit += 1;
                if u.nbit <= 8 {
                    u.data |= (b as u16) << (u.nbit - 1);
                    u.ones += b;
                    return;
                }
                if u.parity != 0 && u.nbit == 9 {
                    u.ones += b;
                    return;
                }
                let err = b == 0
                    || (u.parity == 1 && u.ones & 1 != 0)
                    || (u.parity == 2 && u.ones & 1 == 0);
                u.buf.push(ByteRec {
                    b: u.data as u8,
                    err,
                    locked,
                    t,
                    gap: u.gap,
                    locked_syms: ls,
                });
                if b != 0 {
                    u.state = 1;
                    u.idle = 0;
                } else {
                    u.state = 0;
                }
                let full = u.buf.len() >= MAX_BURST;
                if full {
                    self.flush_uart(i);
                }
            }
        }
    }

    fn flush_uart(&mut self, i: usize) {
        let buf = std::mem::take(&mut self.uart[i].buf);
        let (parity, inv) = (self.uart[i].parity, self.uart[i].inv);
        if buf.is_empty() {
            return;
        }
        if buf[0].locked_syms == self.locked_syms && !self.locked {
            // the chain was never locked since these bytes began
            return;
        }
        let by: Vec<u8> = buf.iter().map(|r| r.b).collect();
        let mut used = 0;
        let mut found = find_frames(&by);
        if found.is_empty() {
            // no valid frame: look for a damaged one in each stretch between idle gaps of 1.5 characters or more
            let mut s0 = 0;
            for k in 1..=by.len() {
                if k < by.len() && buf[k].gap < 14 {
                    continue;
                }
                for mut f in find_frames(&by[s0..k]) {
                    if !f.crc_ok && f.proto == Proto::Modbus {
                        f.start += s0;
                        found.push(f);
                    }
                }
                s0 = k;
            }
        }
        for f in &found {
            let r = &buf[f.start..f.start + f.len];
            let errs = r.iter().filter(|x| x.err).count();
            let lk = r.iter().filter(|x| x.locked).count();
            used = f.start + f.len;
            if f.crc_ok && errs > 0 {
                // a valid CRC read through framing or parity errors: another framer has these bytes right
                continue;
            }
            if lk == 0 && buf[f.start].locked_syms == self.locked_syms {
                continue;
            }
            if !f.crc_ok && lk < f.len {
                // damaged frames only from a fully locked stretch
                continue;
            }
            let par = match parity {
                1 => "8E1",
                2 => "8O1",
                _ => "8N1",
            };
            let framing = format!("{par}{}", if inv { ", inverted" } else { "" });
            let t = r[r.len() - 1].t;
            self.accept(&framing, if parity != 0 { 2 } else { 1 }, f, &by, t);
        }
        if buf.len() >= MAX_BURST && used < buf.len() {
            // a frame may straddle the cut
            let keep = 300.min(buf.len() - used);
            self.uart[i].buf = buf[buf.len() - keep..].to_vec();
        }
    }

    fn hdlc_bit(&mut self, i: usize, raw: i32, t: f64) {
        let hd = &mut self.hdlc[i];
        let mut d = raw;
        if hd.nrzi {
            d = (raw == hd.prev) as i32;
            hd.prev = raw;
        }
        hd.sr = (hd.sr >> 1) | ((d as u8) << 7);
        if hd.sr == 0x7E {
            let complete = hd.inside && hd.nb == 7 && hd.fr.len() >= 6;
            let fr = std::mem::take(&mut hd.fr);
            hd.inside = true;
            hd.nb = 0;
            hd.cur = 0;
            hd.ones = 0;
            if complete {
                let (nrzi, inv) = (hd.nrzi, hd.inv);
                self.hdlc_frame(nrzi, inv, &fr, t);
            }
            return;
        }
        if !hd.inside {
            return;
        }
        if d != 0 {
            hd.ones += 1;
            if hd.ones >= 7 {
                hd.inside = false;
                return;
            }
        } else {
            if hd.ones == 5 {
                hd.ones = 0;
                return;
            }
            hd.ones = 0;
        }
        hd.cur |= (d as u8) << hd.nb;
        hd.nb += 1;
        if hd.nb == 8 {
            hd.fr.push(hd.cur);
            hd.cur = 0;
            hd.nb = 0;
            if hd.fr.len() > 600 {
                hd.inside = false;
            }
        }
    }

    fn hdlc_frame(&mut self, nrzi: bool, inv: bool, fr: &[u8], t: f64) {
        let n = fr.len();
        if crc_hdlc(&fr[..n - 2]) != (fr[n - 2] as u16 | (fr[n - 1] as u16) << 8) || !self.locked {
            return;
        }
        let lab = format!(
            "{}{}",
            if nrzi { "HDLC NRZI" } else { "HDLC" },
            if inv { ", inverted" } else { "" }
        );
        let fs = find_frames(&fr[..n - 2]);
        if fs.is_empty() {
            let f = Frame {
                time_sec: t,
                link: format!("{}, {lab}", self.name()),
                proto: Some(Proto::Unknown),
                bytes: fr[..n - 2].to_vec(),
                note: "HDLC frame with a valid FCS whose content is neither Modbus RTU nor DNP3"
                    .into(),
                ..Default::default()
            };
            self.out.push(Out {
                f,
                rank: 3,
                valid: true,
            });
            return;
        }
        for f in &fs {
            self.accept(&lab, 3, f, fr, t);
        }
    }

    fn accept(&mut self, framing: &str, rank: i32, fd: &Found, p: &[u8], t: f64) {
        let f = Frame {
            time_sec: t,
            proto: Some(fd.proto),
            crc_ok: fd.crc_ok,
            bad_block: fd.bad_block,
            bytes: p[fd.start..fd.start + fd.len].to_vec(),
            link: format!("{}, {framing}", self.name()),
            note: String::new(),
        };
        if self.out.len() < 256 {
            self.out.push(Out {
                f,
                rank,
                valid: true,
            });
        }
    }

    fn phy_line(&self, af: &AfMeter) -> String {
        let mut s = self.name();
        let both = self.have_hi && self.have_lo;
        if self.kind == 0 {
            if both {
                s += &format!(
                    ", tones {:.0} / {:.0} Hz",
                    AFSK_CENTRE + self.steady_lo,
                    AFSK_CENTRE + self.steady_hi
                );
            }
            s += &format!(
                ", FM deviation about {:.1} kHz, carrier offset {:+.0} Hz",
                (2.0 * af.pow.max(0.0)).sqrt() / 1000.0,
                af.dc
            );
        } else {
            let dev = if both {
                0.5 * (self.steady_hi - self.steady_lo)
            } else {
                self.good_h
            };
            let cen = if both {
                0.5 * (self.steady_hi + self.steady_lo)
            } else {
                self.good_c
            };
            s += &format!(
                ", deviation {}{:.1} kHz, carrier offset {:+.0} Hz",
                if self.kind == 2 { "(outer) " } else { "" },
                dev / 1000.0,
                cen
            );
        }
        s + &format!(", eye error {:.2}", self.good_evm)
    }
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

impl Scada {
    fn new() -> Self {
        let st = -2.0 * PI * AFSK_CENTRE / AUDIO;
        Scada {
            dec: None,
            narrow: Disc::new(NARROW_HZ, WORK),
            wide: Disc::new(WIDE_HZ, WORK),
            audio_dec: Decimator::default(),
            lp_r: [
                Biquad::lowpass(1300.0, AUDIO, 0.5412),
                Biquad::lowpass(1300.0, AUDIO, 1.3066),
            ],
            lp_i: [
                Biquad::lowpass(1300.0, AUDIO, 0.5412),
                Biquad::lowpass(1300.0, AUDIO, 1.3066),
            ],
            nco: C32::new(1.0, 0.0),
            rot: C32::new(st.cos() as f32, st.sin() as f32),
            prev_a: C32::default(),
            dc_x: 0.0,
            dc_y: 0.0,
            af: AfMeter::default(),
            chains: vec![
                Chain::new(0, false, AUDIO, 1200.0, 1.0, 450.0, 250.0, 800.0),
                Chain::new(1, false, WORK, 4800.0, 1.0, 2000.0, 800.0, 4500.0),
                Chain::new(1, true, WORK, 9600.0, 1.0, 3000.0, 1200.0, 6000.0),
                Chain::new(1, true, WORK, 19200.0, 1.0, 4800.0, 2000.0, 9000.0),
                Chain::new(2, false, WORK, 2400.0, 2.0, 1800.0, 800.0, 4000.0),
                Chain::new(2, true, WORK, 4800.0, 2.0, 2400.0, 1000.0, 5500.0),
                Chain::new(2, true, WORK, 9600.0, 2.0, 4000.0, 1600.0, 8000.0),
            ],
            recent: VecDeque::new(),
            cands: VecDeque::new(),
            last_accept: -1e9,
            last_link: String::new(),
            phy: String::new(),
            tr: Tracker::new(),
            hold: VecDeque::new(),
            n_work: 0,
        }
    }

    fn now(&self) -> f64 {
        self.n_work as f64 / WORK
    }

    /// The second discriminator of the audio modem, at 24 kHz.
    fn audio(&mut self, a: f32) {
        let m = C32::new(a, 0.0) * self.nco;
        self.nco *= self.rot;
        if (self.nco.norm_sqr() - 1.0).abs() > 1e-3 {
            self.nco /= self.nco.norm();
        }
        let re = self.lp_r[0].run(m.re as f64);
        let re = self.lp_r[1].run(re);
        let im = self.lp_i[0].run(m.im as f64);
        let im = self.lp_i[1].run(im);
        let y = C32::new(re as f32, im as f32);
        let f = (y * self.prev_a.conj()).arg() * (AUDIO / (2.0 * PI)) as f32;
        self.prev_a = y;
        self.chains[0].push(f, &mut self.af);
    }

    fn work(&mut self, a: C32, out: &mut Sink) {
        let v = self.narrow.push(a);
        let w = self.wide.push(a);
        self.n_work += 1;
        // carrier offset and FM deviation of the audio modem
        self.af.sum_v += v as f64;
        let y = v as f64 - self.dc_x + 0.995 * self.dc_y; // DC block before the tone discriminator
        self.dc_x = v as f64;
        self.dc_y = y;
        self.af.sum_y2 += y * y;
        self.af.n += 1;
        if let Some(s) = self.audio_dec.push(C32::new(y as f32, 0.0)) {
            self.audio(s.re);
        }
        for k in 1..self.chains.len() {
            let x = if self.chains[k].wide { w } else { v };
            self.chains[k].push(x, &mut self.af);
        }
        for k in 0..self.chains.len() {
            if !self.chains[k].out.is_empty() {
                let outs = std::mem::take(&mut self.chains[k].out);
                for o in outs {
                    self.commit(o.f, o.rank, Some(k), o.valid, out);
                }
            }
            if !self.chains[k].cands.is_empty() {
                let cs = std::mem::take(&mut self.chains[k].cands);
                for c in cs {
                    let at = self
                        .cands
                        .iter()
                        .position(|x| x.t0 > c.t0)
                        .unwrap_or(self.cands.len());
                    if self.cands.len() < 256 {
                        self.cands.insert(at, c);
                    }
                }
            }
        }
        if self.n_work.is_multiple_of(TICK) {
            self.flush_cands(out);
            self.release(false, out);
        }
    }

    /// Unknown bursts: once no chain can still give a frame for them (0.5 s after), keep the best-locked chain's bits
    /// of each burst when no valid frame came in its time.
    fn flush_cands(&mut self, out: &mut Sink) {
        let now = self.chains.iter().map(|c| c.t()).fold(0.0, f64::max);
        while self.cands.front().is_some_and(|c| now - c.t1 > 0.5) {
            let mut best = self.cands.pop_front().expect("checked");
            let (mut t0, mut t1) = (best.t0, best.t1);
            // the same burst seen by several chains: the cleanest eye names it
            while let Some(c) = self.cands.front() {
                if c.t0 >= t1 + 0.05 {
                    break;
                }
                let c = self.cands.pop_front().expect("checked");
                t0 = t0.min(c.t0);
                t1 = t1.max(c.t1);
                if c.evm < best.evm {
                    best = c;
                }
            }
            if self.last_accept >= t0 - 0.3 && self.last_accept <= t1 + 0.5 {
                continue;
            }
            if self
                .recent
                .iter()
                .any(|r| r.t >= t0 - 0.3 && r.t <= t1 + 0.5)
            {
                continue;
            }
            let f = Frame {
                time_sec: best.t1,
                link: best.link.clone(),
                proto: Some(Proto::Unknown),
                bytes: best.bits.clone(),
                note: format!(
                    "{} bits as sent (packed MSB first, higher frequency = 1)",
                    best.nbits
                ),
                ..Default::default()
            };
            self.commit(f, 0, None, false, out);
        }
    }

    fn commit(&mut self, f: Frame, rank: i32, ch: Option<usize>, valid: bool, out: &mut Sink) {
        while self.recent.front().is_some_and(|r| f.time_sec - r.t > 5.0) {
            self.recent.pop_front();
        }
        let framing = f.link.rsplit(", ").next().unwrap_or("").to_owned();
        for r in self.recent.iter_mut() {
            if r.bytes == f.bytes && (f.time_sec - r.t).abs() < DUP_SEC {
                if rank > r.rank {
                    // the same frame through a stricter framing (8E1 over 8N1): that framing is the link
                    self.tr.relabel(r.id, &f.link);
                    r.rank = rank;
                    self.last_link = f.link.clone();
                    if let Some(k) = ch {
                        self.phy = format!(
                            "{}, {}",
                            self.chains[k].phy_line(&self.af),
                            last_framing(&f.link)
                        );
                    }
                }
                return;
            }
        }
        let id = self.tr.add(&f);
        if let (Some(k), true, Some(p)) = (ch, valid, f.proto)
            && p != Proto::Unknown
        {
            self.phy = format!("{}, {}", self.chains[k].phy_line(&self.af), framing);
        }
        if id == 0 {
            return;
        }
        self.recent.push_back(Recent {
            bytes: f.bytes.clone(),
            t: f.time_sec,
            id,
            rank,
        });
        if self.recent.len() > 256 {
            self.recent.pop_front();
        }
        let q = ch.map_or(0.0, |k| {
            (-20.0 * self.chains[k].evm.max(0.01).log10()) as f32
        });
        if f.proto != Some(Proto::Unknown) {
            self.last_accept = f.time_sec;
            self.last_link = f.link.clone();
            if f.crc_ok {
                let cfo = ch.map_or(0.0, |k| {
                    if self.chains[k].kind == 0 {
                        self.af.dc
                    } else {
                        self.chains[k].c
                    }
                });
                out.good(q, cfo);
            } else {
                out.bad();
            }
        } else {
            out.energy();
        }
        self.hold.push_back((id, f.time_sec));
        if self.hold.len() > 512 {
            self.release(true, out);
        }
    }

    /// Reports the held messages whose framing can no longer change (all of them when `all`, or the oldest when the
    /// queue is full).
    fn release(&mut self, force_one: bool, out: &mut Sink) {
        let now = self.now();
        while let Some(&(id, t)) = self.hold.front() {
            if !(force_one || now - t > HOLD_SEC) {
                break;
            }
            self.hold.pop_front();
            if let Some(m) = self.tr.find(id) {
                let (kind, text, fields) = row_of(m);
                out.row_with(kind, format!("{} > {}", m.from, m.to), text, 0.0, fields);
            }
            if force_one {
                break;
            }
        }
    }
}

fn last_framing(link: &str) -> &str {
    link.rsplit(", ").next().unwrap_or("")
}

fn row_of(m: &Message) -> (&'static str, String, Vec<(String, String)>) {
    let kind = match m.proto {
        Some(Proto::Modbus) => "Modbus RTU",
        Some(Proto::Dnp3) => "DNP3",
        _ => "not recognised",
    };
    let mut text = m.func.clone();
    if !m.summary.is_empty() {
        text += ": ";
        text += &m.summary;
    }
    if m.crc == 0 {
        text += " [CRC failed]";
    }
    if m.rtt_ms >= 0.0 {
        text += &format!(" [{:.0} ms]", m.rtt_ms);
    }
    let mut f = vec![
        ("message_id".to_owned(), m.id.to_string()),
        ("link".into(), m.link.clone()),
        ("protocol".into(), kind.into()),
        ("function".into(), m.func.clone()),
        (
            "crc".into(),
            match m.crc {
                1 => "ok",
                0 => "failed",
                _ => "",
            }
            .into(),
        ),
        (
            "direction".into(),
            ["", "request", "response", "unsolicited"][(m.dir & 3) as usize].into(),
        ),
        ("raw_hex".into(), hex(&m.raw, 4096)),
    ];
    if m.pair != 0 {
        f.push(("pair_id".into(), m.pair.to_string()));
    }
    if m.rtt_ms >= 0.0 {
        f.push(("response_ms".into(), format!("{:.0}", m.rtt_ms)));
    }
    if m.encrypted {
        f.push(("encrypted".into(), "yes".into()));
    }
    (kind, text, f)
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

// ---------------------------------------------------------------- test signals (written again, not from the receiver)

/// A reflected CRC-16 computed the long way: bytes bit-reversed, MSB-first shift register, result reversed.
pub fn crc_long(p: &[u8], poly: u16, init: u16, xor_out: u16) -> u16 {
    let mut c = init.reverse_bits();
    for &v in p {
        c ^= (v.reverse_bits() as u16) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ poly
            } else {
                c << 1
            };
        }
    }
    c.reverse_bits() ^ xor_out
}

pub fn mb(addr: u8, fc: u8, data: &[u8], break_crc: bool) -> Vec<u8> {
    let mut f = vec![addr, fc];
    f.extend_from_slice(data);
    let mut c = crc_long(&f, 0x8005, 0xFFFF, 0);
    if break_crc {
        c ^= 0x0100;
    }
    f.extend(c.to_le_bytes());
    f
}

pub fn mb_read_req(addr: u8, fc: u8, start: u16, qty: u16) -> Vec<u8> {
    let mut d = start.to_be_bytes().to_vec();
    d.extend(qty.to_be_bytes());
    mb(addr, fc, &d, false)
}

pub fn mb_reg_resp(addr: u8, fc: u8, regs: &[u16]) -> Vec<u8> {
    let mut d = vec![(2 * regs.len()) as u8];
    for r in regs {
        d.extend(r.to_be_bytes());
    }
    mb(addr, fc, &d, false)
}

/// One DNP3 link frame with its CRCs.
pub fn dnp_link(ctrl: u8, dst: u16, src: u16, ud: &[u8], break_block: i32) -> Vec<u8> {
    let mut f = vec![0x05, 0x64, (5 + ud.len()) as u8, ctrl];
    f.extend(dst.to_le_bytes());
    f.extend(src.to_le_bytes());
    let c = crc_long(&f, 0x3D65, 0, 0xFFFF);
    f.extend(c.to_le_bytes());
    for (blk, ch) in ud.chunks(16).enumerate() {
        f.extend_from_slice(ch);
        let mut c = crc_long(ch, 0x3D65, 0, 0xFFFF);
        if blk as i32 == break_block {
            c ^= 1;
        }
        f.extend(c.to_le_bytes());
    }
    f
}

/// An application fragment through the transport layer: segments of at most 249 octets, unconfirmed user data.
pub fn dnp_app(from_master: bool, dst: u16, src: u16, app: &[u8], mut tseq: u8) -> Vec<Vec<u8>> {
    let ctrl = if from_master { 0x80 } else { 0 } | 0x40 | 4;
    let mut out = Vec::new();
    let mut i = 0;
    loop {
        let k = 249.min(app.len() - i);
        let (fir, fin) = (i == 0, i + k >= app.len());
        let mut ud = vec![if fin { 0x80 } else { 0 } | if fir { 0x40 } else { 0 } | (tseq & 0x3F)];
        tseq = tseq.wrapping_add(1);
        ud.extend_from_slice(&app[i..i + k]);
        out.push(dnp_link(ctrl, dst, src, &ud, -1));
        i += k;
        if k == 0 || i >= app.len() {
            break;
        }
    }
    out
}

/// Async framing to bits: start, 8 data bits LSB first, parity (0 none, 1 even, 2 odd), stop.
pub fn uart_bits(b: &[u8], parity: i32) -> Vec<u8> {
    let mut o = Vec::new();
    for &v in b {
        o.push(0);
        let mut ones = 0;
        for i in 0..8 {
            let x = (v >> i) & 1;
            o.push(x);
            ones += x as i32;
        }
        if parity == 1 {
            o.push((ones & 1) as u8);
        }
        if parity == 2 {
            o.push((ones & 1 == 0) as u8);
        }
        o.push(1);
    }
    o
}

/// HDLC: flags, the payload and its FCS LSB first with zero insertion, flags; NRZI optional (a 0 is a change).
pub fn hdlc_bits(payload: &[u8], nrzi: bool) -> Vec<u8> {
    let mut f = payload.to_vec();
    f.extend(crc_long(payload, 0x1021, 0xFFFF, 0xFFFF).to_le_bytes());
    let mut d = Vec::new();
    let flag = |d: &mut Vec<u8>| (0..8).for_each(|i| d.push((0x7Eu8 >> i) & 1));
    for _ in 0..8 {
        flag(&mut d);
    }
    let mut ones = 0;
    for v in f {
        for i in 0..8 {
            let x = (v >> i) & 1;
            d.push(x);
            if x == 1 {
                ones += 1;
                if ones == 5 {
                    d.push(0);
                    ones = 0;
                }
            } else {
                ones = 0;
            }
        }
    }
    for _ in 0..4 {
        flag(&mut d);
    }
    if !nrzi {
        return d;
    }
    let mut lev = 1;
    d.into_iter()
        .map(|x| {
            if x == 0 {
                lev ^= 1;
            }
            lev
        })
        .collect()
}

#[derive(Clone, Copy)]
pub struct Phy {
    /// 0 audio FSK (tones on FM), 1 2-FSK, 2 4-FSK.
    pub kind: i32,
    pub mark_hz: f64,
    pub space_hz: f64,
    pub fm_dev_hz: f64,
    pub twist_db: f64,
    pub bit_rate: f64,
    pub dev_hz: f64,
    pub invert: bool,
    pub bt: f64,
    pub preamble_bits: usize,
    pub tail_bits: usize,
}

impl Phy {
    pub fn afsk(bell: bool) -> Self {
        Phy {
            kind: 0,
            mark_hz: if bell { 1200.0 } else { 1300.0 },
            space_hz: if bell { 2200.0 } else { 2100.0 },
            fm_dev_hz: 3000.0,
            twist_db: 0.0,
            bit_rate: 1200.0,
            dev_hz: 2400.0,
            invert: false,
            bt: 0.5,
            preamble_bits: 48,
            tail_bits: 16,
        }
    }
    pub fn fsk(kind: i32, rate: f64, dev: f64) -> Self {
        Phy {
            kind,
            bit_rate: rate,
            dev_hz: dev,
            preamble_bits: if kind == 2 { 96 } else { 64 },
            ..Phy::afsk(true)
        }
    }
}

#[derive(Clone, Copy)]
pub struct Air {
    pub fs: f64,
    pub offset: f64,
    pub drift: f64,
    pub amp: f64,
    /// Carrier to noise density, dB-Hz (200: no noise).
    pub cn0: f64,
    pub clock_ppm: f64,
    pub continuous: bool,
    pub seed: u64,
}

impl Default for Air {
    fn default() -> Self {
        Air {
            fs: RATE,
            offset: 0.0,
            drift: 0.0,
            amp: 1.0,
            cn0: 200.0,
            clock_ppm: 0.0,
            continuous: false,
            seed: 1,
        }
    }
}

/// Bursts of bits with gaps after each, FM with audio FSK or direct 2-FSK / 4-FSK (Gaussian-like shaping by two boxcars).
pub fn render(
    p: &Phy,
    a: &Air,
    bursts: &[(Vec<u8>, f64)],
    lead: f64,
    tail: f64,
) -> (Vec<C32>, Vec<f64>) {
    let fs = a.fs;
    let rate = p.bit_rate * (1.0 + a.clock_ppm * 1e-6);
    let bps = if p.kind == 2 { 2 } else { 1 };
    let sym_rate = rate / bps as f64;
    let mut f: Vec<f32> = Vec::new();
    let mut on: Vec<bool> = Vec::new();
    let mut ends = Vec::new();
    let idle = |f: &mut Vec<f32>, on: &mut Vec<bool>, sec: f64| {
        let n = (sec * fs) as usize;
        f.extend(std::iter::repeat_n(1e9f32, n));
        on.extend(std::iter::repeat_n(a.continuous, n));
    };
    idle(&mut f, &mut on, lead);
    for (bits, gap) in bursts {
        let mut all: Vec<u8> = Vec::new();
        if p.kind != 0 {
            for i in 0..p.preamble_bits {
                all.push(if p.kind == 1 {
                    (i & 1 == 0) as u8
                } else {
                    (i & 3 != 0) as u8
                });
            }
            all.extend([1; 12]);
        } else {
            all.extend(std::iter::repeat_n(1, p.preamble_bits));
        }
        let pre = all.len();
        all.extend_from_slice(bits);
        all.extend(std::iter::repeat_n(1, p.tail_bits));
        if bps == 2 && all.len() % 2 == 1 {
            all.push(1);
        }
        let n_sym = all.len() / bps;
        let n0 = f.len();
        let n = (n_sym as f64 / sym_rate * fs).ceil() as usize;
        ends.push(n0 as f64 / fs + (pre + bits.len()) as f64 / rate);
        for i in 0..n {
            let k = (n_sym - 1).min((i as f64 / fs * sym_rate) as usize);
            let mut v = if bps == 1 {
                if all[k] == 1 { 1.0 } else { -1.0 }
            } else {
                let (b0, b1) = (all[2 * k], all[2 * k + 1]);
                match (b0, b1) {
                    (0, 1) => 1.0,
                    (0, _) => 1.0 / 3.0,
                    (_, 1) => -1.0,
                    _ => -1.0 / 3.0,
                }
            };
            if p.kind != 0 && p.invert {
                v = -v;
            }
            f.push(v);
            on.push(true);
        }
        idle(&mut f, &mut on, *gap);
    }
    idle(&mut f, &mut on, tail);
    // async idle is all ones: 2-FSK mark, 4-FSK dibit 11 (-3)
    let idle_lev: f32 = if p.kind == 2 { -1.0 } else { 1.0 };
    for v in f.iter_mut() {
        if *v > 1e8 {
            *v = if p.kind == 0 {
                1.0
            } else if p.invert {
                -idle_lev
            } else {
                idle_lev
            };
        }
    }
    let mut fr = vec![0f32; f.len()];
    if p.kind == 0 {
        let mut ph = 0f64;
        let twist = 10f64.powf(p.twist_db / 20.0);
        for i in 0..f.len() {
            let mark = f[i] > 0.0;
            ph += 2.0 * PI * if mark { p.mark_hz } else { p.space_hz } / fs;
            if ph > PI {
                ph -= 2.0 * PI;
            }
            fr[i] = (p.fm_dev_hz * ph.sin() * if mark { 1.0 } else { twist }) as f32;
        }
    } else {
        let sps = fs / sym_rate;
        let lb = ((0.5 / p.bt * 0.5 * sps).round() as i64).max(1);
        let boxf = |inp: &[f32]| -> Vec<f32> {
            let n = inp.len() as i64;
            let h = lb / 2;
            let at = |j: i64| inp[j.clamp(0, n - 1) as usize] as f64;
            let mut acc: f64 = (-h..lb - h).map(at).sum();
            let mut o = vec![0f32; inp.len()];
            for i in 0..n {
                o[i as usize] = (acc / lb as f64) as f32;
                acc += at(i + lb - h) - at(i - h);
            }
            o
        };
        if !f.is_empty() {
            fr = boxf(&boxf(&f));
        }
        for v in fr.iter_mut() {
            *v *= p.dev_hz as f32;
        }
    }
    let sig = if a.cn0 >= 199.0 {
        0.0
    } else {
        a.amp * (fs * 10f64.powf(-a.cn0 / 10.0) / 2.0).sqrt()
    };
    let mut r = Rng::new(a.seed);
    let mut x = vec![C32::default(); f.len()];
    let mut ph = 0f64;
    for i in 0..f.len() {
        let t = i as f64 / fs;
        ph += 2.0 * PI * (a.offset + a.drift * t + fr[i] as f64) / fs;
        if ph > PI {
            ph -= 2.0 * PI;
        } else if ph < -PI {
            ph += 2.0 * PI;
        }
        let c = if on[i] {
            C32::new((a.amp * ph.cos()) as f32, (a.amp * ph.sin()) as f32)
        } else {
            C32::default()
        };
        x[i] = c + if sig > 0.0 {
            r.cnoise(sig)
        } else {
            C32::default()
        };
    }
    (x, ends)
}

pub fn modbus_traffic(n: usize) -> Vec<Vec<u8>> {
    let mut v = Vec::new();
    for k in 0..n / 2 {
        let a = 1 + (k % 3) as u8;
        v.push(mb_read_req(a, 3, 100 + k as u16, 4));
        v.push(mb_reg_resp(
            a,
            3,
            &[
                (k * 10) as u16,
                1000 + k as u16,
                0x7ABC,
                if k & 1 == 1 { 0xFFFF } else { 7 },
            ],
        ));
    }
    v
}

pub fn generator() -> Box<dyn Generator> {
    let frames = modbus_traffic(6);
    let b: Vec<(Vec<u8>, f64)> = frames.iter().map(|f| (uart_bits(f, 1), 0.05)).collect();
    let (x, _) = render(
        &Phy::afsk(true),
        &Air {
            cn0: 70.0,
            ..Default::default()
        },
        &b,
        0.25,
        0.9,
    );
    Box::new(LoopGen::new(ID, x, 0.0, 1))
}

#[cfg(test)]
#[path = "scada_tests.rs"]
mod tests;
