// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! dPMR test signal (a port of `dpmr_gen.cpp`): a group voice call, a status message, a short message, a packet data
//! header with data and an emergency individual call, as four-level FSK at 2400 symbols/s over noise. Voice frames carry
//! pseudo-random bits.

use super::proto::*;
use crate::common::{Rng, add_noise};
use crate::fsk::{FskMod, rc_taps};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};

pub const RATE: f64 = 48_000.0;

#[derive(Clone, Debug, PartialEq)]
pub enum Kind {
    Voice,
    Status,
    Message,
    Packet,
}

#[derive(Clone, Debug)]
pub struct Tx {
    pub kind: Kind,
    pub own: u32,
    pub called: u32,
    pub call_type: i32,
    pub cc: i32,
    pub dur_s: f64,
    pub emergency: bool,
    pub status: i32,
    pub text: String,
}

pub fn schedule() -> Vec<Tx> {
    let t = |kind, own, called, call_type, cc| Tx {
        kind,
        own,
        called,
        call_type,
        cc,
        dur_s: 2.0,
        emergency: false,
        status: 0,
        text: String::new(),
    };
    let a = t(Kind::Voice, 1001, 200, 1, 7);
    let mut b = t(Kind::Status, 1002, 1001, 0, 7);
    b.status = 17;
    let mut c = t(Kind::Message, 2005, 2001, 0, 12);
    c.text = "HELLO FROM DPMR PMR446 CHANNEL".into();
    let mut d = t(Kind::Packet, 2006, 0xFFFFFF, 2, 12);
    d.text = "PACKET DATA".into();
    let mut e = t(Kind::Voice, 2001, 2002, 0, 12);
    e.dur_s = 1.5;
    e.emergency = true;
    vec![a, b, c, d, e]
}

pub fn known_voice(fn_: u32) -> [u8; 72] {
    let mut s = fn_.wrapping_mul(2_246_822_519).wrapping_add(777);
    let mut o = [0u8; 72];
    for b in &mut o {
        s = s.wrapping_mul(1_103_515_245).wrapping_add(12345);
        *b = ((s >> 16) & 1) as u8;
    }
    o
}

struct B(Vec<f32>);

impl B {
    fn bits(&mut self, b: &[u8]) {
        for i in (0..b.len().saturating_sub(1)).step_by(2) {
            self.0.push(dibit_sym((b[i] << 1) | b[i + 1]));
        }
    }
    fn block(&mut self, info: &[u8], nw: usize) {
        let air = block_encode(info, nw);
        self.bits(&air);
    }
    fn header(&mut self, h: &Header, cc: i32, packet: bool) {
        self.0.extend_from_slice(if packet { &FS4 } else { &FS1 });
        let info = header_bits(h);
        self.block(&info, 10);
        self.0.extend_from_slice(&cc_symbols(cc));
        self.block(&info, 10);
    }
    fn frame_start(&mut self, f: usize, cc: i32) {
        if f.is_multiple_of(2) {
            self.0.extend_from_slice(&FS2);
        } else {
            self.0.extend_from_slice(&cc_symbols(cc));
        }
    }
    fn end(&mut self, own: u32) {
        self.0.extend_from_slice(&FS3);
        self.block(&end_bits(own), 6);
    }
}

fn id_part(tx: &Tx, f: usize) -> i32 {
    let v = if f % 4 < 2 { tx.called } else { tx.own };
    ((if f % 2 == 1 { v } else { v >> 12 }) & 0xFFF) as i32
}

pub fn tx_symbols(tx: &Tx) -> Vec<f32> {
    let mut b = B((0..36)
        .map(|i| if i % 2 == 1 { -3.0 } else { 3.0 })
        .collect());
    let mut h = Header {
        typ: HDR_COMM,
        called: tx.called,
        own: tx.own,
        comm_mode: VOICE,
        call_type: tx.call_type,
        emergency: tx.emergency,
        extra: 0,
    };
    match tx.kind {
        Kind::Status => {
            h.typ = HDR_STATUS;
            h.comm_mode = DATA1;
            h.extra = tx.status;
            b.header(&h, tx.cc, false);
            b.end(tx.own);
        }
        Kind::Message | Kind::Packet => {
            let blocks = tx.text.len().div_ceil(21).max(1);
            h.comm_mode = if tx.kind == Kind::Packet {
                PACKET
            } else {
                DATA2
            };
            h.extra = blocks as i32;
            b.header(&h, tx.cc, tx.kind == Kind::Packet);
            for f in 0..blocks {
                b.frame_start(f, tx.cc);
                let c = Cch {
                    frame: (f % 4) as i32,
                    comm_mode: h.comm_mode,
                    call_type: h.call_type,
                    id_part: id_part(tx, f),
                    ..Cch::default()
                };
                b.block(&cch_bits(&c), 6);
                let t = tx.text.as_bytes();
                let part = &t[(f * 21).min(t.len())..(f * 21 + 21).min(t.len())];
                b.block(&data_bits(f as i32, part), 24);
            }
            b.end(tx.own);
        }
        Kind::Voice => {
            // radios send the header frame more than once: preamble, FS1 and header again
            b.header(&h, tx.cc, false);
            b.0.extend((0..36).map(|i| if i % 2 == 1 { -3.0 } else { 3.0 }));
            b.header(&h, tx.cc, false);
            let n = (((tx.dur_s / 0.08 / 4.0).round() as usize) * 4).max(4);
            let mut vfn = 0;
            for f in 0..n {
                b.frame_start(f, tx.cc);
                let c = Cch {
                    frame: (f % 4) as i32,
                    comm_mode: VOICE,
                    call_type: tx.call_type,
                    emergency: tx.emergency,
                    slow_data: 0x2A5A5,
                    id_part: id_part(tx, f),
                    ..Cch::default()
                };
                b.block(&cch_bits(&c), 6);
                let mut tch = Vec::with_capacity(288);
                for _ in 0..4 {
                    tch.extend_from_slice(&known_voice(vfn));
                    vfn += 1;
                }
                b.bits(&tch);
            }
            b.end(tx.own);
        }
    }
    b.0
}

pub struct DpmrGen {
    id: ModeId,
    txs: Vec<Tx>,
    idx: usize,
    m: FskMod,
    rng: Rng,
    noise_var: f32,
    started: bool,
}

impl DpmrGen {
    pub fn new(id: ModeId, txs: Vec<Tx>, snr_db: f64, cfo_hz: f64, ppm: f64) -> DpmrGen {
        let amp = 0.05f32;
        let mut m = FskMod::new(RATE, 20.0, rc_taps(20.0, 4, 0.2), 350.0, amp);
        m.set_errors(ppm, cfo_hz);
        let nb = f64::from(amp * amp) / 10f64.powf(snr_db / 10.0);
        DpmrGen {
            id,
            txs,
            idx: 0,
            m,
            rng: Rng::new(17),
            noise_var: (nb * RATE / 6250.0) as f32,
            started: false,
        }
    }
}

impl Generator for DpmrGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let mut done = 0;
        while done < out.len() {
            while self.m.queued() < 8192 {
                if !self.started {
                    self.started = true;
                    self.m.push(&vec![None; 720]);
                }
                if let Some(tx) = self.txs.get(self.idx).cloned() {
                    self.idx = (self.idx + 1) % self.txs.len();
                    let s: Vec<Option<f32>> = tx_symbols(&tx).into_iter().map(Some).collect();
                    self.m.push(&s);
                    self.m.push(&vec![None; (0.8 * 2400.0) as usize]);
                } else {
                    self.m.push(&[None; 240]);
                }
            }
            done += self.m.read(&mut out[done..]).max(1).min(out.len() - done);
        }
        add_noise(&mut self.rng, out, self.noise_var);
    }
}
