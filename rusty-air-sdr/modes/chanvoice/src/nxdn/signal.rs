// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! NXDN test signal (a port of `nxdn_gen.cpp`): whole transmissions as four-level FSK (raised cosine, roll-off 0.2) over
//! noise: a control channel with SITE_INFO / SRV_INFO, an NXDN48 group voice call, a status message, an NXDN96 short data
//! message and an NXDN96 individual voice call. The voice frames carry pseudo-random bits (never a real vocoder frame).

use super::{FSW, PAYLOAD_SYM};
use crate::common::{Rng, add_noise};
use crate::fsk::{FskMod, rc_taps};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_nxdn::{chan, chan::Ch, lich, lich::Lich, msg, msg::Msg};

pub const RATE: f64 = 48_000.0;

#[derive(Clone, Debug)]
pub enum Kind {
    Voice,
    Site,
    Status,
    Data(String),
}

#[derive(Clone, Debug)]
pub struct Tx {
    pub kind: Kind,
    pub baud: u32,
    pub src: i32,
    pub dst: i32,
    pub call_type: i32,
    pub ran: i32,
    pub dur_s: f64,
    pub status: i32,
    pub location: u32,
}

impl Tx {
    fn new(kind: Kind, baud: u32) -> Tx {
        Tx {
            kind,
            baud,
            src: 0,
            dst: 0,
            call_type: 1,
            ran: 1,
            dur_s: 1.0,
            status: 0,
            location: 0,
        }
    }
}

/// The schedule of the C++ test signal.
pub fn schedule() -> Vec<Tx> {
    let mut v = Vec::new();
    let mut t = Tx::new(Kind::Site, 4800);
    t.ran = 5;
    t.location = 0x0A4C2B;
    v.push(t);
    let mut t = Tx::new(Kind::Voice, 2400);
    (t.src, t.dst, t.call_type, t.ran, t.dur_s) = (1001, 200, 1, 1, 2.0);
    v.push(t);
    let mut t = Tx::new(Kind::Status, 2400);
    (t.src, t.dst, t.call_type, t.status, t.ran) = (1002, 1001, 4, 17, 1);
    v.push(t);
    let mut t = Tx::new(Kind::Data("HELLO FROM NXDN96".into()), 4800);
    (t.src, t.dst, t.call_type, t.ran) = (2005, 2001, 4, 5);
    v.push(t);
    let mut t = Tx::new(Kind::Voice, 4800);
    (t.src, t.dst, t.call_type, t.ran, t.dur_s) = (2001, 2002, 4, 5, 1.5);
    v.push(t);
    v
}

/// The pseudo-random voice bits of voice frame `fn_`.
pub fn known_voice(fn_: u32) -> [u8; 72] {
    let mut s = fn_.wrapping_mul(2_654_435_761).wrapping_add(12345);
    let mut o = [0u8; 72];
    for b in &mut o {
        s = s.wrapping_mul(1_103_515_245).wrapping_add(12345);
        *b = ((s >> 16) & 1) as u8;
    }
    o
}

fn dibit_sym(d: u8) -> f32 {
    match d {
        1 => 3.0,
        0 => 1.0,
        2 => -1.0,
        _ => -3.0,
    }
}

struct Fb<'a> {
    out: &'a mut Vec<f32>,
    ran: i32,
}

impl Fb<'_> {
    fn frame(&mut self, l: Lich, payload: &[u8]) {
        self.out.extend_from_slice(&FSW);
        let mut s = Vec::with_capacity(PAYLOAD_SYM);
        let lv = lich::encode(&l);
        for i in (0..8).rev() {
            s.push(if (lv >> i) & 1 == 1 { -3.0 } else { 3.0 });
        }
        let mut p = payload.to_vec();
        p.resize(348, 0);
        for k in 0..174 {
            s.push(dibit_sym((p[2 * k] << 1) | p[2 * k + 1]));
        }
        let mut pn = [0u8; PAYLOAD_SYM];
        lich::pn9(&mut pn);
        for i in 0..PAYLOAD_SYM {
            self.out.push(if pn[i] != 0 { -s[i] } else { s[i] });
        }
    }
    fn sacch(&self, structure: i32, msg18: Option<&[u8]>, p: &mut Vec<u8>) {
        let mut info = [0u8; 26];
        info[0] = ((structure >> 1) & 1) as u8;
        info[1] = (structure & 1) as u8;
        for i in 0..6 {
            info[2 + i] = ((self.ran >> (5 - i)) & 1) as u8;
        }
        if let Some(m) = msg18 {
            info[8..26].copy_from_slice(&m[..18]);
        }
        let mut air = [0u8; 60];
        let _ = chan::encode(Ch::Sacch, &info, &mut air);
        p.extend_from_slice(&air);
    }
    fn facch(&self, m: &Msg, p: &mut Vec<u8>) {
        let mut info = [0u8; 80];
        msg::build(m, &mut info);
        let mut air = [0u8; 144];
        let _ = chan::encode(Ch::Facch1, &info, &mut air);
        p.extend_from_slice(&air);
    }
    fn facch_frame(&mut self, a: &Msg, b: &Msg) {
        let mut p = Vec::new();
        self.sacch(0, None, &mut p);
        self.facch(a, &mut p);
        self.facch(b, &mut p);
        self.frame(
            Lich {
                rfct: 1,
                fct: 0,
                opt: 0,
                dir: 1,
            },
            &p,
        );
    }
}

/// The symbols of a transmission (preamble included).
pub fn tx_symbols(tx: &Tx) -> Vec<f32> {
    let mut sym: Vec<f32> = (0..24)
        .map(|i| if i % 2 == 1 { -3.0 } else { 3.0 })
        .collect();
    let mut fb = Fb {
        out: &mut sym,
        ran: tx.ran,
    };
    let frame_s = 192.0 / tx.baud as f64;
    let m = Msg {
        call_type: tx.call_type,
        src: tx.src,
        dst: tx.dst,
        ..Msg::default()
    };
    match &tx.kind {
        Kind::Site => {
            let n = ((tx.dur_s / frame_s).round() as usize).max(1);
            for f in 0..n {
                let s = Msg {
                    typ: if f % 2 == 1 {
                        msg::SRV_INFO
                    } else {
                        msg::SITE_INFO
                    },
                    location: tx.location,
                    channel: 0x0101,
                    service: 0x3C00,
                    ..Msg::default()
                };
                let mut info = [0u8; 155];
                for i in 0..6 {
                    info[2 + i] = ((tx.ran >> (5 - i)) & 1) as u8;
                }
                msg::build(&s, &mut info[8..155]);
                let mut air = [0u8; 300];
                let _ = chan::encode(Ch::Cac, &info, &mut air);
                fb.frame(
                    Lich {
                        rfct: 0,
                        fct: 0,
                        opt: 0,
                        dir: 1,
                    },
                    &air,
                );
            }
        }
        Kind::Status => {
            let s = Msg {
                typ: msg::STAT_REQ,
                status: tx.status,
                ..m
            };
            fb.facch_frame(&s, &s);
        }
        Kind::Data(text) => {
            let bytes = text.as_bytes();
            let blocks = bytes.len().div_ceil(8);
            let mut q = vec![Msg {
                typ: msg::SD_HEADER,
                blocks: blocks as i32,
                ..m
            }];
            for b in 0..blocks {
                let mut d = Msg {
                    typ: msg::SD_DATA,
                    block: b as i32,
                    ..Msg::default()
                };
                let part = &bytes[b * 8..(b * 8 + 8).min(bytes.len())];
                d.text[..part.len()].copy_from_slice(part);
                d.text_len = part.len();
                q.push(d);
            }
            q.push(Msg {
                typ: msg::TX_REL,
                ..m
            });
            if q.len() % 2 == 1 {
                q.push(Msg {
                    typ: msg::IDLE,
                    ..Msg::default()
                });
            }
            for i in (0..q.len()).step_by(2) {
                fb.facch_frame(&q[i], &q[i + 1]);
            }
        }
        Kind::Voice => {
            let v = Msg {
                typ: msg::VCALL,
                ..m
            };
            fb.facch_frame(&v, &v);
            let mut sf = [0u8; 72];
            msg::build(&v, &mut sf);
            let n = (((tx.dur_s / frame_s / 4.0).round() as usize) * 4).max(4);
            let mut vfn = 0;
            for f in 0..n {
                let mut p = Vec::new();
                fb.sacch(3 - (f % 4) as i32, Some(&sf[18 * (f % 4)..]), &mut p);
                for _ in 0..4 {
                    p.extend_from_slice(&known_voice(vfn));
                    vfn += 1;
                }
                fb.frame(
                    Lich {
                        rfct: 1,
                        fct: 2,
                        opt: 3,
                        dir: 1,
                    },
                    &p,
                );
            }
            let r = Msg {
                typ: msg::TX_REL,
                ..v
            };
            fb.facch_frame(&r, &r);
        }
    }
    sym
}

/// The looping generator.
pub struct NxdnGen {
    id: ModeId,
    txs: Vec<Tx>,
    idx: usize,
    m48: FskMod,
    m96: FskMod,
    rng: Rng,
    noise_var: f32,
    gap_s: f64,
    started: bool,
}

impl NxdnGen {
    pub fn new(id: ModeId, txs: Vec<Tx>, snr_db: f64, cfo_hz: f64, ppm: f64) -> NxdnGen {
        let amp = 0.05f32;
        let mk = |sps: f64, unit: f32| {
            let mut m = FskMod::new(RATE, sps, rc_taps(sps, 4, 0.2), unit, amp);
            m.set_errors(ppm, cfo_hz);
            m
        };
        let nb = f64::from(amp * amp) / 10f64.powf(snr_db / 10.0);
        NxdnGen {
            id,
            txs,
            idx: 0,
            m48: mk(20.0, 350.0),
            m96: mk(10.0, 800.0),
            rng: Rng::new(99),
            noise_var: (nb * RATE / 12_500.0) as f32,
            gap_s: 0.5,
            started: false,
        }
    }
    fn refill(&mut self) {
        if !self.started {
            self.started = true;
            self.m48.push(&vec![None; (0.3 * 2400.0) as usize]);
        }
        let Some(tx) = self.txs.get(self.idx).cloned() else {
            self.m48.push(&[None; 240]);
            return;
        };
        self.idx = (self.idx + 1) % self.txs.len();
        let syms: Vec<Option<f32>> = tx_symbols(&tx).into_iter().map(Some).collect();
        let gap = (self.gap_s * tx.baud as f64) as usize;
        // both modulators run; the one not sending sends silence of the same length
        let (a, b) = if tx.baud == 2400 {
            (&mut self.m48, &mut self.m96)
        } else {
            (&mut self.m96, &mut self.m48)
        };
        a.push(&syms);
        a.push(&vec![None; gap]);
        let other_syms = (syms.len() + gap) * if tx.baud == 2400 { 2 } else { 1 }
            / if tx.baud == 2400 { 1 } else { 2 };
        b.push(&vec![None; other_syms]);
    }
}

impl Generator for NxdnGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let mut tmp = vec![Complex32::new(0.0, 0.0); out.len()];
        let mut done = 0;
        while done < out.len() {
            while self.m48.queued() < 8192 || self.m96.queued() < 8192 {
                self.refill();
            }
            let n = (out.len() - done).min(4096);
            let a = self.m48.read(&mut out[done..done + n]);
            let b = self.m96.read(&mut tmp[done..done + n]);
            for i in 0..a.min(b) {
                out[done + i] += tmp[done + i];
            }
            done += a.min(b).max(1);
        }
        add_noise(&mut self.rng, out, self.noise_var);
    }
}
