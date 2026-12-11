// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! M17 receiver (port of `core/src/m17/m17_rx.cpp`): channel filter, FM discriminator, root-raised-cosine filter (the output in Hz,
//! 10 samples per symbol at 48 kHz), sync search (LSF / packet syncs, either polarity), a level and offset fit per frame, soft
//! decoding of LSF, stream, packet and BERT frames, the LSF rebuilt from the LICH (late entry), META text / GNSS / extended
//! callsigns, SMS packets with their CRC, and Codec 2 voice (3200 and 1600) to the speaker.

use super::proto::{self as p, Lsf};
use crate::common::{FmFront, Level, Ring, Up8k, ls_fit, pearson, printable, rrc_taps};
use codec2::{Codec2, Codec2Mode};
use rusty_air_sdr_core::{Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus};

pub const ID: ModeId = ModeId("m17");
pub const FS: f64 = 48_000.0;
const SPS: i64 = 10;
const FRAME: i64 = 192 * SPS;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Ft {
    Lsf,
    Stream,
    Packet,
    Bert,
}

fn level(z: f32) -> f32 {
    if z >= 2.0 {
        3.0
    } else if z >= 0.0 {
        1.0
    } else if z >= -2.0 {
        -1.0
    } else {
        -3.0
    }
}

struct Fit {
    z: [f32; 192],
    g: f64,
    d: f64,
    var: f64,
}

#[derive(Default, Clone)]
struct Tx {
    packet: bool,
    src: String,
    dst: String,
    typ: String,
    enc: String,
    can: Option<u16>,
    text: String,
    data: String,
    ext1: String,
    ext2: String,
    gnss: Option<p::Gnss>,
    frames: u32,
    bad_frames: u32,
    last_fn: u32,
    start: i64,
    dur_s: f64,
    voice: bool,
    lsf_from_lich: bool,
    corr: u64,
    bits: u64,
    done: bool,
}

#[derive(Clone, Copy)]
struct Cand {
    s: i64,
    r: f32,
    pair: u8,
}

pub struct M17Rx {
    front: FmFront,
    f: Vec<f32>,
    rrc: Vec<f32>,
    rrc_hist: Vec<f32>,
    rrc_pos: usize,
    y: Ring,
    level: Level,
    syncs: [[i8; 8]; 4],
    eot: [i8; 8],
    cands: Vec<Cand>,
    locked: bool,
    next_s: i64,
    expect: Ft,
    fails: u32,
    polarity: i32,
    last_any: f64,
    // the transmission
    tx_on: bool,
    tx: Tx,
    lsf_known: bool,
    type_known: bool,
    typ: u16,
    lich_buf: [u8; 30],
    lich_mask: u32,
    text_blocks: [[u8; 13]; 4],
    text_got: u32,
    pkt: Vec<u8>,
    pkt_next: i64,
    last_fn_seen: i64,
    c2: Option<(u32, Codec2)>,
    aud8: Vec<f32>,
    up: Up8k,
    can_filter: Option<u16>,
    pending: Vec<Decode>,
    // status
    snr_db: Option<f32>,
    cfo_hz: f32,
    deviation_hz: f32,
    inverted: bool,
    ber: f64,
    decodes: u64,
    voice_frames: u64,
}

impl Default for M17Rx {
    fn default() -> Self {
        M17Rx::new()
    }
}

mod sync;

mod tx;

impl M17Rx {
    pub fn new() -> M17Rx {
        let mut rrc = rrc_taps(SPS as usize, 8, 0.5);
        let s: f32 = rrc.iter().sum();
        rrc.iter_mut().for_each(|v| *v /= s); // unit gain at DC: the output is in Hz
        let n = rrc.len();
        M17Rx {
            front: FmFront::new(FS, 5_500.0, 3_000.0),
            f: Vec::new(),
            rrc,
            rrc_hist: vec![0.0; n],
            rrc_pos: 0,
            y: Ring::new(14),
            level: Level::default(),
            syncs: [
                p::sync_symbols(p::SYNC_LSF),
                p::sync_symbols(p::SYNC_STREAM),
                p::sync_symbols(p::SYNC_PACKET),
                p::sync_symbols(p::SYNC_BERT),
            ],
            eot: p::sync_symbols(p::SYNC_EOT),
            cands: Vec::new(),
            locked: false,
            next_s: 0,
            expect: Ft::Stream,
            fails: 0,
            polarity: 0,
            last_any: -10.0,
            tx_on: false,
            tx: Tx::default(),
            lsf_known: false,
            type_known: false,
            typ: 0,
            lich_buf: [0; 30],
            lich_mask: 0,
            text_blocks: [[b' '; 13]; 4],
            text_got: 0,
            pkt: Vec::new(),
            pkt_next: 0,
            last_fn_seen: -1,
            c2: None,
            aud8: Vec::new(),
            up: Up8k::default(),
            can_filter: None,
            pending: Vec::new(),
            snr_db: None,
            cfo_hz: 0.0,
            deviation_hz: 0.0,
            inverted: false,
            ber: 0.0,
            decodes: 0,
            voice_frames: 0,
        }
    }

    fn sync_of(&self, t: Ft) -> &[i8; 8] {
        &self.syncs[t as usize]
    }

    fn sig_sec(&self) -> f64 {
        self.y.n as f64 / FS
    }
}

impl Receiver for M17Rx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.level.update(iq);
        let mut f = std::mem::take(&mut self.f);
        self.front.process(iq, &mut f);
        let l = self.rrc.len();
        for &x in &f {
            self.rrc_hist[self.rrc_pos] = x;
            self.rrc_pos = (self.rrc_pos + 1) % l;
            let mut y = 0.0;
            for k in 0..l {
                y += self.rrc[k] * self.rrc_hist[(self.rrc_pos + k) % l];
            }
            self.y.push(y);
            self.on_sample();
        }
        self.f = f;
        out.decodes.append(&mut self.pending);
        if !self.aud8.is_empty() {
            let a = std::mem::take(&mut self.aud8);
            self.up.push(&a, out);
            self.aud8 = a;
            self.aud8.clear();
        }
    }

    fn status(&self) -> RxStatus {
        let text = if self.tx_on {
            format!(
                "{} -> {}, {}{}, deviation {:.0} Hz, offset {:.0} Hz{}",
                if self.tx.src.is_empty() {
                    "?"
                } else {
                    &self.tx.src
                },
                if self.tx.dst.is_empty() {
                    "?"
                } else {
                    &self.tx.dst
                },
                if self.tx.typ.is_empty() {
                    "frames"
                } else {
                    &self.tx.typ
                },
                if self.tx.text.is_empty() {
                    String::new()
                } else {
                    format!(" \"{}\"", self.tx.text)
                },
                self.deviation_hz,
                self.cfo_hz,
                if self.inverted { ", inverted" } else { "" }
            )
        } else if self.sig_sec() - self.last_any < 2.0 {
            "M17: between transmissions".into()
        } else {
            "M17: searching".into()
        };
        RxStatus {
            locked: self.tx_on,
            level_db: self.level.db,
            snr_db: if self.tx_on { self.snr_db } else { None },
            text: format!(
                "{text}, BER {:.2} %, {} voice frames",
                100.0 * self.ber,
                self.voice_frames
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let can = self.can_filter;
        *self = M17Rx::new();
        self.can_filter = can;
    }

    fn params(&self) -> Vec<Param> {
        let v = self.can_filter.map_or(-1, i64::from);
        vec![Param::int(
            "can",
            "Voice of channel access number (-1: all)",
            v,
            -1,
            15,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key != "can" {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        }
        self.params()[0].kind.check(value)?;
        let v: i64 = value.trim().parse().unwrap_or(-1);
        self.can_filter = if v < 0 { None } else { Some(v as u16) };
        Ok(())
    }
}
