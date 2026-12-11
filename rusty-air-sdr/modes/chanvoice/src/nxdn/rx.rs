// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The NXDN receiver: one FM front end and one frame tracker per symbol rate (2400 and 4800 symbols/s). The AMBE+2
//! voice frames of clear calls go to the user's `ambe2` codec plug-in (rusty_air_sdr_core::codec); encrypted calls are never
//! decoded.

use super::{FRAME_SYM, FSW, ID, PAYLOAD_SYM};
use crate::common::{ambe72_plugin_frame, cstr};
use crate::fsk::{FmFront, FrameAt, Ring, Tracker, fit_levels, hard4};
use rusty_air_sdr_core::codec::{CallVoice, append_audio};
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput, RxStatus};
use rusty_air_sdr_nxdn::{chan, chan::Ch, lich, msg, msg::Msg};

const RATE: f64 = 48_000.0;

struct Chain {
    baud: u32,
    sps: f64,
    front: FmFront,
    ring: Ring,
    tr: Tracker,
    bad: u32,
}

impl Chain {
    fn new(baud: u32) -> Chain {
        let sps = RATE / baud as f64;
        let pats = vec![FSW.to_vec()];
        let mut tr = Tracker::new(pats, sps, 0.85, FRAME_SYM as f64, PAYLOAD_SYM as f64);
        tr.max_bad = 0;
        Chain {
            baud,
            sps,
            front: FmFront::new(
                RATE,
                if baud == 2400 { 5000.0 } else { 7500.0 },
                0.625 * baud as f64,
                4000.0,
            ),
            ring: Ring::new(15),
            tr,
            bad: 0,
        }
    }
}

#[derive(Default, Clone)]
struct Call {
    src: i32,
    dst: i32,
    call_type: i32,
    cipher: i32,
    ran: i32,
    baud: u32,
    start_s: f64,
    voice: u32,
    late: bool,
}

pub struct NxdnRx {
    ch: [Chain; 2],
    n: u64,
    last_chain: Option<usize>,
    lich_last: Option<lich::Lich>,
    sf: [[u8; 18]; 4],
    sf_ok: [bool; 4],
    call: Option<Call>,
    sd: Option<(Msg, String, f64, u32)>,
    stat_last: (i32, f64),
    site: Option<u32>,
    ran: i32,
    level_db: f32,
    snr_db: f32,
    frames: u64,
    decodes: u64,
    out: Vec<Decode>,
    /// The call's voice decoder (codec plug-in `ambe2`).
    voice: CallVoice,
}

/// The audio rate of the NXDN voice (the codec's own rate).
pub const AUDIO_RATE: u32 = 8000;

impl Default for NxdnRx {
    fn default() -> Self {
        Self::new()
    }
}

fn call_type_name(t: i32) -> &'static str {
    cstr(msg::call_type_name(t))
}

mod frame;

impl NxdnRx {
    pub fn new() -> NxdnRx {
        NxdnRx {
            ch: [Chain::new(2400), Chain::new(4800)],
            n: 0,
            last_chain: None,
            lich_last: None,
            sf: [[0; 18]; 4],
            sf_ok: [false; 4],
            call: None,
            sd: None,
            stat_last: (-1, -10.0),
            site: None,
            ran: -1,
            level_db: -200.0,
            snr_db: 0.0,
            frames: 0,
            decodes: 0,
            out: Vec::new(),
            voice: CallVoice::new("ambe2", AUDIO_RATE),
        }
    }

    /// AMBE+2 frames given to the codec plug-in.
    pub fn voice_frames_decoded(&self) -> u64 {
        self.voice.frames()
    }

    fn now(&self) -> f64 {
        self.n as f64 / RATE
    }

    fn emit(&mut self, d: Decode) {
        self.decodes += 1;
        self.out.push(d);
    }

    fn end_call(&mut self, released: bool) {
        self.voice.end_call();
        if let Some(c) = self.call.take() {
            let dur = self.now() - c.start_s;
            let d = Decode::new(
                ID,
                format!(
                    "NXDN{} call {} -> {} ({}){}, {:.1} s, {} voice frames{}",
                    if c.baud == 2400 { "48" } else { "96" },
                    id_text(c.src),
                    id_text(c.dst),
                    call_type_name(c.call_type),
                    if c.cipher != 0 { ", encrypted" } else { "" },
                    dur,
                    c.voice,
                    if released { "" } else { ", signal lost" }
                ),
            )
            .field("type", "call")
            .field("src", c.src)
            .field("dst", c.dst)
            .field("call_type", call_type_name(c.call_type))
            .field("encrypted", c.cipher != 0)
            .field("ran", c.ran)
            .field("baud", c.baud)
            .field("duration_s", format!("{dur:.2}"))
            .field("voice_frames", c.voice)
            .field("late_entry", c.late)
            .field("released", released);
            self.emit(d);
        }
    }

    fn end_data(&mut self) {
        if let Some((m, text, _, baud)) = self.sd.take() {
            let d = Decode::new(
                ID,
                format!(
                    "NXDN short data {} -> {}: {text}",
                    id_text(m.src),
                    id_text(m.dst)
                ),
            )
            .field("type", "short_data")
            .field("src", m.src)
            .field("dst", m.dst)
            .field("text", text)
            .field("baud", baud);
            self.emit(d);
        }
    }

    fn lost(&mut self) {
        self.end_call(false);
        self.end_data();
        self.lich_last = None;
        self.sf_ok = [false; 4];
    }

    fn on_msg(&mut self, m: Msg, baud: u32, ran: i32, from_sacch: bool) {
        match m.typ {
            msg::VCALL => {
                if let Some(c) = &mut self.call
                    && (c.src == m.src || c.src < 0)
                    && (c.dst == m.dst || c.dst < 0)
                {
                    c.src = m.src;
                    c.dst = m.dst;
                    c.call_type = m.call_type;
                    c.cipher = m.cipher;
                    return;
                }
                self.end_call(false);
                self.call = Some(Call {
                    src: m.src,
                    dst: m.dst,
                    call_type: m.call_type,
                    cipher: m.cipher,
                    ran,
                    baud,
                    start_s: self.now(),
                    voice: 0,
                    late: from_sacch,
                });
            }
            msg::VCALL_ASSGN => {
                let d = Decode::new(
                    ID,
                    format!(
                        "NXDN VCALL_ASSGN {} -> {} on channel {}",
                        id_text(m.src),
                        id_text(m.dst),
                        m.channel
                    ),
                )
                .field("type", "grant")
                .field("src", m.src)
                .field("dst", m.dst)
                .field("channel", m.channel);
                self.emit(d);
            }
            msg::TX_REL => {
                if self.sd.is_some() {
                    self.end_data();
                } else {
                    self.end_call(true);
                }
            }
            msg::STAT_REQ => {
                let key = (m.src << 8) ^ (m.dst << 4) ^ m.status;
                if key == self.stat_last.0 && self.now() - self.stat_last.1 < 1.0 {
                    return;
                }
                self.stat_last = (key, self.now());
                let d = Decode::new(
                    ID,
                    format!(
                        "NXDN status {} from {} to {}",
                        m.status,
                        id_text(m.src),
                        id_text(m.dst)
                    ),
                )
                .field("type", "status")
                .field("src", m.src)
                .field("dst", m.dst)
                .field("status", m.status)
                .field("ran", ran);
                self.emit(d);
            }
            msg::SD_HEADER => {
                self.end_data();
                self.sd = Some((m, String::new(), self.now(), baud));
            }
            msg::SD_DATA => {
                let mut done = false;
                if let Some((h, text, _, _)) = &mut self.sd {
                    let at = m.block.max(0) as usize * 8;
                    if at >= text.len() {
                        while text.len() < at {
                            text.push('?');
                        }
                        text.extend(m.text[..m.text_len.min(8)].iter().map(|&c| c as char));
                        done = m.block + 1 >= h.blocks;
                    }
                }
                if done {
                    self.end_data();
                }
            }
            msg::SITE_INFO | msg::SRV_INFO if self.site != Some(m.location) => {
                self.site = Some(m.location);
                let d = Decode::new(
                    ID,
                    format!(
                        "NXDN site: location 0x{:06X} (system {}, site {}), RAN {ran}",
                        m.location,
                        (m.location >> 10) & 0xFFF,
                        m.location & 0x3FF
                    ),
                )
                .field("type", "site")
                .field("location", format!("{:06X}", m.location))
                .field("system", (m.location >> 10) & 0xFFF)
                .field("site", m.location & 0x3FF)
                .field("ran", ran)
                .field("service", format!("{:04X}", m.service));
                self.emit(d);
            }
            _ => {}
        }
    }
}

fn bits_i32(b: &[u8]) -> i32 {
    b.iter().fold(0, |a, &x| (a << 1) | i32::from(x & 1))
}

impl Receiver for NxdnRx {
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            self.n += 1;
            for ci in 0..2 {
                let c = &mut self.ch[ci];
                let y = c.front.push(x);
                c.ring.push(y);
                if let Some(f) = c.tr.step(&c.ring) {
                    let ok = self.decode_frame(ci, f);
                    let c = &mut self.ch[ci];
                    c.bad = if ok { 0 } else { c.bad + 1 };
                    if c.bad >= 3 {
                        c.tr.unlock();
                        c.bad = 0;
                        if self.last_chain == Some(ci) {
                            self.last_chain = None;
                            self.lost();
                        }
                    }
                } else if !c.tr.locked && self.last_chain == Some(ci) {
                    self.last_chain = None;
                    self.lost();
                }
            }
            if self.n.is_multiple_of(4800) {
                if let Some(l) = self.ch[0].front.take_level_db() {
                    self.level_db = l;
                }
                let _ = self.ch[1].front.take_level_db();
            }
        }
        out.decodes.append(&mut self.out);
        if let Some(a) = self.voice.take_audio() {
            append_audio(&mut out.audio, a);
        }
    }
    fn status(&self) -> RxStatus {
        let locked = self.last_chain.is_some();
        let mut text = String::from(match self.last_chain {
            Some(0) => "NXDN48",
            Some(_) => "NXDN96",
            None => "searching",
        });
        if self.ran >= 0 && locked {
            text += &format!(", RAN {}", self.ran);
        }
        if let Some(c) = &self.call {
            text += &format!(", call {} -> {}", id_text(c.src), id_text(c.dst));
        }
        if let Some(m) = self.voice.status() {
            text += &format!(", {m}");
        }
        RxStatus {
            locked,
            level_db: self.level_db,
            snr_db: locked.then_some(self.snr_db),
            text,
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        *self = NxdnRx::new();
    }
}

fn id_text(v: i32) -> String {
    if v < 0 { "?".into() } else { v.to_string() }
}
