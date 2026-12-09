// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The NXDN receiver: one FM front end and one frame tracker per symbol rate (2400 and 4800 symbols/s). The AMBE+2
//! voice frames of clear calls go to the user's `ambe2` codec plug-in (onair_core::codec); encrypted calls are never
//! decoded.

use super::{FRAME_SYM, FSW, ID, PAYLOAD_SYM};
use crate::common::{ambe72_plugin_frame, cstr};
use crate::fsk::{FmFront, FrameAt, Ring, Tracker, fit_levels, hard4};
use onair_core::codec::{CallVoice, append_audio};
use onair_core::{Complex32, Decode, Receiver, RxOutput, RxStatus};
use onair_nxdn::{chan, chan::Ch, lich, msg, msg::Msg};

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

    /// One frame; true when a channel passed its CRC.
    fn decode_frame(&mut self, ci: usize, f: FrameAt) -> bool {
        let c = &mut self.ch[ci];
        let sign = c.tr.sign();
        let baud = c.baud;
        let mut v = [0f32; FRAME_SYM];
        let mut lv = [0f32; FRAME_SYM];
        for k in 0..10 {
            v[k] = c.ring.interp(f.fs - c.sps * (9 - k) as f64);
            lv[k] = FSW[k] * sign;
        }
        for k in 0..PAYLOAD_SYM {
            v[10 + k] = c.ring.interp(f.fs + c.sps * (k + 1) as f64);
        }
        for k in 10..FRAME_SYM {
            lv[k] = hard4(f.cal.level(v[k])) as f32;
        }
        // a decision-directed fit over the whole frame
        let cal = {
            let g = fit_levels(&v, &lv);
            let r = g.a / f.cal.a;
            if r > 0.5 && r < 2.0 { g } else { f.cal }
        };
        c.tr.set_cal(cal);
        let mut pn = [0u8; PAYLOAD_SYM];
        lich::pn9(&mut pn);
        let mut s = [0f32; PAYLOAD_SYM];
        let mut mse = 0.0;
        for k in 0..PAYLOAD_SYM {
            let x = cal.level(v[10 + k]) * sign;
            let e = x - hard4(x) as f32;
            mse += e * e;
            s[k] = if pn[k] != 0 { -x } else { x };
        }
        mse /= PAYLOAD_SYM as f32;
        let snr = 10.0 * (5.0 / mse.max(1e-4)).log10();
        self.frames += 1;
        // LICH (one parity bit: the least reliable symbol is flipped)
        let mut lb = 0u8;
        for &x in &s[..8] {
            lb = (lb << 1) | u8::from(x < 0.0);
        }
        let mut l = lich::decode(lb);
        if l.is_none() {
            let wk = (0..8)
                .min_by(|&a, &b| s[a].abs().total_cmp(&s[b].abs()))
                .unwrap_or(0);
            if s[wk].abs() < 1.0 {
                l = lich::decode(lb ^ (0x80 >> wk));
            }
        }
        let lich_ok = l.is_some();
        let l = match l.or(self.lich_last) {
            Some(l) => l,
            None => return false,
        };
        self.lich_last = Some(l);
        let mut sb = [0f32; 348];
        for k in 0..174 {
            let x = s[8 + k];
            sb[2 * k] = (-x).clamp(-3.0, 3.0);
            sb[2 * k + 1] = (x.abs() - 2.0).clamp(-1.0, 1.0) * 2.0;
        }
        let mut any = false;
        let mut sacch_ok = false;
        let mut voice = 0u32;
        let mut frames: Vec<[u8; 72]> = Vec::new();
        let mut msgs: Vec<(Msg, i32, bool)> = Vec::new();
        if l.rfct == 0 {
            let mut info = [0u8; 155];
            if chan::decode(Ch::Cac, &sb, &mut info).is_some_and(|d| d.ok) {
                any = true;
                let ran = bits_i32(&info[2..8]);
                self.ran = ran;
                let mut m = Msg::default();
                if msg::parse(&info[8..155], &mut m) {
                    msgs.push((m, ran, false));
                }
            }
        } else {
            let mut info = [0u8; 26];
            if chan::decode(Ch::Sacch, &sb[..60], &mut info).is_some_and(|d| d.ok) {
                any = true;
                sacch_ok = true;
                let st = bits_i32(&info[0..2]);
                let ran = bits_i32(&info[2..8]);
                self.ran = ran;
                if l.fct == 2 {
                    let part = (3 - st) as usize;
                    if part == 0 {
                        self.sf_ok = [false; 4];
                    }
                    self.sf[part].copy_from_slice(&info[8..26]);
                    self.sf_ok[part] = true;
                    if part == 3 && self.sf_ok.iter().all(|&o| o) {
                        let mut mb = [0u8; 72];
                        for p in 0..4 {
                            mb[18 * p..18 * p + 18].copy_from_slice(&self.sf[p]);
                        }
                        let mut m = Msg::default();
                        if msg::parse(&mb, &mut m) {
                            msgs.push((m, ran, true));
                        }
                        self.sf_ok = [false; 4];
                    }
                }
            } else {
                self.sf_ok = [false; 4];
            }
            for h in 0..2 {
                let hb = &sb[60 + 144 * h..60 + 144 * (h + 1)];
                let facch = l.opt == 0 || (l.opt == 1 && h == 0) || (l.opt == 2 && h == 1);
                if facch {
                    let mut fi = [0u8; 80];
                    if chan::decode(Ch::Facch1, hb, &mut fi).is_some_and(|d| d.ok) {
                        any = true;
                        let mut m = Msg::default();
                        if msg::parse(&fi, &mut m) {
                            msgs.push((m, self.ran, false));
                        }
                    }
                } else {
                    voice += 2;
                    // two AMBE+2 frames of 72 bits in the half (as the C++ nxdn_rx.cpp: a bit is 1 when its soft value is > 0)
                    for vf in 0..2 {
                        let mut vb = [0u8; 72];
                        for (i, b) in vb.iter_mut().enumerate() {
                            *b = u8::from(hb[72 * vf + i] > 0.0);
                        }
                        frames.push(vb);
                    }
                }
            }
        }
        for (m, ran, sf) in msgs {
            self.on_msg(m, baud, ran, sf);
        }
        // voice only from frames that are surely ours
        let sure = sacch_ok && lich_ok && !f.fly;
        if voice > 0
            && (sure
                || (self.call.is_some() && self.last_chain == Some(ci) && (sacch_ok || lich_ok)))
        {
            if self.call.is_none() {
                self.call = Some(Call {
                    src: -1,
                    dst: -1,
                    call_type: 1,
                    ran: self.ran,
                    baud,
                    start_s: self.now(),
                    late: true,
                    ..Call::default()
                });
            }
            if let Some(c) = &mut self.call {
                c.voice += voice;
            }
            // an encrypted call (cipher type not 0) is never decoded
            if self.call.as_ref().is_some_and(|c| c.cipher == 0) {
                for vb in &frames {
                    if !self.voice.frame(&ambe72_plugin_frame(vb)) {
                        break;
                    }
                }
            }
        }
        if any {
            self.last_chain = Some(ci);
            self.snr_db = if self.snr_db == 0.0 {
                snr
            } else {
                0.8 * self.snr_db + 0.2 * snr
            };
        }
        any
    }
}

fn bits_i32(b: &[u8]) -> i32 {
    b.iter().fold(0, |a, &x| (a << 1) | i32::from(x & 1))
}

impl Receiver for NxdnRx {
    fn mode(&self) -> onair_core::ModeId {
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
