// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The TETRAPOL receiver (a port of `tetrapol_rx.cpp`): GMSK discriminator at 64 kHz with a slow frequency control, an early-late
//! symbol loop, frame sync on three frame headers in a row with automatic polarity, the scrambling constant and the band coding
//! found by the frame CRCs, then data blocks, HDLC, signalling and the calls of a traffic channel. Voice frames are counted and
//! never decoded; an encrypted call is only reported as encrypted.

use super::ID;
use super::codec::*;
use super::link::*;
use crate::common::clean;
use onair_core::{Complex32, Decode, Error, Param, Receiver, Result, RxOutput, RxStatus, TableOut};
use std::collections::{HashSet, VecDeque};
use std::f64::consts::PI;

const RATE: f64 = 64_000.0;
const SPS: usize = 8;
const FIR_TAPS: usize = 31;
const VOICE_MAX_ERR: i32 = 6;
const DATA_MAX_ERR: i32 = 20;
const VOICE_MAX_ERR_SEARCH: i32 = 3;
const DATA_MAX_ERR_SEARCH: i32 = 10;
const CANDIDATE_FRAMES: u32 = 12;
const LOST_FRAMES: u32 = 25;
const PENDING_MAX: usize = 50;
const CALL_END_S: f64 = 1.0;
const PENDING_KEY_S: f64 = 3.0;

fn frame_good(f: &Frame, search: bool) -> bool {
    if !f.ok {
        return false;
    }
    let lim = match (f.typ == VOICE, search) {
        (true, true) => VOICE_MAX_ERR_SEARCH,
        (true, false) => VOICE_MAX_ERR,
        (false, true) => DATA_MAX_ERR_SEARCH,
        (false, false) => DATA_MAX_ERR,
    };
    f.metric <= lim
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Verdict {
    Unknown,
    Clear,
    Encrypted,
}

fn verdict_text(v: Verdict) -> &'static str {
    match v {
        Verdict::Clear => "clear",
        Verdict::Encrypted => "encrypted, not decoded",
        Verdict::Unknown => "encryption state unknown",
    }
}

/// Follows the encryption state of the call on a traffic channel (`CallGate` of `tetrapol_voice.cpp`).
struct CallGate {
    active: bool,
    verdict: Verdict,
    last: f64,
    pending_key: i32,
    pending_at: f64,
    ended: bool,
    chan_key: i32,
}

impl Default for CallGate {
    fn default() -> Self {
        CallGate {
            active: false,
            verdict: Verdict::Unknown,
            last: -1e9,
            pending_key: -2,
            pending_at: -1e9,
            ended: false,
            chan_key: -1,
        }
    }
}

impl CallGate {
    fn on_signal(&mut self, s: &CallSignal, now: f64) {
        if s.kind == CallKind::CallEnd {
            if self.active {
                self.ended = true;
            }
            self.active = false;
            self.verdict = Verdict::Unknown;
            self.pending_key = -2;
            return;
        }
        if s.kind != CallKind::CallStart && s.kind != CallKind::CallConnect {
            return;
        }
        if self.active {
            if s.key_ref >= 0 {
                if !key_ref_clear(s.key_ref) {
                    self.verdict = Verdict::Encrypted;
                } else if self.verdict == Verdict::Unknown {
                    self.verdict = Verdict::Clear;
                }
            }
            return;
        }
        if s.key_ref >= 0 || self.pending_key == -2 || now - self.pending_at > PENDING_KEY_S {
            self.pending_key = s.key_ref;
        }
        self.pending_at = now;
    }
    fn on_voice(&mut self, now: f64) -> (Verdict, bool) {
        let mut started = false;
        if self.active && now - self.last > CALL_END_S {
            self.active = false;
        }
        if !self.active {
            self.active = true;
            started = true;
            self.verdict = Verdict::Unknown;
            if self.pending_key >= 0 && now - self.pending_at <= PENDING_KEY_S {
                self.verdict = if key_ref_clear(self.pending_key) {
                    Verdict::Clear
                } else {
                    Verdict::Encrypted
                };
            }
            self.pending_key = -2;
        }
        if self.chan_key >= 0 {
            if !key_ref_clear(self.chan_key) {
                self.verdict = Verdict::Encrypted;
            } else if self.verdict == Verdict::Unknown {
                self.verdict = Verdict::Clear;
            }
        }
        self.last = now;
        (self.verdict, started)
    }
    fn tick(&mut self, now: f64) -> bool {
        if self.ended {
            self.ended = false;
            return true;
        }
        if self.active && now - self.last > CALL_END_S {
            self.active = false;
            self.verdict = Verdict::Unknown;
            return true;
        }
        false
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Chan {
    Sdch,
    Bch,
    Pch,
    Rch,
    Vch,
}

fn chan_name(c: Chan, traffic: bool) -> &'static str {
    match c {
        Chan::Bch => "BCH",
        Chan::Pch => "PCH",
        Chan::Rch => "RCH",
        Chan::Vch => "VCH",
        Chan::Sdch => {
            if traffic {
                "SCH"
            } else {
                "SDCH"
            }
        }
    }
}

struct Activation {
    group: i32,
    channel: i32,
    d_scramble: i32,
    key_ref: i32,
    last_s: f64,
}

struct Call {
    start_s: f64,
    last_s: f64,
    group: i32,
    talker: String,
    verdict: Verdict,
    voice: u32,
    damaged: u32,
}

pub struct TetrapolRx {
    // front end
    rot: Complex32,
    afc_acc: f64,
    afc_w: f64,
    afc_cnt: u32,
    fir: Vec<f32>,
    fir_buf: Vec<Complex32>,
    fir_pos: usize,
    prev: Complex32,
    dc: f64,
    dc_n: u32,
    dq: Vec<f32>,
    tsym: f64,
    soft_abs: f32,
    soft_var: f32,
    pow_acc: f64,
    pow_n: u32,
    level_db: f32,
    n: u64,
    // bits and frames
    raw: Vec<u8>,
    rel: Vec<f32>,
    scan: usize,
    sync: u8,
    frame_at: usize,
    invert: bool,
    cand_frames: u32,
    misses: u32,
    lost_run: u32,
    band: i32,
    scr: i32,
    stat: [[i32; 128]; 2],
    pending: VecDeque<([u8; DATA_BITS], [f32; DATA_BITS])>,
    pol_mode: u8,
    band_mode: i32,
    asm_main: BlockAssembler,
    asm_vch: BlockAssembler,
    asm_bch: BlockAssembler,
    asm_pch: BlockAssembler,
    asm_rch: BlockAssembler,
    sfn: i32,
    mux_type: i32,
    saw_voice: bool,
    traffic: bool,
    // what was heard
    gate: CallGate,
    call: Option<Call>,
    talker: String,
    talker_s: f64,
    cell: Option<SysInfo>,
    activations: Vec<Activation>,
    seen: HashSet<String>,
    frames_ok: u64,
    frames_bad: u64,
    voice_frames: u64,
    decodes: u64,
    last_table_s: f64,
    out: Vec<Decode>,
}

impl Default for TetrapolRx {
    fn default() -> Self {
        Self::new()
    }
}

fn design_fir() -> Vec<f32> {
    let fc = 5800.0 / RATE;
    let mut v = vec![0f64; FIR_TAPS];
    for (i, t) in v.iter_mut().enumerate() {
        let m = i as f64 - (FIR_TAPS - 1) as f64 / 2.0;
        let s = if m == 0.0 {
            2.0 * fc
        } else {
            (2.0 * PI * fc * m).sin() / (PI * m)
        };
        let w = 0.54 - 0.46 * (2.0 * PI * i as f64 / (FIR_TAPS - 1) as f64).cos();
        *t = s * w;
    }
    let sum: f64 = v.iter().sum();
    v.iter().map(|x| (x / sum) as f32).collect()
}

impl TetrapolRx {
    pub fn new() -> TetrapolRx {
        TetrapolRx {
            rot: Complex32::new(1.0, 0.0),
            afc_acc: 0.0,
            afc_w: 0.0,
            afc_cnt: 0,
            fir: design_fir(),
            fir_buf: vec![Complex32::new(0.0, 0.0); FIR_TAPS],
            fir_pos: 0,
            prev: Complex32::new(0.0, 0.0),
            dc: 0.0,
            dc_n: 0,
            dq: Vec::new(),
            tsym: SPS as f64,
            soft_abs: 0.0,
            soft_var: 0.0,
            pow_acc: 0.0,
            pow_n: 0,
            level_db: -200.0,
            n: 0,
            raw: Vec::new(),
            rel: Vec::new(),
            scan: 0,
            sync: 0,
            frame_at: 0,
            invert: false,
            cand_frames: 0,
            misses: 0,
            lost_run: 0,
            band: 0,
            scr: -1,
            stat: [[0; 128]; 2],
            pending: VecDeque::new(),
            pol_mode: 0,
            band_mode: 0,
            asm_main: BlockAssembler::default(),
            asm_vch: BlockAssembler::default(),
            asm_bch: BlockAssembler::default(),
            asm_pch: BlockAssembler::default(),
            asm_rch: BlockAssembler::default(),
            sfn: -1,
            mux_type: 0,
            saw_voice: false,
            traffic: false,
            gate: CallGate::default(),
            call: None,
            talker: String::new(),
            talker_s: -1e9,
            cell: None,
            activations: Vec::new(),
            seen: HashSet::new(),
            frames_ok: 0,
            frames_bad: 0,
            voice_frames: 0,
            decodes: 0,
            last_table_s: -1.0,
            out: Vec::new(),
        }
    }

    fn now(&self) -> f64 {
        self.n as f64 / RATE
    }
    fn emit(&mut self, d: Decode) {
        self.decodes += 1;
        self.out.push(d);
    }

    /// A message heard on a channel: one decode the first time its text is seen.
    fn add_msg(&mut self, ch: Chan, text: String) {
        if text.is_empty() {
            return;
        }
        let cn = chan_name(ch, self.traffic);
        let key = format!("{cn}|{text}");
        if self.seen.contains(&key) {
            return;
        }
        if self.seen.len() >= 512 {
            self.seen.clear();
        }
        self.seen.insert(key);
        let d = Decode::new(ID, format!("TETRAPOL {cn}: {text}"))
            .field("type", "message")
            .field("channel", cn);
        self.emit(d);
    }

    fn on_sysinfo(&mut self, s: SysInfo) {
        let fresh = self.cell.is_none_or(|c| {
            c.country != s.country
                || c.system_id != s.system_id
                || c.bs_id != s.bs_id
                || c.loc_area != s.loc_area
                || c.disconnected != s.disconnected
        });
        if !s.disconnected {
            self.mux_type = s.mux_type();
        }
        self.cell = Some(s);
        if !fresh {
            return;
        }
        let d = if s.disconnected {
            Decode::new(
                ID,
                format!(
                    "TETRAPOL D_SYSTEM_INFO (cell disconnected) BN {} channel {} scramble {}",
                    s.bn_id, s.channel_id, self.scr
                ),
            )
            .field("type", "system_info")
            .field("disconnected", true)
            .field("bn", s.bn_id)
            .field("channel", s.channel_id)
        } else {
            Decode::new(
                ID,
                format!(
                    "TETRAPOL D_SYSTEM_INFO country {} system {} BN {} cell {} (RSW {}) LA {} scramble {}",
                    s.country, s.system_id, s.bn_id, s.bs_id, s.rsw_id, s.loc_area, self.scr
                ),
            )
            .field("type", "system_info")
            .field("disconnected", false)
            .field("country", s.country)
            .field("system", s.system_id)
            .field("bn", s.bn_id)
            .field("cell", s.bs_id)
            .field("rsw", s.rsw_id)
            .field("la", s.loc_area)
        };
        let d = d
            .field("scramble", self.scr)
            .field("band", if self.band == UHF { "UHF" } else { "VHF" });
        self.emit(d);
    }

    fn on_activation(&mut self, s: &CallSignal) {
        let now = self.now();
        if let Some(a) = self.activations.iter_mut().find(|a| {
            a.group == s.group_id && a.channel == s.channel_id && a.d_scramble == s.d_scramble
        }) {
            a.key_ref = s.key_ref;
            a.last_s = now;
            return;
        }
        if self.activations.len() >= 64 {
            self.activations.remove(0);
        }
        self.activations.push(Activation {
            group: s.group_id,
            channel: s.channel_id,
            d_scramble: s.d_scramble,
            key_ref: s.key_ref,
            last_s: now,
        });
        let clear = key_ref_clear(s.key_ref);
        let d = Decode::new(
            ID,
            format!(
                "TETRAPOL group {} call on channel {} (D scramble {}): {}",
                s.group_id,
                s.channel_id,
                s.d_scramble,
                if clear {
                    "clear"
                } else {
                    "encrypted, never decoded"
                }
            ),
        )
        .field("type", "group_activation")
        .field("group", s.group_id)
        .field("channel", s.channel_id)
        .field("d_scramble", s.d_scramble)
        .field("key_ref", format!("0x{:02x}", s.key_ref))
        .field("encrypted", !clear);
        self.emit(d);
    }

    fn on_tsdu(&mut self, t: &[u8], ch: Chan) {
        if let Some(si) = parse_sys_info(t) {
            self.on_sysinfo(si);
            return;
        }
        if let Some(cs) = parse_call_signal(t)
            && cs.kind == CallKind::GroupActivation
        {
            self.on_activation(&cs);
            return;
        }
        let (text, _) = describe_tsdu(t);
        self.add_msg(ch, text);
        if let Some(cs) = parse_call_signal(t) {
            let now = self.now();
            self.gate.on_signal(&cs, now);
            if cs.kind != CallKind::CallEnd
                && self.gate.active
                && let Some(c) = self.call.as_mut()
            {
                c.verdict = self.gate.verdict;
            }
        }
    }

    fn on_block(&mut self, bytes: &[u8], ch: Chan) {
        match ch {
            Chan::Pch => {
                let t = describe_pch(bytes);
                self.add_msg(ch, t);
                return;
            }
            Chan::Rch => {
                if let Some(t) = describe_rch(bytes) {
                    self.add_msg(ch, t);
                }
                return;
            }
            _ => {}
        }
        let Some(h) = parse_hdlc(bytes) else { return };
        if h.cmd == CMD_UI_VCH {
            self.add_msg(Chan::Vch, describe_vch(&h.info));
            return;
        }
        if h.cmd == CMD_UI_CD {
            let (text, who) = describe_cd(&h.info);
            self.add_msg(Chan::Vch, text);
            if let Some(w) = who {
                self.talker = w.clone();
                self.talker_s = self.now();
                if let Some(c) = self.call.as_mut() {
                    c.talker = w;
                }
            }
            return;
        }
        let Some(t) = tsdu_of(&h) else { return };
        if (ch == Chan::Bch || self.sfn < 0)
            && bytes.len() == 24
            && let Some(si) = parse_sys_info(&t)
            && !si.disconnected
        {
            self.sfn = 100 * si.bch + 3;
            self.on_tsdu(&t, Chan::Bch);
            return;
        }
        self.on_tsdu(&t, ch);
    }

    fn end_call(&mut self) {
        let Some(c) = self.call.take() else { return };
        let dur = (c.last_s - c.start_s).max(0.0) + 0.02;
        let mut s = format!(
            "TETRAPOL call on scramble {}: {}, {} voice frames, {:.1} s",
            self.scr,
            verdict_text(c.verdict),
            c.voice,
            dur
        );
        if c.group >= 0 {
            s += &format!(", group {}", c.group);
        }
        if !c.talker.is_empty() {
            s += &format!(", talking party {}", c.talker);
        }
        let d = Decode::new(ID, s)
            .field("type", "call")
            .field("verdict", verdict_text(c.verdict))
            .field("encrypted", c.verdict == Verdict::Encrypted)
            .field("voice_frames", c.voice)
            .field("damaged_frames", c.damaged)
            .field("group", c.group)
            .field("talker", c.talker)
            .field("scramble", self.scr)
            .field("duration_s", format!("{dur:.2}"));
        self.emit(d);
    }

    fn on_voice(&mut self, damaged: bool) {
        self.voice_frames += 1;
        let now = self.now();
        let scr = self.scr;
        let ann = self
            .activations
            .iter()
            .rev()
            .find(|a| a.d_scramble == scr && scr > 0);
        let usable =
            ann.filter(|a| a.key_ref >= 0 && (!key_ref_clear(a.key_ref) || now - a.last_s <= 30.0));
        self.gate.chan_key = usable.map_or(-1, |a| a.key_ref);
        let group = ann.map_or(-1, |a| a.group);
        let (verdict, started) = self.gate.on_voice(now);
        if started || self.call.is_none() {
            self.end_call();
            let talker = if now - self.talker_s <= 2.0 {
                self.talker.clone()
            } else {
                String::new()
            };
            self.call = Some(Call {
                start_s: now,
                last_s: now,
                group,
                talker,
                verdict,
                voice: 0,
                damaged: 0,
            });
        }
        if let Some(c) = self.call.as_mut() {
            c.verdict = verdict;
            c.last_s = now;
            c.voice += 1;
            c.damaged += u32::from(damaged);
        }
    }

    fn route(&self, f: Option<&Frame>) -> Chan {
        if self.sfn >= 0 {
            let m = self.sfn % 100;
            if m <= 3 {
                return Chan::Bch;
            }
            if m == 98 || m == 99 || (self.mux_type == 1 && (m == 48 || m == 49)) {
                return Chan::Pch;
            }
            if m % 25 == 14 {
                return Chan::Rch;
            }
            return Chan::Sdch;
        }
        if self.saw_voice && f.is_some_and(|f| f.data.asb[0] == 1) {
            return Chan::Vch;
        }
        Chan::Sdch
    }

    fn assembler(&mut self, ch: Chan) -> &mut BlockAssembler {
        match ch {
            Chan::Bch => &mut self.asm_bch,
            Chan::Pch => &mut self.asm_pch,
            Chan::Rch => &mut self.asm_rch,
            Chan::Vch => &mut self.asm_vch,
            Chan::Sdch => &mut self.asm_main,
        }
    }

    fn dispatch(&mut self, f: Option<Frame>) {
        if self.sfn >= 0 {
            self.sfn = (self.sfn + 1) % 200;
        }
        if let Some(f) = f.filter(|f| frame_good(f, false)) {
            self.lost_run = 0;
            self.frames_ok += 1;
            if f.typ == VOICE && self.sfn >= 0 {
                // a control channel carries no voice: a voice frame here is a false CRC-3 match
                self.frames_bad += 1;
                return;
            }
            if f.typ == VOICE {
                if !self.saw_voice {
                    self.saw_voice = true;
                    if self.sfn < 0 {
                        self.traffic = true;
                    }
                }
                self.on_voice(false);
                return;
            }
            let ch = self.route(Some(&f));
            if let Some(bytes) = self.assembler(ch).push(&f.data, true) {
                self.on_block(&bytes, ch);
            }
            return;
        }
        self.frames_bad += 1;
        self.lost_run += 1;
        let ch = self.route(None);
        let _ = self.assembler(ch).push(&DataFrame::default(), false);
        if self.gate.active {
            self.on_voice(true);
        }
    }

    fn detect(&mut self, bits: &[u8; DATA_BITS], rel: &[f32; DATA_BITS]) {
        for b in 0..2 {
            let bd = if b == 0 { UHF } else { VHF };
            if self.band_mode != 0 && self.band_mode != bd {
                continue;
            }
            for s in 0..128 {
                let good = decode_frame(bits, bd, s as i32, -1, Some(rel))
                    .is_some_and(|f| frame_good(&f, true));
                if good {
                    self.stat[b][s] += 2;
                } else if self.stat[b][s] > 0 {
                    self.stat[b][s] -= 1;
                }
            }
        }
        let (mut bb, mut bs, mut best, mut second) = (0, 0, -1, -1);
        for b in 0..2 {
            for s in 0..128 {
                let v = self.stat[b][s];
                if v > best {
                    second = best;
                    best = v;
                    bb = b;
                    bs = s;
                } else if v > second {
                    second = v;
                }
            }
        }
        if best >= 4 && best >= second + 4 {
            self.band = if bb == 0 { UHF } else { VHF };
            self.scr = bs as i32;
            self.stat = [[0; 128]; 2];
        }
    }

    fn on_frame(&mut self, at: usize) {
        let raw = &self.raw[at..at + FRAME_BITS];
        let bits = frame_bits152(raw, self.invert);
        let mut rel = [0f32; DATA_BITS];
        rel.copy_from_slice(&self.rel[at + HDR_BITS..at + FRAME_BITS]);
        if self.sync == 1 {
            self.cand_frames += 1;
            self.detect(&bits, &rel);
            if self.scr >= 0 {
                self.sync = 2;
            } else if self.cand_frames >= CANDIDATE_FRAMES {
                self.lose_sync();
                return;
            }
        } else if self.scr < 0 {
            self.detect(&bits, &rel);
        }
        if self.scr < 0 {
            self.pending.push_back((bits, rel));
            if self.pending.len() > PENDING_MAX {
                self.pending.pop_front();
            }
            return;
        }
        while let Some((b, r)) = self.pending.pop_front() {
            let f = decode_frame(&b, self.band, self.scr, -1, Some(&r));
            self.dispatch(f);
        }
        let f = decode_frame(&bits, self.band, self.scr, -1, Some(&rel));
        self.dispatch(f);
        if self.lost_run >= LOST_FRAMES {
            self.scr = -1;
            self.lost_run = 0;
            self.sfn = -1;
            self.saw_voice = false;
            self.stat = [[0; 128]; 2];
        }
    }

    fn lose_sync(&mut self) {
        self.sync = 0;
        self.scan = self.frame_at + 1;
        self.scr = -1;
        self.pending.clear();
        self.asm_main.reset();
        self.asm_vch.reset();
        self.asm_bch.reset();
        self.asm_pch.reset();
        self.asm_rch.reset();
        self.sfn = -1;
        self.saw_voice = false;
        self.stat = [[0; 128]; 2];
    }

    fn frames(&mut self) {
        const F: usize = FRAME_BITS;
        loop {
            if self.sync == 0 {
                if self.raw.len() < self.scan + 3 * F + 8 {
                    break;
                }
                let mut found = false;
                for k in 0..2 {
                    let inv = k == 1;
                    if (self.pol_mode == 1 && inv) || (self.pol_mode == 2 && !inv) {
                        continue;
                    }
                    let s = self.scan;
                    let e = sync_errors(&self.raw[s..], inv)
                        + sync_errors(&self.raw[s + F..], inv)
                        + sync_errors(&self.raw[s + 2 * F..], inv);
                    if e <= 1 {
                        found = true;
                        self.invert = inv;
                        break;
                    }
                }
                if !found {
                    self.scan += 1;
                    continue;
                }
                self.sync = 1;
                self.frame_at = self.scan;
                self.cand_frames = 0;
                self.misses = 0;
                self.scr = -1;
                self.stat = [[0; 128]; 2];
                continue;
            }
            if self.raw.len() < self.frame_at + F + 8 {
                break;
            }
            let mut e = sync_errors(&self.raw[self.frame_at..], self.invert);
            if e > 1 {
                'look: for d in 1..=2usize {
                    for at in [self.frame_at.checked_sub(d), Some(self.frame_at + d)]
                        .into_iter()
                        .flatten()
                    {
                        if sync_errors(&self.raw[at..], self.invert) == 0 {
                            self.frame_at = at;
                            e = 0;
                            break 'look;
                        }
                    }
                }
            }
            if e > 1 {
                self.misses += 1;
                if self.misses >= 6 {
                    self.lose_sync();
                    continue;
                }
            } else if self.misses > 0 {
                self.misses -= 1;
            }
            self.on_frame(self.frame_at);
            if self.sync == 0 {
                continue;
            }
            self.frame_at += F;
        }
        let keep = if self.sync == 0 {
            self.scan
        } else {
            self.frame_at.saturating_sub(4)
        };
        if keep > 4096 {
            self.raw.drain(..keep);
            self.rel.drain(..keep);
            if self.sync == 0 {
                self.scan -= keep;
                self.frame_at = 0;
            } else {
                self.frame_at -= keep;
            }
        }
    }

    fn symbols(&mut self) {
        let soft = |dq: &[f32], c: f64| -> f32 {
            let i0 = (c.round() as i64 - (SPS / 2) as i64).max(0) as usize;
            dq[i0..(i0 + SPS).min(dq.len())].iter().sum()
        };
        let mut new_bits = false;
        while self.tsym + (SPS / 2) as f64 + 3.0 < self.dq.len() as f64 {
            if self.tsym < (SPS / 2) as f64 + 3.0 {
                self.tsym += SPS as f64;
                continue;
            }
            let s = soft(&self.dq, self.tsym);
            let (ae, al) = (
                soft(&self.dq, self.tsym - 2.0).abs(),
                soft(&self.dq, self.tsym + 2.0).abs(),
            );
            let mut err = (al - ae) / (ae + al + 1e-9);
            if !err.is_finite() {
                err = 0.0;
            }
            self.raw.push(u8::from(s < 0.0));
            let a = if s.is_finite() { s.abs() } else { 0.0 };
            self.rel.push(a);
            self.soft_abs += 0.002 * (a - self.soft_abs);
            self.soft_var += 0.002 * ((a - self.soft_abs) * (a - self.soft_abs) - self.soft_var);
            self.tsym += SPS as f64 + 0.4 * f64::from(err);
            new_bits = true;
        }
        let drop = self.tsym as i64 - (SPS * 2) as i64;
        if drop > 4096 {
            self.dq.drain(..drop as usize);
            self.tsym -= drop as f64;
        }
        if new_bits {
            self.frames();
        }
    }

    fn front(&mut self, x: Complex32) {
        let x = clean(x);
        self.pow_acc += f64::from(x.norm_sqr());
        self.pow_n += 1;
        let w = -self.afc_w;
        let y = x * self.rot;
        self.rot *= Complex32::new(w.cos() as f32, w.sin() as f32);
        self.fir_buf[self.fir_pos] = y;
        self.fir_pos = (self.fir_pos + 1) % FIR_TAPS;
        let mut z = Complex32::new(0.0, 0.0);
        for k in 0..FIR_TAPS {
            z += self.fir_buf[(self.fir_pos + k) % FIR_TAPS] * self.fir[k];
        }
        let first = self.prev == Complex32::new(0.0, 0.0);
        let p = z * self.prev.conj();
        self.prev = z;
        if first {
            return;
        }
        let d = if p.norm_sqr() > 0.0 && p.re.is_finite() && p.im.is_finite() {
            f64::from(p.im.atan2(p.re))
        } else {
            0.0
        };
        if self.dc_n < 8000 {
            self.dc_n += 1;
        }
        self.dc += (d - self.dc) / f64::from(self.dc_n);
        self.dq.push((d - self.dc) as f32);
        self.afc_acc += 0.002 * (d - self.afc_acc);
        self.afc_cnt += 1;
        if self.afc_cnt >= 64 {
            self.afc_cnt = 0;
            let db = 2.0 * PI * 1000.0 / RATE;
            let e = if self.afc_acc > db {
                self.afc_acc - db
            } else if self.afc_acc < -db {
                self.afc_acc + db
            } else {
                0.0
            };
            let lim = 2.0 * PI * 7000.0 / RATE;
            self.afc_w = (self.afc_w + 0.02 * e).clamp(-lim, lim);
            let r = self.rot.norm();
            if r > 0.0 && r.is_finite() {
                self.rot /= r;
            } else {
                self.rot = Complex32::new(1.0, 0.0);
            }
        }
    }

    fn table(&self) -> TableOut {
        let rows = self
            .activations
            .iter()
            .map(|a| {
                vec![
                    a.group.to_string(),
                    a.channel.to_string(),
                    a.d_scramble.to_string(),
                    if key_ref_clear(a.key_ref) {
                        "clear".into()
                    } else {
                        "encrypted".into()
                    },
                ]
            })
            .collect();
        TableOut {
            key: "activations".into(),
            title: "TETRAPOL group calls".into(),
            columns: ["Group", "Channel", "D scramble", "State"]
                .map(String::from)
                .to_vec(),
            rows,
        }
    }
}

impl Receiver for TetrapolRx {
    fn mode(&self) -> onair_core::ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            self.n += 1;
            self.front(x);
            self.symbols();
            if self.n.is_multiple_of(640) {
                let now = self.now();
                if self.gate.tick(now) {
                    self.end_call();
                }
                if self.pow_n > 0 {
                    let p = self.pow_acc / f64::from(self.pow_n);
                    self.level_db = if p > 1e-20 {
                        (10.0 * p.log10()) as f32
                    } else {
                        -200.0
                    };
                    self.pow_acc = 0.0;
                    self.pow_n = 0;
                }
            }
        }
        out.decodes.append(&mut self.out);
        if self.now() - self.last_table_s >= 1.0 && !self.activations.is_empty() {
            self.last_table_s = self.now();
            out.tables.push(self.table());
        }
    }
    fn status(&self) -> RxStatus {
        let locked = self.scr >= 0;
        let mut text = match (self.sync, locked) {
            (0, _) => "searching".to_string(),
            (_, false) => "frames found, looking for the scrambling constant".to_string(),
            _ => format!(
                "{} channel, {} coding, scramble {}, {} polarity",
                if self.sfn >= 0 {
                    "control"
                } else if self.traffic {
                    "traffic"
                } else {
                    "a"
                },
                if self.band == UHF { "UHF" } else { "VHF" },
                self.scr,
                if self.invert { "inverted" } else { "normal" }
            ),
        };
        text += &format!(
            ", {} frames ok, {} bad, {} voice frames",
            self.frames_ok, self.frames_bad, self.voice_frames
        );
        let snr = (self.soft_var > 0.0).then(|| {
            (10.0
                * f64::from(self.soft_abs * self.soft_abs / self.soft_var)
                    .max(1e-6)
                    .log10()) as f32
        });
        RxStatus {
            locked,
            level_db: self.level_db,
            snr_db: snr,
            text,
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        let (p, b) = (self.pol_mode, self.band_mode);
        *self = TetrapolRx::new();
        self.pol_mode = p;
        self.band_mode = b;
    }
    fn params(&self) -> Vec<Param> {
        vec![
            Param::choice(
                "polarity",
                "Polarity",
                ["auto", "normal", "inverted"][usize::from(self.pol_mode)],
                &["auto", "normal", "inverted"],
            ),
            Param::choice(
                "coding",
                "Frame coding",
                match self.band_mode {
                    UHF => "UHF",
                    VHF => "VHF",
                    _ => "auto",
                },
                &["auto", "UHF", "VHF"],
            ),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match (key, value) {
            ("polarity", "auto") => self.pol_mode = 0,
            ("polarity", "normal") => self.pol_mode = 1,
            ("polarity", "inverted") => self.pol_mode = 2,
            ("coding", "auto") => self.band_mode = 0,
            ("coding", "UHF") => self.band_mode = UHF,
            ("coding", "VHF") => self.band_mode = VHF,
            ("polarity" | "coding", _) => {
                return Err(Error::Format(format!(
                    "\"{value}\": not one of the choices"
                )));
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        Ok(())
    }
}
