// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The dPMR receiver (a port of the state machine of `dpmr_rx.cpp`): search for FS1 / FS2 / FS3 / FS4, then header,
//! payload frames (FS2 or the colour code, CCH, TCH) and the end frame, with a flywheel over damaged syncs. The four
//! AMBE+2 frames of each TCH go to the user's `ambe2` codec plug-in (onair_core::codec) when one is installed.

use super::ID;
use super::proto::*;
use crate::common::ambe72_plugin_frame;
use crate::fsk::{FmFront, Ring, SyncHit, SyncSearch, fit_levels, fit_sync, hard4};
use onair_core::codec::{CallVoice, append_audio};
use onair_core::{Complex32, Decode, Receiver, RxOutput, RxStatus};

const RATE: f64 = 48_000.0;
const SPS: f64 = 20.0;
const UNIT: f32 = 350.0;

#[derive(Clone, Copy, PartialEq, Debug)]
enum Mode {
    Search,
    Header,
    Sync,
    Frame,
    EndWait,
}

#[derive(Clone, Default)]
struct Call {
    src: i64,
    dst: i64,
    call_type: i32,
    comm_mode: i32,
    emergency: bool,
    cc: i32,
    start_s: f64,
    voice: u32,
    late: bool,
}

struct Data {
    src: u32,
    dst: u32,
    packet: bool,
    blocks: i32,
    text: String,
}

pub struct DpmrRx {
    front: FmFront,
    ring: Ring,
    long: SyncSearch,
    short: SyncSearch,
    hits: Vec<SyncHit>,
    mode: Mode,
    /// Header / EndWait: the last sync symbol; Frame: the frame's first symbol; Sync: the expected frame start.
    mark: f64,
    packet_hdr: bool,
    from_search: bool,
    fly: bool,
    frame_idx: i32,
    miss: u32,
    bad: u32,
    g: f32,
    d: f32,
    pol: f32,
    cc: i32,
    id_halves: [i32; 4],
    call: Option<Call>,
    data: Option<Data>,
    n: u64,
    level_db: f32,
    snr: f32,
    decodes: u64,
    out: Vec<Decode>,
    /// The call's voice decoder (codec plug-in `ambe2`).
    voice: CallVoice,
}

/// The audio rate of the dPMR voice (the codec's own rate).
pub const AUDIO_RATE: u32 = 8000;

impl Default for DpmrRx {
    fn default() -> Self {
        Self::new()
    }
}

impl DpmrRx {
    pub fn new() -> DpmrRx {
        DpmrRx {
            front: FmFront::new(RATE, 4500.0, 1500.0, 3000.0),
            ring: Ring::new(15),
            long: SyncSearch::new(&[FS1.to_vec(), FS3.to_vec()], SPS, 0.85),
            short: SyncSearch::new(&[FS2.to_vec()], SPS, 0.9),
            hits: Vec::new(),
            mode: Mode::Search,
            mark: 0.0,
            packet_hdr: false,
            from_search: false,
            fly: false,
            frame_idx: 0,
            miss: 0,
            bad: 0,
            g: UNIT,
            d: 0.0,
            pol: 1.0,
            cc: -1,
            id_halves: [-1; 4],
            call: None,
            data: None,
            n: 0,
            level_db: -200.0,
            snr: 0.0,
            decodes: 0,
            out: Vec::new(),
            voice: CallVoice::new("ambe2", AUDIO_RATE),
        }
    }

    fn now(&self) -> f64 {
        self.n as f64 / RATE
    }
    fn sym(&self, first: f64, k: usize) -> f32 {
        self.ring.interp(first + k as f64 * SPS)
    }
    fn x(&self, first: f64, k: usize) -> f32 {
        (self.sym(first, k) - self.d) / self.g
    }
    fn level_ok(g: f32) -> bool {
        g.abs() > 0.4 * UNIT && g.abs() < 1.8 * UNIT
    }
    /// Pearson correlation of the symbols from `first` with a pattern.
    fn corr(&self, first: f64, p: &[f32]) -> f32 {
        let n = p.len() as f32;
        let v: Vec<f32> = (0..p.len()).map(|k| self.sym(first, k)).collect();
        let mv = v.iter().sum::<f32>() / n;
        let ms = p.iter().sum::<f32>() / n;
        let (mut c, mut a, mut b) = (0.0, 0.0, 0.0);
        for (x, y) in v.iter().zip(p) {
            c += (x - mv) * (y - ms);
            a += (x - mv) * (x - mv);
            b += (y - ms) * (y - ms);
        }
        if a > 0.0 && b > 0.0 {
            c / (a * b).sqrt()
        } else {
            0.0
        }
    }
    fn fit_at(&mut self, first: f64, p: &[f32]) {
        let v: Vec<f32> = (0..p.len()).map(|k| self.sym(first, k)).collect();
        let c = fit_levels(&v, p);
        if Self::level_ok(c.a) && (self.mode == Mode::Search || c.a * self.g > 0.0) {
            if self.mode == Mode::Search {
                self.g = c.a;
                self.d = c.b;
            } else {
                self.g = 0.5 * (self.g + c.a);
                self.d = 0.5 * (self.d + c.b);
            }
        }
    }

    fn emit(&mut self, d: Decode) {
        self.decodes += 1;
        self.out.push(d);
    }

    fn soft(&self, first: f64, nsym: usize) -> (Vec<f32>, f32) {
        let mut s = Vec::with_capacity(2 * nsym);
        let mut mse = 0.0;
        for k in 0..nsym {
            let x = self.x(first, k);
            let e = x - hard4(x) as f32;
            mse += e * e;
            s.push(-x);
            s.push(x.abs() - 2.0);
        }
        (
            s,
            10.0 * (5.0 / (mse / nsym.max(1) as f32).max(1e-4)).log10(),
        )
    }
    fn block_at(&self, first: f64, nsym: usize, nw: usize, info: &mut [u8]) -> (Option<u32>, f32) {
        let (s, snr) = self.soft(first, nsym);
        (block_decode_soft(&s, nw, info), snr)
    }
    fn cc_at(&self, first: f64) -> Option<i32> {
        let v: Vec<f32> = (0..CC_SYM).map(|k| self.x(first, k)).collect();
        let (cc, sc) = cc_decode(&v);
        (sc > 0.6).then_some(cc)
    }
    fn good(&mut self, snr: f32) {
        self.pol = self.g.signum();
        self.snr = if self.snr == 0.0 {
            snr
        } else {
            0.8 * self.snr + 0.2 * snr
        };
    }

    fn search(&mut self) {
        self.hits.clear();
        let mut h = std::mem::take(&mut self.hits);
        self.long.step(&self.ring, true, &mut h);
        let nl = h.len();
        self.short.step(&self.ring, true, &mut h);
        let mut best: Option<(usize, f64, f32, f32)> = None; // kind (0 FS1, 1 FS2, 2 FS3, 3 FS4), pos, |rho|, sign
        for (i, x) in h.iter().enumerate() {
            let is_short = i >= nl;
            let sign = if x.positive { 1.0 } else { -1.0 };
            let (pat, mut kind): (&[f32], usize) = if is_short {
                (&FS2, 1)
            } else if x.pat == 0 {
                (&FS1, 0)
            } else {
                (&FS3, 2)
            };
            let (cal, bad) = fit_sync(&self.ring, x.pos, SPS, pat, sign);
            if !Self::level_ok(cal.a) || bad > usize::from(!is_short) {
                continue;
            }
            // FS4 is FS1 upside down: which one it is follows from the polarity last seen
            let mut s = sign;
            if kind == 0 && sign * self.pol < 0.0 {
                kind = 3;
                s = -sign;
            }
            if best.is_none_or(|b| x.rho.abs() > b.2) {
                best = Some((kind, x.pos, x.rho.abs(), s));
            }
        }
        self.hits = h;
        let Some((kind, e, _, s)) = best else { return };
        let (pat, n): (&[f32], usize) = match kind {
            0 => (&FS1, 24),
            1 => (&FS2, 12),
            2 => (&FS3, 24),
            _ => (&FS4, 24),
        };
        let first = e - (n - 1) as f64 * SPS;
        let pv: Vec<f32> = pat.iter().map(|v| v * s).collect();
        self.fit_at(first, &pv);
        self.fly = false;
        self.miss = 0;
        self.bad = 0;
        match kind {
            0 | 3 => {
                self.packet_hdr = kind == 3;
                self.mark = e;
                self.mode = Mode::Header;
            }
            2 => {
                self.mark = e;
                self.mode = Mode::EndWait;
            }
            _ => {
                self.mark = first;
                self.from_search = true;
                self.frame_idx = 0;
                self.mode = Mode::Frame;
            }
        }
    }

    fn step(&mut self) {
        let last = self.ring.n as f64 - 1.0;
        if last < 64.0 * SPS {
            return;
        }
        match self.mode {
            Mode::Search => self.search(),
            Mode::Header => {
                if last >= self.mark + 132.0 * SPS + 2.0 {
                    let m = self.mark;
                    self.decode_header(m);
                    self.mark += 133.0 * SPS;
                    self.frame_idx = 0;
                    self.from_search = false;
                    self.mode = Mode::Sync;
                }
            }
            Mode::EndWait => {
                if last >= self.mark + 36.0 * SPS + 2.0 {
                    let m = self.mark + SPS;
                    self.decode_end(m);
                    self.mode = Mode::Search;
                    self.long.reset();
                    self.short.reset();
                }
            }
            Mode::Frame => {
                if last >= self.mark + 191.0 * SPS + 2.0 {
                    let (ok, fnum) = self.decode_frame(self.mark);
                    if self.from_search && !ok {
                        self.mode = Mode::Search;
                        return;
                    }
                    self.from_search = false;
                    self.bad = if ok { 0 } else { self.bad + 1 };
                    if self.bad >= 3 {
                        self.lost();
                        self.mode = Mode::Search;
                        return;
                    }
                    self.frame_idx = fnum.filter(|_| ok).unwrap_or(self.frame_idx) + 1;
                    self.mark += 192.0 * SPS;
                    self.mode = Mode::Sync;
                }
            }
            Mode::Sync => {
                let w = SPS / 4.0;
                if last < self.mark + 23.0 * SPS + w + 2.0 {
                    return;
                }
                let even = self.frame_idx % 2 == 0;
                let ccs = cc_symbols(self.cc);
                let p2: Option<&[f32]> = if even {
                    Some(&FS2)
                } else if self.cc >= 0 {
                    Some(&ccs)
                } else {
                    None
                };
                let pol = self.g.signum();
                let (mut b2, mut b3, mut n2, mut n3) = (-2f32, -2f32, self.mark, self.mark);
                let mut s = self.mark - w;
                while s <= self.mark + w {
                    if let Some(p) = p2 {
                        let r = self.corr(s, p) * pol;
                        if r > b2 {
                            b2 = r;
                            n2 = s;
                        }
                    }
                    let r3 = self.corr(s, &FS3) * pol;
                    if r3 > b3 {
                        b3 = r3;
                        n3 = s;
                    }
                    s += 1.0;
                }
                if b3 > 0.75 && b3 >= b2 {
                    let p: Vec<f32> = FS3.iter().map(|v| v * pol).collect();
                    self.fit_at(n3, &p);
                    self.mark = n3 + 23.0 * SPS;
                    self.mode = Mode::EndWait;
                } else if let Some(p) = p2.filter(|_| b2 > 0.6) {
                    let p: Vec<f32> = p.iter().map(|v| v * pol).collect();
                    self.fit_at(n2, &p);
                    self.mark = n2;
                    self.fly = false;
                    self.miss = 0;
                    self.mode = Mode::Frame;
                } else if p2.is_none() {
                    self.fly = false;
                    self.mode = Mode::Frame;
                } else {
                    self.miss += 1;
                    if self.miss <= 2 {
                        self.fly = true;
                        self.mode = Mode::Frame;
                    } else {
                        self.lost();
                        self.mode = Mode::Search;
                        self.long.reset();
                        self.short.reset();
                    }
                }
            }
        }
    }

    fn decode_header(&mut self, e: f64) {
        let mut info = [0u8; 80];
        let mut got: Option<(Header, f32)> = None;
        for flip in 0..2 {
            if flip == 1 {
                self.g = -self.g;
                self.packet_hdr = !self.packet_hdr;
            }
            for part in 0..2 {
                let (f, snr) = self.block_at(e + (1 + 72 * part) as f64 * SPS, 60, 10, &mut info);
                if f.is_some()
                    && let Some(h) = header_parse(&info)
                {
                    got = Some((h, snr));
                    break;
                }
            }
            if got.is_none() {
                // HI1 repeats HI0: both copies' soft values added
                let (mut s0, snr) = self.soft(e + SPS, 60);
                let (s1, _) = self.soft(e + 73.0 * SPS, 60);
                for (a, b) in s0.iter_mut().zip(&s1) {
                    *a += b;
                }
                if block_decode_soft(&s0, 10, &mut info).is_some()
                    && let Some(h) = header_parse(&info)
                {
                    got = Some((h, snr));
                }
            }
            if got.is_some() {
                break;
            }
        }
        if got.is_none() {
            self.g = -self.g;
            self.packet_hdr = !self.packet_hdr;
        }
        if let Some(cc) = self.cc_at(e + 61.0 * SPS) {
            self.cc = cc;
        }
        let Some((h, snr)) = got else { return };
        self.good(snr);
        if h.typ == HDR_STATUS {
            let d = Decode::new(
                ID,
                format!(
                    "dPMR status {} from {} to {} (CC {})",
                    h.extra,
                    id_text(h.own.into()),
                    id_text(h.called.into()),
                    self.cc
                ),
            )
            .field("type", "status")
            .field("src", h.own)
            .field("dst", h.called)
            .field("status", h.extra)
            .field("cc", self.cc);
            self.emit(d);
            return;
        }
        if h.typ != HDR_COMM {
            let d = Decode::new(
                ID,
                format!(
                    "dPMR {} header {} -> {}",
                    hdr_type_name(h.typ),
                    id_text(h.own.into()),
                    id_text(h.called.into())
                ),
            )
            .field("type", hdr_type_name(h.typ))
            .field("src", h.own)
            .field("dst", h.called);
            self.emit(d);
            return;
        }
        if matches!(h.comm_mode, DATA1 | DATA2 | PACKET) {
            self.end_data();
            self.data = Some(Data {
                src: h.own,
                dst: h.called,
                packet: self.packet_hdr || h.comm_mode == PACKET,
                blocks: h.extra,
                text: String::new(),
            });
            return;
        }
        if let Some(c) = &self.call
            && c.src == i64::from(h.own)
            && c.dst == i64::from(h.called)
        {
            return;
        }
        self.start_call(
            h.own.into(),
            h.called.into(),
            h.call_type,
            h.comm_mode,
            h.emergency,
            false,
        );
    }

    fn decode_frame(&mut self, s: f64) -> (bool, Option<i32>) {
        // the decision-directed level over the frame's own symbols
        {
            let v: Vec<f32> = (0..FRAME_SYM).map(|k| self.sym(s, k)).collect();
            let lv: Vec<f32> = v
                .iter()
                .map(|&y| hard4((y - self.d) / self.g) as f32)
                .collect();
            let c = fit_levels(&v, &lv);
            let r = c.a / self.g;
            if r > 0.5 && r < 2.0 {
                self.g = c.a;
                self.d = c.b;
            }
        }
        if (self.frame_idx % 2 == 1 || self.from_search)
            && let Some(cc) = self.cc_at(s)
            && self.frame_idx % 2 == 1
        {
            self.cc = cc;
        }
        let mut info = [0u8; 192];
        let (f, snr) = self.block_at(s + 12.0 * SPS, 36, 6, &mut info);
        let cch = if f.is_some() { cch_parse(&info) } else { None };
        let ok = cch.is_some();
        if let Some(c) = &cch {
            self.good(snr);
            if self.from_search {
                self.frame_idx = c.frame;
            }
        }
        if self.from_search && !ok {
            return (false, None);
        }
        let mode = cch
            .map(|c| c.comm_mode)
            .or(self
                .data
                .as_ref()
                .map(|d| if d.packet { PACKET } else { DATA2 }))
            .or(self.call.as_ref().map(|c| c.comm_mode));
        match mode {
            Some(DATA1 | DATA2 | PACKET) => {
                let (fx, _) = self.block_at(s + 48.0 * SPS, 144, 24, &mut info);
                if fx.is_some()
                    && let Some((blk, txt)) = data_parse(&info)
                    && let Some(d) = &mut self.data
                {
                    let at = blk.max(0) as usize * 21;
                    if at >= d.text.len() {
                        while d.text.len() < at {
                            d.text.push('?');
                        }
                        d.text += &txt;
                    }
                }
            }
            Some(_) => {
                if let Some(c) = &cch
                    && self.call.is_none()
                    && self.from_search
                {
                    self.start_call(-1, -1, c.call_type, c.comm_mode, c.emergency, true);
                }
                if let Some(c) = &cch
                    && self.call.is_some()
                {
                    self.id_halves[(c.frame & 3) as usize] = c.id_part;
                    let hv = self.id_halves;
                    let cc = self.cc;
                    if let Some(call) = &mut self.call {
                        if hv[0] >= 0 && hv[1] >= 0 {
                            call.dst = (i64::from(hv[0]) << 12) | i64::from(hv[1]);
                        }
                        if hv[2] >= 0 && hv[3] >= 0 {
                            call.src = (i64::from(hv[2]) << 12) | i64::from(hv[3]);
                        }
                        if call.cc < 0 {
                            call.cc = cc;
                        }
                    }
                }
                if let Some(call) = &mut self.call
                    && (ok || !self.fly)
                {
                    call.voice += 4;
                    self.tch_voice(s);
                }
            }
            None => {}
        }
        (ok, cch.map(|c| c.frame))
    }

    /// The four AMBE+2 frames of the TCH of the frame at `s`: 144 symbols, hard bits (the first bit of a dibit is 1 below
    /// zero, the second 1 on an outer level), PN9 removed, 72 bits per frame (as the C++ dpmr_rx.cpp).
    fn tch_voice(&mut self, s: f64) {
        let pn = pn9(288);
        let mut air = [0u8; 288];
        for k in 0..144 {
            let l = hard4(self.x(s + 48.0 * SPS, k));
            air[2 * k] = u8::from(l < 0) ^ (pn[2 * k] & 1);
            air[2 * k + 1] = u8::from(l.abs() == 3) ^ (pn[2 * k + 1] & 1);
        }
        for vf in 0..4 {
            let mut vb = [0u8; 72];
            vb.copy_from_slice(&air[72 * vf..72 * vf + 72]);
            if !self.voice.frame(&ambe72_plugin_frame(&vb)) {
                return;
            }
        }
    }

    /// AMBE+2 frames given to the codec plug-in.
    pub fn voice_frames_decoded(&self) -> u64 {
        self.voice.frames()
    }

    fn decode_end(&mut self, first: f64) {
        let mut info = [0u8; 48];
        let (f, snr) = self.block_at(first, 36, 6, &mut info);
        let own = if f.is_some() { end_parse(&info) } else { None };
        if own.is_some() {
            self.good(snr);
        }
        if self.data.is_some() {
            self.end_data();
        } else if self.call.is_some() {
            if let (Some(c), Some(o)) = (&mut self.call, own)
                && c.src < 0
            {
                c.src = o.into();
            }
            self.end_call(true);
        }
    }

    fn start_call(&mut self, src: i64, dst: i64, ct: i32, cm: i32, emer: bool, late: bool) {
        self.end_call(false);
        self.id_halves = [-1; 4];
        self.call = Some(Call {
            src,
            dst,
            call_type: ct,
            comm_mode: cm,
            emergency: emer,
            cc: self.cc,
            start_s: self.now(),
            voice: 0,
            late,
        });
    }
    fn end_call(&mut self, seen: bool) {
        self.voice.end_call();
        if let Some(c) = self.call.take() {
            let dur = self.now() - c.start_s;
            let d = Decode::new(
                ID,
                format!(
                    "dPMR call {} -> {} ({}, CC {}){}, {:.1} s, {} voice frames{}",
                    id_text(c.src),
                    id_text(c.dst),
                    call_type_name(c.call_type),
                    c.cc,
                    if c.emergency { ", EMERGENCY" } else { "" },
                    dur,
                    c.voice,
                    if seen { "" } else { ", signal lost" }
                ),
            )
            .field("type", "call")
            .field("src", c.src)
            .field("dst", c.dst)
            .field("call_type", call_type_name(c.call_type))
            .field("comm_mode", comm_mode_name(c.comm_mode))
            .field("cc", c.cc)
            .field("emergency", c.emergency)
            .field("duration_s", format!("{dur:.2}"))
            .field("voice_frames", c.voice)
            .field("late_entry", c.late)
            .field("end_seen", seen);
            self.emit(d);
        }
    }
    fn end_data(&mut self) {
        if let Some(sd) = self.data.take() {
            let d = Decode::new(
                ID,
                format!(
                    "dPMR {} {} -> {}: {}",
                    if sd.packet {
                        "packet data"
                    } else {
                        "short message"
                    },
                    id_text(sd.src.into()),
                    id_text(sd.dst.into()),
                    sd.text
                ),
            )
            .field("type", if sd.packet { "packet" } else { "message" })
            .field("src", sd.src)
            .field("dst", sd.dst)
            .field("text", sd.text)
            .field("blocks", sd.blocks)
            .field("cc", self.cc);
            self.emit(d);
        }
    }
    fn lost(&mut self) {
        self.end_call(false);
        self.end_data();
    }
}

impl Receiver for DpmrRx {
    fn mode(&self) -> onair_core::ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            let y = self.front.push(x);
            self.ring.push(y);
            self.n += 1;
            self.step();
            if self.n.is_multiple_of(4800)
                && let Some(l) = self.front.take_level_db()
            {
                self.level_db = l;
            }
        }
        out.decodes.append(&mut self.out);
        if let Some(a) = self.voice.take_audio() {
            append_audio(&mut out.audio, a);
        }
    }
    fn status(&self) -> RxStatus {
        let locked = self.mode != Mode::Search;
        let mut text = if locked {
            format!("dPMR, CC {}", self.cc)
        } else {
            "searching".into()
        };
        if let Some(c) = &self.call {
            text += &format!(", call {} -> {}", id_text(c.src), id_text(c.dst));
        }
        if let Some(m) = self.voice.status() {
            text += &format!(", {m}");
        }
        RxStatus {
            locked,
            level_db: self.level_db,
            snr_db: locked.then_some(self.snr),
            text,
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        *self = DpmrRx::new();
    }
}
