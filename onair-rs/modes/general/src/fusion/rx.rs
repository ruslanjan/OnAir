// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Yaesu System Fusion receiver (port of `core/src/fusion/fusion_rx.cpp`): channel filter, FM discriminator, a short triangular
//! smoothing, frame sync search (either polarity), level and offset fitted on the sync and then the whole frame, soft FICH and
//! DCH decoding, callsigns (CSD1..3) of V/D mode 1 and 2, data FR and voice FR, the slow data (text and the GPS block), call mode,
//! routing and squelch code. One decode per transmission. Voice goes to the user's codec plug-ins (onair_core::codec), as the
//! C++ app: a V/D mode 1 frame (9 bytes, the 72 bit AMBE+2 frame of DMR and NXDN) to `ambe2` when it is installed, else and
//! every other frame (7 bytes V/D mode 2, 18 bytes voice FR) as it is to `ysf`.

use super::proto::{self as p, FrameContent};
use crate::common::{FmFront, Level, Ring, ls_fit, pearson};
use onair_core::codec::{CallVoice, append_audio};
use onair_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus};

pub const ID: ModeId = ModeId("yaesu_fusion");
pub const FS: f64 = 48_000.0;
const SPS: i64 = 10;
const FRAME: i64 = p::FRAME_DIBITS as i64 * SPS;

fn slice(z: f32) -> i8 {
    if z >= 2.0 {
        3
    } else if z >= 0.0 {
        1
    } else if z >= -2.0 {
        -1
    } else {
        -3
    }
}

fn rem_text(b: &[u8]) -> String {
    if b.iter().all(|&c| c == 0 || (32..127).contains(&c)) {
        p::trim_field(b)
    } else {
        b.iter().map(|x| format!("{x:02X}")).collect()
    }
}

#[derive(Default, Clone)]
struct Tx {
    dest: String,
    src: String,
    down: String,
    up: String,
    rem: [String; 4],
    have_csd: [bool; 3],
    dt: u8,
    cm: u8,
    mr: u8,
    voip: u8,
    squelch: Option<u8>,
    chunks: Vec<Option<Vec<u8>>>,
    gps: Option<(f64, f64, String)>,
    voice: u32,
    frames: u32,
    dch_ok: u32,
    dch_bad: u32,
    term: bool,
}

pub struct FusionRx {
    front: FmFront,
    f: Vec<f32>,
    fh: [f32; 7],
    fh_pos: usize,
    y: Ring,
    level: Level,
    sync: [i8; p::SYNC_DIBITS],
    cands: Vec<(i64, f32)>,
    locked: bool,
    next_s: i64,
    fails: u32,
    polarity: i32,
    last_frame: f64,
    term: bool,
    tx_on: bool,
    tx: Tx,
    pending: Vec<Decode>,
    snr: Option<f32>,
    cfo: f32,
    decodes: u64,
    voice_total: u64,
    frames_ok: u64,
    frames_bad: u64,
    /// The voice decoders of the transmission: `ambe2` (V/D mode 1) and `ysf` (the rest).
    vd1: CallVoice,
    ysf: CallVoice,
}

/// The audio rate of the Fusion voice (the codec's own rate).
pub const AUDIO_RATE: u32 = 8000;

impl Default for FusionRx {
    fn default() -> Self {
        FusionRx::new()
    }
}

impl FusionRx {
    pub fn new() -> FusionRx {
        FusionRx {
            front: FmFront::new(FS, 6_000.0, 2_000.0),
            f: Vec::new(),
            fh: [0.0; 7],
            fh_pos: 0,
            y: Ring::new(14),
            level: Level::default(),
            sync: p::sync_levels(),
            cands: Vec::new(),
            locked: false,
            next_s: 0,
            fails: 0,
            polarity: 0,
            last_frame: -10.0,
            term: false,
            tx_on: false,
            tx: Tx::default(),
            pending: Vec::new(),
            snr: None,
            cfo: 0.0,
            decodes: 0,
            voice_total: 0,
            frames_ok: 0,
            frames_bad: 0,
            vd1: CallVoice::new("ambe2", AUDIO_RATE),
            ysf: CallVoice::new("ysf", AUDIO_RATE),
        }
    }

    /// One voice frame to its codec plug-in.
    fn voice_unit(&mut self, v: &p::VoiceUnit) {
        if v.kind == 1 && v.bytes.len() == 9 && onair_core::codec::available("ambe2") {
            let mut bits = [0u8; 72];
            for (i, b) in bits.iter_mut().enumerate() {
                *b = (v.bytes[i / 8] >> (7 - i % 8)) & 1;
            }
            let mut fr = [0u8; 96];
            onair_nxdn::msg::ambe_frame(&bits, &mut fr);
            self.vd1.frame(&onair_core::codec::pack_code_words(&fr));
        } else {
            self.ysf.frame(&v.bytes);
        }
    }

    /// Voice frames given to the codec plug-ins.
    pub fn voice_frames_decoded(&self) -> u64 {
        self.vd1.frames() + self.ysf.frames()
    }

    fn sig_sec(&self) -> f64 {
        self.y.n as f64 / FS
    }

    fn sync_corr(&self, s: i64) -> f32 {
        let mut v = [0f32; p::SYNC_DIBITS];
        for i in 0..p::SYNC_DIBITS {
            v[i] = self.y.at(s + i as i64 * SPS);
        }
        pearson(&v, &self.sync)
    }

    fn try_frame(&mut self, s: i64, acq: bool) -> bool {
        let mut v = [0f32; p::FRAME_DIBITS];
        let mut sy = [0f32; p::FRAME_DIBITS];
        for i in 0..p::FRAME_DIBITS {
            v[i] = self.y.at(s + i as i64 * SPS);
        }
        for i in 0..p::SYNC_DIBITS {
            sy[i] = f32::from(self.sync[i]);
        }
        let (mut g, mut d) = ls_fit(&sy[..p::SYNC_DIBITS], &v[..p::SYNC_DIBITS]);
        if !(300.0..=1800.0).contains(&g.abs()) {
            return false; // 900 Hz per level step nominal
        }
        let pol = if g > 0.0 { 1 } else { -1 };
        if self.polarity != 0 && pol != self.polarity {
            return false;
        }
        for _ in 0..2 {
            for i in p::SYNC_DIBITS..p::FRAME_DIBITS {
                sy[i] = f32::from(slice(((f64::from(v[i]) - d) / g) as f32));
            }
            (g, d) = ls_fit(&sy, &v);
            if !(300.0..=1800.0).contains(&g.abs()) {
                return false;
            }
        }
        let mut e = 0.0;
        let mut bits = vec![0u8; p::FRAME_BITS];
        let mut sf = vec![0f32; p::FRAME_BITS];
        for i in 0..p::FRAME_DIBITS {
            let x = ((f64::from(v[i]) - d) / g) as f32;
            let r = f64::from(v[i]) - g * f64::from(sy[i]) - d;
            e += r * r;
            let dib = p::level_dibit(slice(x));
            bits[2 * i] = dib >> 1;
            bits[2 * i + 1] = dib & 1;
            sf[2 * i] = (-x).clamp(-3.0, 3.0);
            sf[2 * i + 1] = (x.abs() - 2.0).clamp(-3.0, 3.0);
        }
        let snr = (10.0 * (5.0 * g * g / (e / p::FRAME_DIBITS as f64).max(1e-9)).log10()) as f32;
        if acq && snr < 4.0 {
            return false;
        }
        let Some(c) = p::parse_frame(&bits, &sf) else {
            self.frames_bad += 1;
            return false;
        };
        self.polarity = pol;
        self.cfo = d as f32;
        self.snr = Some(snr);
        self.frames_ok += 1;
        self.last_frame = s as f64 / FS;
        self.on_frame(&c);
        true
    }

    fn on_sample(&mut self) {
        let n = self.y.n - 1;
        if self.locked {
            if n < self.next_s + (p::FRAME_DIBITS as i64 - 1) * SPS + 4 {
                return;
            }
            let mut best = self.next_s;
            let mut bq = -1.0;
            for o in -3..=3 {
                let q = self.sync_corr(self.next_s + o).abs();
                if q > bq {
                    bq = q;
                    best = self.next_s + o;
                }
            }
            if bq > 0.7 && self.try_frame(best, false) {
                self.fails = 0;
            } else {
                self.fails += 1;
            }
            self.next_s = best + FRAME;
            if self.term {
                self.term = false;
                self.locked = false;
            } else if self.fails >= 4 {
                self.locked = false;
                self.end_tx();
            }
            return;
        }
        let s = n - (p::SYNC_DIBITS as i64 - 1) * SPS;
        if s >= 0 {
            let r = self.sync_corr(s);
            if r.abs() >= 0.9 {
                match self.cands.last_mut() {
                    Some(c) if s - c.0 <= 5 => {
                        if r.abs() > c.1.abs() {
                            *c = (s, r);
                        }
                    }
                    _ => {
                        self.cands.push((s, r));
                        if self.cands.len() > 48 {
                            self.cands.remove(0);
                        }
                    }
                }
            }
        }
        while let Some(&(cs, _)) = self.cands.first() {
            if n < cs + (p::FRAME_DIBITS as i64 - 1) * SPS + 2 {
                break;
            }
            self.cands.remove(0);
            if !self.try_frame(cs, true) {
                continue;
            }
            self.cands.clear();
            self.locked = !self.term;
            self.term = false;
            self.fails = 0;
            self.next_s = cs + FRAME;
            break;
        }
        // a transmission that stopped without its terminator; a new one may come upside down
        if self.y.n % 1200 == 0 && !self.locked && self.sig_sec() - self.last_frame > 0.5 {
            if self.tx_on {
                self.end_tx();
            }
            self.polarity = 0;
        }
    }

    fn begin_tx(&mut self) {
        self.tx_on = true;
        self.tx = Tx::default();
    }

    fn end_tx(&mut self) {
        self.vd1.end_call();
        self.ysf.end_call();
        if !self.tx_on {
            return;
        }
        self.tx_on = false;
        let t = std::mem::take(&mut self.tx);
        if t.src.is_empty() && t.dest.is_empty() {
            return;
        }
        let dt = ["V/D mode 1", "data FR", "V/D mode 2", "voice FR"][usize::from(t.dt & 3)];
        let slow = Self::slow_text(&t.chunks);
        let mut sum = format!(
            "{} -> {}{}, {dt}",
            if t.src.is_empty() { "?" } else { &t.src },
            if t.dest.is_empty() { "?" } else { &t.dest },
            if t.down.is_empty() {
                String::new()
            } else {
                format!(" via {}", t.down)
            }
        );
        if !slow.is_empty() {
            sum += &format!(": {slow}");
        }
        let mut d = Decode::new(ID, sum)
            .field("src", &t.src)
            .field("dest", &t.dest)
            .field("downlink", &t.down)
            .field("uplink", &t.up)
            .field("data_type", dt)
            .field(
                "call_mode",
                if t.cm == 3 {
                    "individual"
                } else {
                    "group / CQ"
                },
            )
            .field(
                "routing",
                match t.mr {
                    0 => "direct",
                    1 => "downlink (uplink idle)",
                    2 => "downlink (uplink busy)",
                    _ => "other",
                },
            )
            .field("internet", t.voip != 0)
            .field("frames", t.frames)
            .field("voice_subframes", t.voice)
            .field("dch_ok", t.dch_ok)
            .field("dch_bad", t.dch_bad)
            .field("end", if t.term { "terminator" } else { "signal lost" });
        for (i, r) in t.rem.iter().enumerate() {
            if !r.is_empty() {
                d = d.field(format!("rem{}", i + 1), r);
            }
        }
        if let Some(s) = t.squelch {
            d = d.field("squelch_code", s);
        }
        if !slow.is_empty() {
            d = d.field("slow_data", &slow);
        }
        if let Some((lat, lon, radio)) = &t.gps {
            d = d.field("radio", radio).at(*lat, *lon);
        }
        self.pending.push(d);
        self.decodes += 1;
    }

    fn slow_text(chunks: &[Option<Vec<u8>>]) -> String {
        let mut s = String::new();
        for c in chunks.iter().flatten() {
            s.extend(c.iter().map(|&x| {
                if (32..127).contains(&x) {
                    x as char
                } else {
                    ' '
                }
            }));
        }
        s.split_whitespace().collect::<Vec<_>>().join(" ")
    }

    fn slow(&mut self, idx: usize, b: &[u8]) {
        if idx >= 13 {
            return;
        }
        let t = &mut self.tx;
        if t.chunks.len() <= idx {
            t.chunks.resize(idx + 1, None);
        }
        t.chunks[idx] = Some(b.to_vec());
        // the GPS block: the chunks in order, from the start
        let mut buf = Vec::new();
        for c in &t.chunks {
            match c {
                Some(c) => buf.extend_from_slice(c),
                None => break,
            }
        }
        if let Some(g) = p::gps_parse(&buf) {
            t.gps = Some(g);
        }
    }

    fn csd1(&mut self, b: &[u8]) {
        self.tx.dest = p::trim_field(&b[..10]);
        self.tx.src = p::trim_field(&b[10..20]);
        self.tx.have_csd[0] = true;
    }
    fn csd2(&mut self, b: &[u8]) {
        self.tx.down = p::trim_field(&b[..10]);
        self.tx.up = p::trim_field(&b[10..20]);
        self.tx.have_csd[1] = true;
    }
    fn csd3(&mut self, b: &[u8]) {
        for i in 0..4 {
            self.tx.rem[i] = rem_text(&b[5 * i..5 * i + 5]);
        }
        self.tx.have_csd[2] = true;
    }

    fn on_frame(&mut self, c: &FrameContent) {
        let f = c.fich;
        if f.fi == 3 {
            return; // test frame
        }
        if f.fi == 0 {
            if self.tx_on {
                self.end_tx();
            }
            self.begin_tx();
        } else if f.fi == 1 && !self.tx_on {
            self.begin_tx();
        }
        if !self.tx_on {
            self.begin_tx(); // a terminator alone
        }
        self.tx.dt = f.dt;
        self.tx.cm = f.cm;
        self.tx.mr = f.mr;
        self.tx.voip = f.voip;
        self.tx.squelch = if f.sql_off != 0 {
            None
        } else {
            Some(f.sql_code)
        };
        self.tx.frames += 1;
        for (i, u) in c.units.iter().enumerate() {
            if !c.unit_ok.get(i).copied().unwrap_or(false) {
                self.tx.dch_bad += 1;
                continue;
            }
            self.tx.dch_ok += 1;
            let fnum = usize::from(f.fn_);
            if f.fi == 0 || f.fi == 2 {
                if i == 0 {
                    self.csd1(u);
                } else {
                    self.csd2(u);
                }
                continue;
            }
            match f.dt {
                // V/D mode 1: FN 0..2 callsign data 1..3, then slow data of 20 bytes
                0 => match fnum {
                    0 => self.csd1(u),
                    1 => self.csd2(u),
                    2 => self.csd3(u),
                    _ => self.slow(fnum - 3, u),
                },
                // V/D mode 2: FN 0..5 in 10 byte fields, then slow data of 10 bytes
                2 => match fnum {
                    0 => self.tx.dest = p::trim_field(u),
                    1 => {
                        self.tx.src = p::trim_field(u);
                        self.tx.have_csd[0] = true;
                    }
                    2 => self.tx.down = p::trim_field(u),
                    3 => {
                        self.tx.up = p::trim_field(u);
                        self.tx.have_csd[1] = true;
                    }
                    4 => {
                        self.tx.rem[0] = rem_text(&u[..5]);
                        self.tx.rem[1] = rem_text(&u[5..]);
                    }
                    5 => {
                        self.tx.rem[2] = rem_text(&u[..5]);
                        self.tx.rem[3] = rem_text(&u[5..]);
                        self.tx.have_csd[2] = true;
                    }
                    _ => self.slow(fnum - 6, u),
                },
                // data FR: two units a frame, CSD1, CSD2, CSD3, then data
                1 => match 2 * fnum + i {
                    0 => self.csd1(u),
                    1 => self.csd2(u),
                    2 => self.csd3(u),
                    k => self.slow(k - 3, u),
                },
                _ => {
                    if f.fn_ == 0 && f.ft == 1 {
                        self.csd3(u);
                    }
                }
            }
        }
        self.tx.voice += c.voice.len() as u32;
        self.voice_total += c.voice.len() as u64;
        for v in &c.voice {
            self.voice_unit(v);
        }
        if f.fi == 2 {
            self.tx.term = true;
            self.end_tx();
            self.term = true;
        }
    }
}

impl Receiver for FusionRx {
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
        const W: [f32; 7] = [1.0, 2.0, 3.0, 4.0, 3.0, 2.0, 1.0];
        for &x in &f {
            self.fh[self.fh_pos] = x;
            self.fh_pos = (self.fh_pos + 1) % 7;
            let mut y = 0.0;
            for k in 0..7 {
                y += W[k] * self.fh[(self.fh_pos + k) % 7];
            }
            self.y.push(y / 16.0);
            self.on_sample();
        }
        self.f = f;
        out.decodes.append(&mut self.pending);
        for v in [&mut self.vd1, &mut self.ysf] {
            if let Some(a) = v.take_audio() {
                append_audio(&mut out.audio, a);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let text = if self.tx_on {
            format!(
                "Fusion: {} -> {}, {} voice sub-frames, offset {:.0} Hz{}",
                if self.tx.src.is_empty() {
                    "?"
                } else {
                    &self.tx.src
                },
                if self.tx.dest.is_empty() {
                    "?"
                } else {
                    &self.tx.dest
                },
                self.tx.voice,
                self.cfo,
                if self.polarity < 0 { ", inverted" } else { "" }
            )
        } else {
            "Fusion: listening".into()
        };
        RxStatus {
            locked: self.tx_on,
            level_db: self.level.db,
            snr_db: if self.tx_on { self.snr } else { None },
            text: format!(
                "{text}; frames {} good, {} bad; {} voice sub-frames, {}",
                self.frames_ok,
                self.frames_bad,
                self.voice_total,
                self.ysf
                    .status()
                    .unwrap_or_else(|| format!("{} decoded", self.voice_frames_decoded()))
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        *self = FusionRx::new();
    }
}
