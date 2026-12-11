// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Yaesu System Fusion receiver (port of `core/src/fusion/fusion_rx.cpp`): channel filter, FM discriminator, a short triangular
//! smoothing, frame sync search (either polarity), level and offset fitted on the sync and then the whole frame, soft FICH and
//! DCH decoding, callsigns (CSD1..3) of V/D mode 1 and 2, data FR and voice FR, the slow data (text and the GPS block), call mode,
//! routing and squelch code. One decode per transmission. Voice goes to the user's codec plug-ins (rusty_air_sdr_core::codec), as the
//! C++ app: a V/D mode 1 frame (9 bytes, the 72 bit AMBE+2 frame of DMR and NXDN) to `ambe2` when it is installed, else and
//! every other frame (7 bytes V/D mode 2, 18 bytes voice FR) as it is to `ysf`.

use super::proto::{self as p, FrameContent};
use crate::common::{FmFront, Level, Ring, ls_fit, pearson};
use rusty_air_sdr_core::codec::{CallVoice, append_audio};
use rusty_air_sdr_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus};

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

mod tx;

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
        if v.kind == 1 && v.bytes.len() == 9 && rusty_air_sdr_core::codec::available("ambe2") {
            let mut bits = [0u8; 72];
            for (i, b) in bits.iter_mut().enumerate() {
                *b = (v.bytes[i / 8] >> (7 - i % 8)) & 1;
            }
            let mut fr = [0u8; 96];
            rusty_air_sdr_nxdn::msg::ambe_frame(&bits, &mut fr);
            self.vd1.frame(&rusty_air_sdr_core::codec::pack_code_words(&fr));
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
