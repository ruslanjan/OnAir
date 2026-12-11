// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The TETRAPOL receiver (a port of `tetrapol_rx.cpp`): GMSK discriminator at 64 kHz with a slow frequency control, an early-late
//! symbol loop, symbol decisions through the intersymbol interference of BT 0.25 (`mlse`), frame sync on three frame headers
//! in a row with automatic polarity, the scrambling constant and the band coding
//! found by the frame CRCs, then data blocks, HDLC, signalling and the calls of a traffic channel. Voice frames are counted and
//! never decoded; an encrypted call is only reported as encrypted.

use super::ID;
use super::codec::*;
use super::link::*;
use crate::common::clean;
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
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
    /// The soft symbol behind each of `raw` (positive = mark), for `mlse`.
    soft: Vec<f32>,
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

mod sig;

mod frames;

mod mlse;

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
            soft: Vec::new(),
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
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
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
