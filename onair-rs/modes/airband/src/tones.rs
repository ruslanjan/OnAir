// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tone signalling decoders on FM, SSB or AM voice channels (port of `core/src/tones/tones_rx.cpp`, `tones_proto.cpp`,
//! `tones_gen.cpp` and `core/src/selcal/selcal_rx.cpp`): CTCSS (50 tones, the measured frequency), DCS (23 bit Golay word,
//! all rotations, normal and inverted), DTMF keys, five-tone sequential calls (ZVEI1, ZVEI2, CCIR, EEA, EIA, DZVEI),
//! aviation SELCAL pairs and two-tone pages, with a squelch gate that opens the audio for a chosen tone or code.
//! Written from public descriptions of each system (EIA / TIA-603 tone lists, the Golay (23,12) DCS word, ZVEI / EEA / EIA
//! tone plans, ARINC 714).
//!
//! The front end makes 8 kHz audio in Hz of FM deviation (5 kHz is 0 dB): FM discriminator, or the upper / lower sideband
//! (300 - 3000 Hz) or the AM envelope with an AGC to the same level. The detectors run on hops of the audio: CTCSS on a
//! 1 s Hann window of the 300 Hz low-passed audio at 1 kHz every 0.1 s, DCS by slicing 69 bits (three words) at 134.4 bit/s
//! and voting, DTMF on 205-sample Goertzel windows every 10 ms, five-tone on 16 ms windows every 8 ms with a two-hop
//! confirmation, SELCAL on 100 ms Hann windows every 50 ms (a pair of two tones held for 0.55 s or more, two different
//! pairs less than 0.8 s apart make the code), two-tone pages from the strongest pure tone of a 512-point FFT.

use crate::common::*;
use onair_core::{
    AudioBlock, Decode, Error, Generator, ModeId, Param, ParamKind, Receiver, Result, RxOutput,
    RxStatus, TableOut, TextOut,
};

pub const TONES_ID: ModeId = ModeId("tones");
pub const SELCAL_ID: ModeId = ModeId("selcal");
pub const RATE: f64 = 48_000.0;
const K_RATE: f64 = 8000.0;
const K_FULL: f64 = 5000.0;
const RING: usize = 4096;
const RING1K: usize = 2048;
const DTMF_N: usize = 205;
const DTMF_HOP: i64 = 80;
const SEQ_N: usize = 128;
const SEQ_HOP: i64 = 64;
const SEL_N: usize = 800;
const SEL_HOP: i64 = 400;
const LONG_N: usize = 512;
const LONG_HOP: i64 = 256;
const CTCSS_WIN: usize = 1000;
const CTCSS_HOP: i64 = 100;
const DCS_BITS: usize = 69;
const DCS_HOP: i64 = 64;
const DCS_BAUD: f64 = 134.4;
const DCS_SPS: f64 = 1000.0 / DCS_BAUD;

// ------------------------------------------------------------------ tables

pub const CTCSS: [f64; 50] = [
    67.0, 69.3, 71.9, 74.4, 77.0, 79.7, 82.5, 85.4, 88.5, 91.5, 94.8, 97.4, 100.0, 103.5, 107.2,
    110.9, 114.8, 118.8, 123.0, 127.3, 131.8, 136.5, 141.3, 146.2, 151.4, 156.7, 159.8, 162.2,
    165.5, 167.9, 171.3, 173.8, 177.3, 179.9, 183.5, 186.2, 189.9, 192.8, 196.6, 199.5, 203.5,
    206.5, 210.7, 218.1, 225.7, 229.1, 233.6, 241.8, 250.3, 254.1,
];
const CTCSS_EXT: [f64; 12] = [
    69.3, 159.8, 165.5, 171.3, 177.3, 183.5, 189.9, 196.6, 199.5, 206.5, 229.1, 254.1,
];
const DCS_STD: [u32; 83] = [
    23, 25, 26, 31, 32, 43, 47, 51, 54, 65, 71, 72, 73, 74, 114, 115, 116, 125, 131, 132, 134, 143,
    152, 155, 156, 162, 165, 172, 174, 205, 223, 226, 243, 244, 245, 251, 261, 263, 265, 271, 306,
    311, 315, 331, 343, 346, 351, 364, 365, 371, 411, 412, 413, 423, 431, 432, 445, 464, 465, 466,
    503, 506, 516, 532, 546, 565, 606, 612, 624, 627, 631, 632, 654, 662, 664, 703, 712, 723, 731,
    732, 734, 743, 754,
];
const GOLAY: u32 = 0xC75;
const MASK23: u32 = 0x7F_FFFF;
pub const DTMF_ROWS: [f64; 4] = [697.0, 770.0, 852.0, 941.0];
pub const DTMF_COLS: [f64; 4] = [1209.0, 1336.0, 1477.0, 1633.0];
pub const DTMF_KEYS: [char; 16] = [
    '1', '2', '3', 'A', '4', '5', '6', 'B', '7', '8', '9', 'C', '*', '0', '#', 'D',
];
pub const SELCAL_HZ: [f64; 16] = [
    312.6, 346.7, 384.6, 426.6, 473.2, 524.8, 582.1, 645.7, 716.1, 794.3, 881.0, 977.2, 1083.9,
    1202.3, 1333.5, 1479.1,
];
pub const SELCAL_LETTERS: &[u8; 16] = b"ABCDEFGHJKLMPQRS";

pub struct SeqSet {
    pub id: &'static str,
    pub name: &'static str,
    pub digit: [f64; 10],
    pub rep: f64,
    pub tone_ms: f64,
}

pub const SEQ_SETS: [SeqSet; 6] = [
    SeqSet {
        id: "zvei1",
        name: "ZVEI1 / PZVEI",
        digit: [
            2400.0, 1060.0, 1160.0, 1270.0, 1400.0, 1530.0, 1670.0, 1830.0, 2000.0, 2200.0,
        ],
        rep: 2600.0,
        tone_ms: 70.0,
    },
    SeqSet {
        id: "zvei2",
        name: "ZVEI2 / ZVEI3",
        digit: [
            2400.0, 1060.0, 1160.0, 1270.0, 1400.0, 1530.0, 1670.0, 1830.0, 2000.0, 2200.0,
        ],
        rep: 970.0,
        tone_ms: 70.0,
    },
    SeqSet {
        id: "ccir",
        name: "CCIR",
        digit: [
            1981.0, 1124.0, 1197.0, 1275.0, 1358.0, 1446.0, 1540.0, 1640.0, 1747.0, 1860.0,
        ],
        rep: 2110.0,
        tone_ms: 100.0,
    },
    SeqSet {
        id: "eea",
        name: "EEA",
        digit: [
            1981.0, 1124.0, 1197.0, 1275.0, 1358.0, 1446.0, 1540.0, 1640.0, 1747.0, 1860.0,
        ],
        rep: 2110.0,
        tone_ms: 40.0,
    },
    SeqSet {
        id: "eia",
        name: "EIA",
        digit: [
            600.0, 741.0, 882.0, 1023.0, 1164.0, 1305.0, 1446.0, 1587.0, 1728.0, 1869.0,
        ],
        rep: 459.0,
        tone_ms: 33.0,
    },
    SeqSet {
        id: "dzvei",
        name: "DZVEI",
        digit: [
            2200.0, 970.0, 1060.0, 1160.0, 1270.0, 1400.0, 1530.0, 1670.0, 1830.0, 2000.0,
        ],
        rep: 2400.0,
        tone_ms: 70.0,
    },
];

/// Every distinct tone of the five-tone sets, ascending.
pub fn seq_pool() -> Vec<f64> {
    let mut v: Vec<f64> = SEQ_SETS
        .iter()
        .flat_map(|s| s.digit.iter().copied().chain(std::iter::once(s.rep)))
        .collect();
    v.sort_by(|a, b| a.total_cmp(b));
    v.dedup_by(|a, b| (*a - *b).abs() < 0.01);
    v
}

pub fn ctcss_extended(idx: usize) -> bool {
    let f = CTCSS[idx.min(49)];
    CTCSS_EXT.iter().any(|e| (e - f).abs() < 0.01)
}

/// The nearest CTCSS tone within 1.2 Hz.
pub fn ctcss_index(hz: f64) -> Option<usize> {
    let mut best = None;
    let mut bd = 1.2;
    for (i, &f) in CTCSS.iter().enumerate() {
        if (f - hz).abs() < bd {
            bd = (f - hz).abs();
            best = Some(i);
        }
    }
    best
}

fn golay_rem(mut v: u32) -> u32 {
    for i in (11..=22).rev() {
        if (v >> i) & 1 == 1 {
            v ^= GOLAY << (i - 11);
        }
    }
    v
}

fn octal_value(mut code: u32) -> u32 {
    let (mut v, mut mul) = (0, 1);
    for _ in 0..3 {
        v += (code % 10) * mul;
        mul *= 8;
        code /= 10;
    }
    v & 0x1FF
}

fn octal_written(v: u32) -> u32 {
    ((v >> 6) & 7) * 100 + ((v >> 3) & 7) * 10 + (v & 7)
}

fn rotl23(w: u32, r: u32) -> u32 {
    if r == 0 {
        w
    } else {
        ((w << r) | (w >> (23 - r))) & MASK23
    }
}

/// The 23-bit DCS word of a code written in octal digits (23 = octal 023); bit i is the i-th bit on the air.
pub fn dcs_word(code: u32) -> u32 {
    let data = 0x800 | octal_value(code);
    let par = golay_rem(data << 11);
    data | (par << 12)
}

fn dcs_valid(w: u32) -> Option<u32> {
    let w = w & MASK23;
    let data = w & 0xFFF;
    let par = (w >> 12) & 0x7FF;
    if data >> 9 != 4 || golay_rem((data << 11) | par) != 0 {
        return None;
    }
    Some(octal_written(data & 0x1FF))
}

pub fn dcs_standard(code: u32) -> bool {
    DCS_STD.binary_search(&code).is_ok()
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct DcsHit {
    pub code: u32,
    pub inverted: bool,
    pub standard: bool,
    pub alias: Option<(u32, bool)>,
}

/// All rotations and both polarities of a received word: the best reading (normal polarity first, then a standard code).
pub fn dcs_decode(w: u32) -> Option<DcsHit> {
    let w = w & MASK23;
    let mut c: Vec<(u32, bool)> = Vec::new();
    for r in 0..23 {
        if let Some(code) = dcs_valid(rotl23(w, r)) {
            c.push((code, false));
        }
        if let Some(code) = dcs_valid(rotl23(!w & MASK23, r)) {
            c.push((code, true));
        }
    }
    if c.is_empty() {
        return None;
    }
    let mut best = 0;
    let mut bs = -1;
    for (i, &(code, inv)) in c.iter().enumerate() {
        let s = if inv { 0 } else { 2 } + i32::from(dcs_standard(code));
        if s > bs {
            bs = s;
            best = i;
        }
    }
    let mut h = DcsHit {
        code: c[best].0,
        inverted: c[best].1,
        standard: dcs_standard(c[best].0),
        alias: None,
    };
    for (i, &(code, inv)) in c.iter().enumerate() {
        if i == best || !dcs_standard(code) {
            continue;
        }
        if h.alias.is_none() || (!inv && h.alias.is_some_and(|a| a.1)) {
            h.alias = Some((code, inv));
        }
    }
    Some(h)
}

pub fn dcs_name(code: u32, inverted: bool) -> String {
    format!("D{code:03}{}", if inverted { 'I' } else { 'N' })
}

fn selcal_idx(c: char) -> Option<usize> {
    SELCAL_LETTERS
        .iter()
        .position(|&l| l as char == c.to_ascii_uppercase())
}

/// The four tones of a SELCAL code ("AM-CP" or "AMCP").
pub fn selcal_code_tones(code: &str) -> Option<[f64; 4]> {
    let c: Vec<char> = code.chars().filter(|c| *c != '-' && *c != ' ').collect();
    if c.len() != 4 {
        return None;
    }
    let mut hz = [0.0; 4];
    for i in 0..4 {
        hz[i] = SELCAL_HZ[selcal_idx(c[i])?];
    }
    Some(hz)
}

// ------------------------------------------------------------------ front end

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Demod {
    Auto,
    Fm,
    Usb,
    Lsb,
    Am,
}

const DEMOD_NAMES: [&str; 5] = ["auto", "FM", "USB", "LSB", "AM"];

impl Demod {
    fn name(self) -> &'static str {
        DEMOD_NAMES[self as usize]
    }
    fn from_name(s: &str) -> Option<Demod> {
        Some(match s {
            "auto" => Demod::Auto,
            "FM" => Demod::Fm,
            "USB" => Demod::Usb,
            "LSB" => Demod::Lsb,
            "AM" => Demod::Am,
            _ => return None,
        })
    }
}

struct Front {
    // FM at 48 kHz, then 3.2 kHz low-pass and / 6
    prev: C64,
    fm_dec: DecimFir,
    // SSB / AM: complex / 6, then the sideband
    iq_dec: DecimFir,
    side: DecimFir,
    side_ph: f64,
    agc_p: f64,
    dc: f64,
    fm_dc: f64,
    in_pow: f64,
    in_n: u64,
}

impl Front {
    fn new() -> Front {
        Front {
            prev: C64::new(0.0, 0.0),
            fm_dec: DecimFir::new(lowpass(3300.0 / RATE, 95), 6),
            iq_dec: DecimFir::new(lowpass(3600.0 / RATE, 95), 6),
            side: DecimFir::new(lowpass(1450.0 / K_RATE, 129), 1),
            side_ph: 0.0,
            agc_p: 0.0,
            dc: 0.0,
            fm_dc: 0.0,
            in_pow: 0.0,
            in_n: 0,
        }
    }

    /// One 48 kHz sample; Some(audio at 8 kHz in Hz of deviation) every sixth.
    fn push(&mut self, z: C64, demod: Demod) -> Option<f64> {
        self.in_pow += z.norm_sqr();
        self.in_n += 1;
        match demod {
            Demod::Fm | Demod::Auto => {
                let d = z * self.prev.conj();
                self.prev = z;
                let f = if d.norm_sqr() > 0.0 {
                    d.arg() * RATE / TWO_PI
                } else {
                    0.0
                };
                let y = self.fm_dec.push(C64::new(f, 0.0))?;
                // a carrier offset is a DC term: a 1 s mean takes it out
                self.fm_dc += (y.re - self.fm_dc) * (1.0 / K_RATE);
                Some(y.re - self.fm_dc)
            }
            _ => {
                let y = self.iq_dec.push(z)?;
                let a = if demod == Demod::Am {
                    let m = y.norm();
                    self.dc += (m - self.dc) * if self.dc == 0.0 { 1.0 } else { 0.0005 };
                    let _ = self.side.push(C64::new(0.0, 0.0));
                    m - self.dc
                } else {
                    let sgn = if demod == Demod::Lsb { -1.0 } else { 1.0 };
                    self.side_ph = (self.side_ph + sgn * TWO_PI * 1650.0 / K_RATE) % TWO_PI;
                    let rot = C64::from_polar(1.0, self.side_ph);
                    let s = self.side.push(y * rot.conj()).unwrap_or_default();
                    (s * rot).re
                };
                let p = a * a;
                self.agc_p += if p > self.agc_p { 0.02 } else { 0.0004 } * (p - self.agc_p);
                Some(a * (0.25 * K_FULL) / (self.agc_p + 1e-20).sqrt())
            }
        }
    }

    fn take_level_db(&mut self) -> f32 {
        let l = if self.in_n > 0 {
            db(self.in_pow / self.in_n as f64) as f32
        } else {
            -200.0
        };
        self.in_pow = 0.0;
        self.in_n = 0;
        l
    }
}

// ------------------------------------------------------------------ receiver

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Gate {
    Open,
    Any,
    Ctcss,
    Dcs,
}
const GATE_NAMES: [&str; 4] = ["open", "any CTCSS or DCS", "CTCSS tone", "DCS code"];

struct Seg {
    pool: usize,
    dwell_ms: i64,
}

#[derive(Clone, Copy, Default)]
struct LSeg {
    f: f64,
    dur: f64,
    end: f64,
}

pub struct TonesRx {
    selcal_only: bool,
    demod: Demod,
    dial: f64,
    front: Front,
    ring: Vec<f32>,
    ring1k: Vec<f32>,
    n8: i64,
    n1k: i64,
    lp1: Bq,
    lp2: Bq,
    hp_listen: Bq,
    decim_cnt: u32,
    hann1000: Vec<f64>,
    hann800: Vec<f64>,
    hann512: Vec<f64>,
    pool: Vec<f64>,
    sumsq: f64,
    cntsq: u32,
    audio_db: f32,
    level_db: f32,
    // CTCSS
    c_pend: Option<usize>,
    c_pend_run: u32,
    c_miss: u32,
    pub ctcss: Option<usize>,
    pub ctcss_hz: f64,
    ctcss_db: f32,
    // DCS
    d_pend: Option<(u32, bool)>,
    d_pend_run: u32,
    d_last_hit: i64,
    pub dcs: Option<DcsHit>,
    // DTMF
    dtmf_other_until: f64,
    dtmf_cand: Option<usize>,
    dtmf_run: u32,
    dtmf_gone: u32,
    dtmf_done: bool,
    dtmf_last: f64,
    pub dtmf_string: String,
    // five-tone
    segs: Vec<Seg>,
    sq_cur: Option<usize>,
    sq_run: i64,
    sq_pend: Option<Option<usize>>,
    sq_pend_run: i64,
    sq_silent: i64,
    // SELCAL
    sl_cur: Option<usize>,
    sl_run: u32,
    sl_pend: Option<Option<usize>>,
    sl_pend_run: u32,
    sl_first: String,
    sl_first_end: f64,
    // long tones
    lt_f: f64,
    lt_run: u32,
    lt_start: f64,
    lt_pend_f: f64,
    lt_pend_run: u32,
    lt_emitted: bool,
    lt_gone: u32,
    lt_last: LSeg,
    tone_hz: f64,
    tone_db: f32,
    // gate
    gate: Gate,
    gate_hz: f64,
    gate_dcs: u32,
    gate_inv: bool,
    gate_open: bool,
    gate_hold: i64,
    gate_gain: f32,
    listen: bool,
    aircraft: Vec<(String, String)>,
    // output
    aud: Vec<f32>,
    to48: ToAudio,
    pending: Vec<Decode>,
    text: String,
    pub history: Vec<String>,
    decodes: u64,
    next_table: i64,
}

impl TonesRx {
    pub fn new(selcal_only: bool) -> TonesRx {
        let hann = |n: usize| -> Vec<f64> {
            (0..n)
                .map(|i| 0.5 - 0.5 * (TWO_PI * (i as f64 + 0.5) / n as f64).cos())
                .collect()
        };
        TonesRx {
            selcal_only,
            demod: Demod::Auto,
            dial: 0.0,
            front: Front::new(),
            ring: vec![0.0; RING],
            ring1k: vec![0.0; RING1K],
            n8: 0,
            n1k: 0,
            lp1: Bq::lowpass(300.0, 0.5412, K_RATE),
            lp2: Bq::lowpass(300.0, 1.3066, K_RATE),
            hp_listen: Bq::highpass(300.0, std::f64::consts::FRAC_1_SQRT_2, K_RATE),
            decim_cnt: 0,
            hann1000: hann(CTCSS_WIN),
            hann800: hann(SEL_N),
            hann512: hann(LONG_N),
            pool: seq_pool(),
            sumsq: 0.0,
            cntsq: 0,
            audio_db: -200.0,
            level_db: -200.0,
            c_pend: None,
            c_pend_run: 0,
            c_miss: 0,
            ctcss: None,
            ctcss_hz: 0.0,
            ctcss_db: -200.0,
            d_pend: None,
            d_pend_run: 0,
            d_last_hit: 0,
            dcs: None,
            dtmf_other_until: -1e9,
            dtmf_cand: None,
            dtmf_run: 0,
            dtmf_gone: 0,
            dtmf_done: false,
            dtmf_last: -1e9,
            dtmf_string: String::new(),
            segs: Vec::new(),
            sq_cur: None,
            sq_run: 0,
            sq_pend: None,
            sq_pend_run: 0,
            sq_silent: 0,
            sl_cur: None,
            sl_run: 0,
            sl_pend: None,
            sl_pend_run: 0,
            sl_first: String::new(),
            sl_first_end: -1e9,
            lt_f: 0.0,
            lt_run: 0,
            lt_start: 0.0,
            lt_pend_f: 0.0,
            lt_pend_run: 0,
            lt_emitted: false,
            lt_gone: 0,
            lt_last: LSeg {
                f: 0.0,
                dur: 0.0,
                end: -1e9,
            },
            tone_hz: 0.0,
            tone_db: -200.0,
            gate: Gate::Open,
            gate_hz: 100.0,
            gate_dcs: 23,
            gate_inv: false,
            gate_open: true,
            gate_hold: 0,
            gate_gain: 1.0,
            listen: true,
            aircraft: Vec::new(),
            aud: Vec::new(),
            to48: ToAudio::default(),
            pending: Vec::new(),
            text: String::new(),
            history: Vec::new(),
            decodes: 0,
            next_table: 0,
        }
    }

    fn id(&self) -> ModeId {
        if self.selcal_only {
            SELCAL_ID
        } else {
            TONES_ID
        }
    }

    fn eff_demod(&self) -> Demod {
        match self.demod {
            Demod::Auto => {
                if self.dial > 0.0 && self.dial < 30e6 {
                    Demod::Usb
                } else if self.selcal_only && self.dial >= 30e6 {
                    // VHF airband voice is AM
                    Demod::Am
                } else {
                    Demod::Fm
                }
            }
            d => d,
        }
    }

    fn now(&self) -> f64 {
        self.n8 as f64 / K_RATE
    }

    fn tail(r: &[f32], total: i64, n: usize, dst: &mut Vec<f32>) {
        let mask = r.len() - 1;
        dst.clear();
        dst.extend((0..n).map(|i| r[((total - n as i64 + i as i64) as usize) & mask]));
    }

    fn event(&mut self, d: Decode) {
        if self.history.len() >= 300 {
            self.history.remove(0);
        }
        self.history.push(d.summary.clone());
        self.pending.push(d);
    }

    fn update_gate(&mut self) {
        let open = match self.gate {
            Gate::Open => true,
            Gate::Any => self.ctcss.is_some() || self.dcs.is_some(),
            Gate::Ctcss => self.ctcss.is_some() && self.ctcss == ctcss_index(self.gate_hz),
            Gate::Dcs => self
                .dcs
                .as_ref()
                .is_some_and(|d| d.code == self.gate_dcs && d.inverted == self.gate_inv),
        };
        if open {
            self.gate_hold = self.n8 + (0.4 * K_RATE) as i64;
            self.gate_open = true;
        } else if self.n8 > self.gate_hold {
            self.gate_open = false;
        }
    }

    // ---- CTCSS
    fn ctcss_hop(&mut self) {
        if self.n1k < CTCSS_WIN as i64 {
            return;
        }
        let mut win = Vec::new();
        Self::tail(&self.ring1k, self.n1k, CTCSS_WIN, &mut win);
        let mean = win.iter().map(|&v| v as f64).sum::<f64>() / CTCSS_WIN as f64;
        let mut ew = 0.0;
        let tmp: Vec<f32> = win
            .iter()
            .zip(&self.hann1000)
            .map(|(&v, &h)| {
                let t = ((v as f64 - mean) * h) as f32;
                ew += (t as f64) * (t as f64);
                t
            })
            .collect();
        let nf = 3.0 / CTCSS_WIN as f64;
        let p: Vec<f64> = CTCSS.iter().map(|&f| goertzel(&tmp, f, 1000.0)).collect();
        let mut top = 0;
        for k in 0..50 {
            if p[k] > p[top] {
                top = k;
            }
        }
        let second = (0..50)
            .filter(|&k| (CTCSS[k] - CTCSS[top]).abs() > 4.5)
            .map(|k| p[k])
            .fold(0.0, f64::max);
        let amp = 4.0 * p[top].sqrt() / CTCSS_WIN as f64;
        let good = self.dcs.is_none()
            && ew > 0.0
            && nf * p[top] / ew >= 0.12
            && p[top] >= 3.0 * second
            && amp >= 25.0;
        let cand = if good { Some(top) } else { None };
        if let Some(cur) = self.ctcss {
            if cand == Some(cur) {
                self.c_miss = 0;
            } else {
                self.c_miss += 1;
                if self.c_miss >= 8 || self.dcs.is_some() {
                    self.unlock_ctcss();
                }
            }
        } else if let Some(c) = cand {
            if Some(c) == self.c_pend {
                self.c_pend_run += 1;
            } else {
                self.c_pend = Some(c);
                self.c_pend_run = 1;
            }
            if self.c_pend_run >= 4 {
                self.lock_ctcss(c, &tmp, amp);
            }
        } else {
            self.c_pend = None;
            self.c_pend_run = 0;
        }
        if let Some(cur) = self.ctcss
            && cand == Some(cur)
        {
            self.measure_ctcss(cur, &tmp, amp);
        }
        self.update_gate();
    }

    fn measure_ctcss(&mut self, idx: usize, tmp: &[f32], amp: f64) {
        let (mut bf, mut bp) = (CTCSS[idx], -1.0);
        let mut f = CTCSS[idx] - 3.0;
        while f <= CTCSS[idx] + 3.001 {
            let q = goertzel(tmp, f, 1000.0);
            if q > bp {
                bp = q;
                bf = f;
            }
            f += 0.25;
        }
        self.ctcss_hz = bf;
        self.ctcss_db = db(amp * amp / (K_FULL * K_FULL)) as f32;
    }

    fn lock_ctcss(&mut self, idx: usize, tmp: &[f32], amp: f64) {
        self.ctcss = Some(idx);
        self.c_miss = 0;
        self.c_pend = None;
        self.c_pend_run = 0;
        self.measure_ctcss(idx, tmp, amp);
        let d = Decode::new(self.id(), format!("CTCSS {:.1} Hz", CTCSS[idx]))
            .field("kind", "CTCSS")
            .field("tone_hz", format!("{:.1}", CTCSS[idx]))
            .field("measured_hz", format!("{:.2}", self.ctcss_hz))
            .field("level_db", format!("{:.1}", self.ctcss_db))
            .field(
                "list",
                if ctcss_extended(idx) {
                    "extended tone"
                } else {
                    "standard tone"
                },
            );
        self.event(d);
    }

    fn unlock_ctcss(&mut self) {
        self.ctcss = None;
        self.ctcss_hz = 0.0;
        self.ctcss_db = -200.0;
        self.c_miss = 0;
    }

    // ---- DCS
    fn dcs_hop(&mut self) {
        const N: usize = 600;
        if self.n1k < N as i64 || self.ctcss.is_some() {
            return;
        }
        let mut win = Vec::new();
        Self::tail(&self.ring1k, self.n1k, N, &mut win);
        let mut s = win.clone();
        s.sort_by(|a, b| a.total_cmp(b));
        let lo = s[..60].iter().map(|&v| v as f64).sum::<f64>() / 60.0;
        let hi = s[N - 60..].iter().map(|&v| v as f64).sum::<f64>() / 60.0;
        let swing = hi - lo;
        let thr = 0.5 * (lo + hi);
        let mut best: Option<DcsHit> = None;
        let mut best_dist = 99;
        if swing >= 80.0 {
            let mut ph = 0.0;
            while ph < DCS_SPS {
                let mut b = [0u8; DCS_BITS];
                let mut in_range = true;
                for k in 0..DCS_BITS {
                    let pos = (N - 1) as f64 - (DCS_BITS as f64 - 0.5 - k as f64) * DCS_SPS - ph;
                    if pos < 0.0 {
                        in_range = false;
                        break;
                    }
                    let i0 = pos as usize;
                    let fr = pos - i0 as f64;
                    let v = win[i0] as f64 * (1.0 - fr) + win[(i0 + 1).min(N - 1)] as f64 * fr;
                    b[k] = u8::from(v > thr);
                }
                ph += 0.62;
                if !in_range {
                    continue;
                }
                let mut w = [0u32; 3];
                for r in 0..3 {
                    for j in 0..23 {
                        w[r] |= (b[r * 23 + j] as u32) << j;
                    }
                }
                let mut m = 0u32;
                for j in 0..23 {
                    if ((w[0] >> j) & 1) + ((w[1] >> j) & 1) + ((w[2] >> j) & 1) >= 2 {
                        m |= 1 << j;
                    }
                }
                let (mut dist, mut near) = (0, 0);
                for r in 0..3 {
                    let d = (w[r] ^ m).count_ones();
                    dist += d;
                    if d <= 1 {
                        near += 1;
                    }
                }
                if near < 2 || dist > 3 {
                    continue;
                }
                if let Some(h) = dcs_decode(m)
                    && dist < best_dist
                {
                    best = Some(h);
                    best_dist = dist;
                }
            }
        }
        if let Some(h) = best {
            self.d_last_hit = self.n1k;
            if self.d_pend == Some((h.code, h.inverted)) {
                self.d_pend_run += 1;
            } else {
                self.d_pend = Some((h.code, h.inverted));
                self.d_pend_run = 1;
            }
            let same = self
                .dcs
                .as_ref()
                .is_some_and(|d| d.code == h.code && d.inverted == h.inverted);
            if self.d_pend_run >= 2 && !same {
                self.lock_dcs(h);
            }
        } else if self.dcs.is_some() && self.n1k - self.d_last_hit > 1500 {
            self.dcs = None;
            self.d_pend = None;
            self.d_pend_run = 0;
        } else if self.dcs.is_none() && self.n1k - self.d_last_hit > 1000 {
            self.d_pend = None;
            self.d_pend_run = 0;
        }
        self.update_gate();
    }

    fn lock_dcs(&mut self, h: DcsHit) {
        let name = dcs_name(h.code, h.inverted);
        let mut d = Decode::new(self.id(), format!("DCS {name}"))
            .field("kind", "DCS")
            .field("code", &name)
            .field(
                "list",
                if h.standard {
                    "standard code"
                } else {
                    "not in the usual list of 83 codes"
                },
            );
        if let Some((c, i)) = h.alias {
            d = d.field("also_reads_as", dcs_name(c, i));
        }
        self.dcs = Some(h);
        if self.ctcss.is_some() {
            self.unlock_ctcss();
        }
        self.event(d);
    }

    // ---- DTMF
    fn dtmf_hop(&mut self, out_text: &mut String) {
        if self.n8 < DTMF_N as i64 {
            return;
        }
        let mut win = Vec::new();
        Self::tail(&self.ring, self.n8, DTMF_N, &mut win);
        let e: f64 = win.iter().map(|&v| (v as f64) * (v as f64)).sum();
        let mut cand = None;
        if e / DTMF_N as f64 >= 900.0 {
            let nf = 2.0 / DTMF_N as f64;
            let pr: Vec<f64> = DTMF_ROWS
                .iter()
                .map(|&f| nf * goertzel(&win, f, K_RATE) / e)
                .collect();
            let pc: Vec<f64> = DTMF_COLS
                .iter()
                .map(|&f| nf * goertzel(&win, f, K_RATE) / e)
                .collect();
            let br = (0..4).fold(0, |b, i| if pr[i] > pr[b] { i } else { b });
            let bc = (0..4).fold(0, |b, i| if pc[i] > pc[b] { i } else { b });
            let sr = (0..4)
                .filter(|&i| i != br)
                .map(|i| pr[i])
                .fold(0.0, f64::max);
            let sc = (0..4)
                .filter(|&i| i != bc)
                .map(|i| pc[i])
                .fold(0.0, f64::max);
            let twist = pc[bc] / pr[br].max(1e-12);
            if pr[br] + pc[bc] >= 0.6
                && pr[br] >= 0.12
                && pc[bc] >= 0.12
                && pr[br] >= 4.0 * sr
                && pc[bc] >= 4.0 * sc
                && twist > 0.12
                && twist < 8.0
            {
                cand = Some(br * 4 + bc);
            }
        }
        if let Some(c) = cand {
            self.dtmf_other_until = self.now() + 0.15;
            self.dtmf_gone = 0;
            if Some(c) == self.dtmf_cand {
                self.dtmf_run += 1;
            } else {
                self.dtmf_cand = Some(c);
                self.dtmf_run = 1;
                self.dtmf_done = false;
            }
            if self.dtmf_run >= 3 && !self.dtmf_done {
                self.dtmf_done = true;
                let key = DTMF_KEYS[c];
                if self.dtmf_string.len() < 64 {
                    self.dtmf_string.push(key);
                }
                out_text.push(key);
                self.dtmf_last = self.now();
            }
        } else {
            if self.dtmf_cand.is_some() {
                self.dtmf_gone += 1;
                if self.dtmf_gone >= 2 {
                    self.dtmf_cand = None;
                    self.dtmf_run = 0;
                    self.dtmf_done = false;
                }
            }
            if !self.dtmf_string.is_empty() && self.now() - self.dtmf_last > 2.5 {
                let s = std::mem::take(&mut self.dtmf_string);
                out_text.push('\n');
                let d = Decode::new(self.id(), format!("DTMF {s}"))
                    .field("kind", "DTMF")
                    .field("keys", &s);
                self.event(d);
            }
        }
    }

    // ---- five-tone sequential
    fn seq_hop(&mut self) {
        if self.n8 < SEQ_N as i64 {
            return;
        }
        let mut win = Vec::new();
        Self::tail(&self.ring, self.n8, SEQ_N, &mut win);
        let mean = win.iter().map(|&v| v as f64).sum::<f64>() / SEQ_N as f64;
        for v in win.iter_mut() {
            *v -= mean as f32;
        }
        let e: f64 = win.iter().map(|&v| (v as f64) * (v as f64)).sum();
        let mut cand = None;
        if self.now() > self.dtmf_other_until && e / SEQ_N as f64 >= 900.0 {
            let nf = 2.0 / SEQ_N as f64;
            let mut bp = 0.0;
            for (i, &f) in self.pool.iter().enumerate() {
                let q = nf * goertzel(&win, f, K_RATE) / e;
                if q > bp {
                    bp = q;
                    cand = Some(i);
                }
            }
            if bp < 0.55 {
                cand = None;
            }
        }
        if cand == self.sq_cur {
            self.sq_run += 1;
            self.sq_pend = None;
            self.sq_pend_run = 0;
        } else if self.sq_pend == Some(cand) {
            self.sq_pend_run += 1;
            if self.sq_pend_run >= 2 {
                if let Some(cur) = self.sq_cur
                    && (2..=40).contains(&self.sq_run)
                {
                    self.segs.push(Seg {
                        pool: cur,
                        dwell_ms: self.sq_run * 1000 * SEQ_HOP / K_RATE as i64 + 8,
                    });
                }
                self.sq_cur = cand;
                self.sq_run = self.sq_pend_run;
                self.sq_pend = None;
                self.sq_pend_run = 0;
                self.sq_silent = 0;
            }
        } else {
            self.sq_pend = Some(cand);
            self.sq_pend_run = 1;
        }
        if self.sq_run > 40 {
            self.segs.clear();
        }
        if self.sq_cur.is_none() {
            self.sq_silent += 1;
        } else {
            self.sq_silent = 0;
        }
        if !self.segs.is_empty()
            && self.sq_cur.is_none()
            && self.sq_silent * SEQ_HOP * 1000 / K_RATE as i64 > 160
        {
            self.close_seq();
        } else if self.segs.len() > 12 {
            self.segs.clear();
        }
    }

    fn close_seq(&mut self) {
        let s = std::mem::take(&mut self.segs);
        if s.len() < 3 {
            return;
        }
        let mut dw: Vec<i64> = s.iter().map(|g| g.dwell_ms).collect();
        dw.sort();
        let med = dw[dw.len() / 2];
        let mut c: Vec<(usize, String, String)> = Vec::new();
        for (si, st) in SEQ_SETS.iter().enumerate() {
            let (mut d, mut raw, mut prev) = (String::new(), String::new(), '?');
            let mut all = true;
            for g in &s {
                let f = self.pool[g.pool];
                let mut sym = None;
                for k in 0..10 {
                    if (st.digit[k] - f).abs() < 0.5 {
                        sym = Some(k);
                    }
                }
                if (st.rep - f).abs() < 0.5 {
                    sym = Some(10);
                }
                match sym {
                    None => {
                        all = false;
                        break;
                    }
                    Some(10) => {
                        d.push(prev);
                        raw.push('E');
                    }
                    Some(k) => {
                        prev = (b'0' + k as u8) as char;
                        d.push(prev);
                        raw.push(prev);
                    }
                }
            }
            if all {
                c.push((si, d, raw));
            }
        }
        if c.is_empty() {
            return;
        }
        let score = |k: usize| {
            (med as f64 - SEQ_SETS[k].tone_ms).abs() + if k == 0 { 0.0 } else { 0.01 * k as f64 }
        };
        c.sort_by(|a, b| score(a.0).total_cmp(&score(b.0)));
        let also: Vec<&str> = c[1..].iter().map(|x| SEQ_SETS[x.0].name).collect();
        let st = &SEQ_SETS[c[0].0];
        let mut d = Decode::new(self.id(), format!("{} {}", st.name, c[0].1))
            .field("kind", "Selcall")
            .field("standard", st.name)
            .field("digits", &c[0].1)
            .field("tones", s.len())
            .field("tone_ms", med);
        if c[0].2 != c[0].1 {
            d = d.field("sent_as", &c[0].2);
        }
        if !also.is_empty() {
            d = d.field("also_fits", also.join(", "));
        }
        self.event(d);
    }

    // ---- SELCAL
    fn selcal_hop(&mut self) {
        if self.n8 < SEL_N as i64 {
            return;
        }
        let mut win = Vec::new();
        Self::tail(&self.ring, self.n8, SEL_N, &mut win);
        let mut ew = 0.0;
        let tmp: Vec<f32> = win
            .iter()
            .zip(&self.hann800)
            .map(|(&v, &h)| {
                let t = (v as f64 * h) as f32;
                ew += (t as f64) * (t as f64);
                t
            })
            .collect();
        let mut pair = None;
        if self.now() > self.dtmf_other_until && ew / SEL_N as f64 >= 144.0 {
            let nf = 3.0 / SEL_N as f64;
            let dm = self.eff_demod();
            let max_shift = if dm == Demod::Usb || dm == Demod::Lsb {
                25
            } else {
                0
            };
            let mut f = [0f64; 16];
            let mut best_top = -1.0;
            let mut d = -max_shift;
            while d <= max_shift {
                let mut g = [0f64; 16];
                let (mut t1, mut t2) = (0.0, 0.0);
                for k in 0..16 {
                    g[k] = nf * goertzel(&tmp, SELCAL_HZ[k] + d as f64, K_RATE) / ew;
                    if g[k] > t1 {
                        t2 = t1;
                        t1 = g[k];
                    } else if g[k] > t2 {
                        t2 = g[k];
                    }
                }
                if t1 + t2 > best_top {
                    best_top = t1 + t2;
                    f = g;
                }
                d += 5;
            }
            let i1 = (0..16).fold(0, |b, k| if f[k] > f[b] { k } else { b });
            let mut i2 = if i1 == 0 { 1 } else { 0 };
            for k in 0..16 {
                if k != i1 && f[k] > f[i2] {
                    i2 = k;
                }
            }
            let third = (0..16)
                .filter(|&k| k != i1 && k != i2)
                .map(|k| f[k])
                .fold(0.0, f64::max);
            if f[i1] + f[i2] >= 0.65
                && f[i2] >= 0.15
                && f[i2] >= 0.2 * f[i1]
                && third <= 0.25 * f[i2]
            {
                pair = Some(i1.min(i2) * 16 + i1.max(i2));
            }
        }
        if pair == self.sl_cur {
            self.sl_run += 1;
            self.sl_pend = None;
            self.sl_pend_run = 0;
        } else if self.sl_pend == Some(pair) {
            self.sl_pend_run += 1;
            if self.sl_pend_run >= 2 {
                if let Some(cur) = self.sl_cur
                    && self.sl_run >= 11
                {
                    let p: String = [
                        SELCAL_LETTERS[cur / 16] as char,
                        SELCAL_LETTERS[cur % 16] as char,
                    ]
                    .iter()
                    .collect();
                    let end = self.now() - 0.1;
                    if !self.sl_first.is_empty()
                        && end - self.sl_run as f64 * 0.05 - self.sl_first_end < 0.8
                        && p != self.sl_first
                    {
                        let code = format!("{}-{}", self.sl_first, p);
                        self.selcal_event(&code);
                        self.sl_first.clear();
                    } else {
                        self.sl_first = p;
                        self.sl_first_end = end;
                    }
                }
                self.sl_cur = pair;
                self.sl_run = self.sl_pend_run;
                self.sl_pend = None;
                self.sl_pend_run = 0;
            }
        } else {
            self.sl_pend = Some(pair);
            self.sl_pend_run = 1;
        }
        if !self.sl_first.is_empty() && self.now() - self.sl_first_end > 3.0 {
            self.sl_first.clear();
        }
    }

    fn selcal_event(&mut self, code: &str) {
        let hz = selcal_code_tones(code).unwrap_or_default();
        let ac = self
            .aircraft
            .iter()
            .find(|a| a.0 == code)
            .map(|a| a.1.clone());
        let mut d = Decode::new(
            self.id(),
            match &ac {
                Some(a) => format!("SELCAL {code} ({a})"),
                None => format!("SELCAL {code}"),
            },
        )
        .field("kind", "SELCAL")
        .field("code", code)
        .field(
            "tones_hz",
            format!("{:.1} / {:.1} / {:.1} / {:.1}", hz[0], hz[1], hz[2], hz[3]),
        )
        .field("level_db", format!("{:.1}", self.audio_db));
        if self.dial > 0.0 {
            d = d.field("dial_khz", format!("{:.1}", self.dial / 1e3));
        }
        if let Some(a) = ac {
            d = d.field("aircraft", a);
        }
        self.event(d);
    }

    // ---- long tones: the strongest pure tone and two-tone pages
    fn long_hop(&mut self) {
        if self.n8 < LONG_N as i64 {
            return;
        }
        let mut win = Vec::new();
        Self::tail(&self.ring, self.n8, LONG_N, &mut win);
        let mut a: Vec<C64> = win
            .iter()
            .zip(&self.hann512)
            .map(|(&v, &h)| C64::new(v as f64 * h, 0.0))
            .collect();
        let e: f64 = win.iter().map(|&v| (v as f64) * (v as f64)).sum();
        fft(&mut a);
        let pw: Vec<f64> = a[..LONG_N / 2].iter().map(|v| v.norm_sqr()).collect();
        let total: f64 = pw[8..].iter().sum();
        let loud = e / LONG_N as f64 >= 400.0;
        let mut pk = 20;
        for k in 21..225 {
            if pw[k] > pw[pk] {
                pk = k;
            }
        }
        let p3 = pw[pk - 1] + pw[pk] + pw[pk + 1];
        let mut f = 0.0;
        let pure = loud && total > 0.0 && p3 / total >= 0.5 && self.now() > self.dtmf_other_until;
        if pure {
            let (l0, l1, l2) = (
                (pw[pk - 1] + 1e-30).ln(),
                (pw[pk] + 1e-30).ln(),
                (pw[pk + 1] + 1e-30).ln(),
            );
            let den = l0 - 2.0 * l1 + l2;
            let d = if den < -1e-9 {
                0.5 * (l0 - l2) / den
            } else {
                0.0
            };
            f = (pk as f64 + d.clamp(-0.5, 0.5)) * K_RATE / LONG_N as f64;
            self.tone_hz = f;
            self.tone_db =
                db(16.0 * (p3 / 1.125) / ((LONG_N * LONG_N) as f64 * K_FULL * K_FULL)) as f32;
        } else {
            self.tone_hz = 0.0;
            self.tone_db = -200.0;
        }
        let hop_sec = LONG_HOP as f64 / K_RATE;
        let tnow = self.now();
        let tol = |x: f64| 0.015 * x + 6.0;
        if pure && self.lt_f > 0.0 && (f - self.lt_f).abs() <= tol(self.lt_f) {
            self.lt_f += (f - self.lt_f) / (self.lt_run + 1).min(8) as f64;
            self.lt_run += 1;
            self.lt_gone = 0;
            self.lt_pend_run = 0;
        } else if pure {
            if self.lt_pend_run > 0 && (f - self.lt_pend_f).abs() <= tol(self.lt_pend_f) {
                self.lt_pend_run += 1;
            } else {
                self.lt_pend_f = f;
                self.lt_pend_run = 1;
            }
            if self.lt_f <= 0.0 || self.lt_pend_run >= 2 {
                if self.lt_f > 0.0 {
                    self.end_long(tnow - hop_sec * self.lt_pend_run as f64);
                }
                self.lt_f = f;
                self.lt_run = self.lt_pend_run;
                self.lt_start = tnow - hop_sec * self.lt_pend_run as f64;
                self.lt_pend_run = 0;
                self.lt_emitted = false;
                self.lt_gone = 0;
            }
        } else {
            self.lt_pend_run = 0;
            if self.lt_f > 0.0 {
                self.lt_gone += 1;
                if self.lt_gone >= 2 {
                    self.end_long(tnow - hop_sec * 2.0);
                }
            }
        }
        if self.lt_f > 0.0 && self.lt_run >= 3 {
            let dur = tnow - self.lt_start;
            let l = self.lt_last;
            if !self.lt_emitted
                && dur >= 0.8
                && l.f > 0.0
                && self.lt_start - l.end < 0.3
                && (0.25..=2.0).contains(&l.dur)
                && (l.f - self.lt_f).abs() > 0.04 * self.lt_f
            {
                self.lt_emitted = true;
                let d = Decode::new(
                    self.id(),
                    format!("Two-tone page {:.1} + {:.1} Hz", l.f, self.lt_f),
                )
                .field("kind", "2-tone")
                .field("tone_a_hz", format!("{:.1}", l.f))
                .field("tone_b_hz", format!("{:.1}", self.lt_f))
                .field("tone_a_s", format!("{:.1}", l.dur));
                self.event(d);
            }
        }
    }

    fn end_long(&mut self, end: f64) {
        if self.lt_f > 0.0 && self.lt_run >= 3 {
            self.lt_last = LSeg {
                f: self.lt_f,
                dur: (end - self.lt_start).max(0.0),
                end,
            };
        } else if self.lt_f > 0.0 {
            self.lt_last = LSeg {
                f: 0.0,
                dur: 0.0,
                end: -1e9,
            };
        }
        if self.lt_emitted {
            self.lt_last = LSeg {
                f: 0.0,
                dur: 0.0,
                end: -1e9,
            };
        }
        self.lt_emitted = false;
        self.lt_f = 0.0;
        self.lt_run = 0;
        self.lt_gone = 0;
    }

    fn process8(&mut self, x: f32, out_text: &mut String) {
        self.sumsq += (x as f64) * (x as f64);
        self.cntsq += 1;
        self.ring[(self.n8 as usize) & (RING - 1)] = x;
        self.n8 += 1;
        let y = self.lp2.run(self.lp1.run(x as f64)) as f32;
        self.decim_cnt += 1;
        if self.decim_cnt == 8 {
            self.decim_cnt = 0;
            self.ring1k[(self.n1k as usize) & (RING1K - 1)] = y;
            self.n1k += 1;
            if !self.selcal_only && self.n1k % DCS_HOP == 0 {
                self.dcs_hop();
            }
            if !self.selcal_only && self.n1k % CTCSS_HOP == 0 {
                self.ctcss_hop();
            }
        }
        if !self.selcal_only && self.n8 % DTMF_HOP == 0 {
            self.dtmf_hop(out_text);
        }
        if !self.selcal_only && self.n8 % SEQ_HOP == 0 {
            self.seq_hop();
        }
        if self.n8 % SEL_HOP == 0 {
            self.selcal_hop();
        }
        if !self.selcal_only && self.n8 % LONG_HOP == 0 {
            self.long_hop();
        }
        if self.cntsq >= 2000 {
            self.audio_db = db(self.sumsq / self.cntsq as f64 / (K_FULL * K_FULL)) as f32;
            self.sumsq = 0.0;
            self.cntsq = 0;
        }
        if self.listen {
            let target = if self.gate_open || self.selcal_only {
                1.0
            } else {
                0.0
            };
            self.gate_gain += (target - self.gate_gain) * 0.01;
            let v = self.hp_listen.run(x as f64 / K_FULL) as f32 * self.gate_gain;
            self.aud.push(v);
        }
    }

    fn table(&self) -> TableOut {
        let mut rows = vec![vec![
            "Demodulator".to_string(),
            self.eff_demod().name().to_string(),
        ]];
        if !self.selcal_only {
            rows.push(vec![
                "CTCSS".into(),
                match self.ctcss {
                    Some(i) => format!(
                        "{:.1} Hz (measured {:.2} Hz, {:.1} dB)",
                        CTCSS[i], self.ctcss_hz, self.ctcss_db
                    ),
                    None => "-".into(),
                },
            ]);
            rows.push(vec![
                "DCS".into(),
                self.dcs
                    .as_ref()
                    .map_or("-".into(), |d| dcs_name(d.code, d.inverted)),
            ]);
            rows.push(vec!["DTMF".into(), self.dtmf_string.clone()]);
            rows.push(vec![
                "Strongest tone".into(),
                if self.tone_hz > 0.0 {
                    format!("{:.1} Hz, {:.1} dB", self.tone_hz, self.tone_db)
                } else {
                    "-".into()
                },
            ]);
            rows.push(vec![
                "Gate".into(),
                format!(
                    "{} ({})",
                    GATE_NAMES[self.gate as usize],
                    if self.gate_open { "open" } else { "closed" }
                ),
            ]);
        }
        rows.push(vec!["Audio".into(), format!("{:.1} dB", self.audio_db)]);
        for h in self.history.iter().rev().take(20) {
            rows.push(vec!["Heard".into(), h.clone()]);
        }
        TableOut {
            key: self.id().as_str().into(),
            title: if self.selcal_only {
                "SELCAL".into()
            } else {
                "Tone decoders".into()
            },
            columns: vec!["Item".into(), "Value".into()],
            rows,
        }
    }
}

impl Receiver for TonesRx {
    fn mode(&self) -> ModeId {
        self.id()
    }

    fn process(&mut self, iq: &[C32], out: &mut RxOutput) {
        let dm = self.eff_demod();
        let mut text = std::mem::take(&mut self.text);
        for &x in iq {
            let x = clean(x, 1e3);
            if let Some(a) = self.front.push(C64::new(x.re as f64, x.im as f64), dm) {
                let a = if a.is_finite() {
                    a.clamp(-1e5, 1e5)
                } else {
                    0.0
                };
                self.process8(a as f32, &mut text);
            }
        }
        if !iq.is_empty() {
            self.level_db = self.front.take_level_db();
        }
        if !text.is_empty() {
            out.text.push(TextOut {
                channel: "dtmf".into(),
                text: std::mem::take(&mut text),
            });
        }
        self.text = text;
        out.decodes.append(&mut self.pending);
        self.decodes += out.decodes.len() as u64;
        if !self.aud.is_empty() {
            let mut pcm = Vec::with_capacity(self.aud.len() * 6 + 8);
            self.to48.push(&self.aud, K_RATE, false, &mut pcm);
            self.aud.clear();
            out.audio = Some(AudioBlock {
                rate: 48_000,
                channels: 1,
                samples: pcm,
            });
        }
        if self.n8 >= self.next_table {
            self.next_table = self.n8 + 4000;
            out.tables.push(self.table());
        }
    }

    fn status(&self) -> RxStatus {
        let mut parts = vec![self.eff_demod().name().to_string()];
        if let Some(i) = self.ctcss {
            parts.push(format!("CTCSS {:.1} Hz", CTCSS[i]));
        }
        if let Some(d) = &self.dcs {
            parts.push(dcs_name(d.code, d.inverted));
        }
        if let Some(h) = self.history.last() {
            parts.push(format!("last: {h}"));
        }
        RxStatus {
            locked: self.ctcss.is_some() || self.dcs.is_some() || !self.history.is_empty(),
            level_db: self.level_db,
            snr_db: None,
            text: parts.join(", "),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let mut n = TonesRx::new(self.selcal_only);
        n.demod = self.demod;
        n.dial = self.dial;
        n.gate = self.gate;
        n.gate_hz = self.gate_hz;
        n.gate_dcs = self.gate_dcs;
        n.gate_inv = self.gate_inv;
        n.listen = self.listen;
        n.aircraft = std::mem::take(&mut self.aircraft);
        n.history = std::mem::take(&mut self.history);
        n.decodes = self.decodes;
        n.gate_open = n.gate == Gate::Open;
        *self = n;
    }

    fn params(&self) -> Vec<Param> {
        let mut v = vec![
            Param::choice("demod", "Demodulator", self.demod.name(), &DEMOD_NAMES),
            Param::bool("listen", "Listen", self.listen),
        ];
        if self.selcal_only {
            let t: Vec<String> = self
                .aircraft
                .iter()
                .map(|(c, r)| format!("{c} {r}"))
                .collect();
            v.push(Param::text(
                "aircraft",
                "Aircraft (CODE REGISTRATION, comma separated)",
                &t.join(", "),
            ));
        } else {
            v.push(Param::choice(
                "gate",
                "Audio gate",
                GATE_NAMES[self.gate as usize],
                &GATE_NAMES,
            ));
            v.push(Param::float(
                "gate_ctcss",
                "Gate CTCSS tone, Hz",
                self.gate_hz,
                67.0,
                254.1,
            ));
            v.push(Param::text(
                "gate_dcs",
                "Gate DCS code (D023N)",
                &dcs_name(self.gate_dcs, self.gate_inv),
            ));
        }
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "demod" => {
                self.demod =
                    Demod::from_name(value).ok_or_else(|| Error::Format(format!("\"{value}\"")))?;
                self.front = Front::new();
                Ok(())
            }
            "listen" => {
                ParamKind::Bool.check(value)?;
                self.listen = value == "true";
                Ok(())
            }
            "gate" if !self.selcal_only => {
                let i = GATE_NAMES
                    .iter()
                    .position(|g| *g == value)
                    .ok_or_else(|| Error::Format(format!("\"{value}\"")))?;
                self.gate = [Gate::Open, Gate::Any, Gate::Ctcss, Gate::Dcs][i];
                self.gate_hold = 0;
                self.gate_open = self.gate == Gate::Open;
                self.update_gate();
                Ok(())
            }
            "gate_ctcss" if !self.selcal_only => {
                let f: f64 = value
                    .trim()
                    .parse()
                    .map_err(|_| Error::Format(format!("\"{value}\"")))?;
                if !(f.is_finite() && (60.0..=260.0).contains(&f)) {
                    return Err(Error::Format(format!("\"{value}\"")));
                }
                self.gate_hz = f;
                Ok(())
            }
            "gate_dcs" if !self.selcal_only => {
                let v = value.trim().to_ascii_uppercase();
                let v = v.strip_prefix('D').unwrap_or(&v);
                let (num, inv) = if let Some(n) = v.strip_suffix('I') {
                    (n, true)
                } else {
                    (v.strip_suffix('N').unwrap_or(v), false)
                };
                let code: u32 = num
                    .parse()
                    .map_err(|_| Error::Format(format!("\"{value}\"")))?;
                if code > 777 || num.chars().any(|c| c > '7') {
                    return Err(Error::Format(format!("\"{value}\"")));
                }
                self.gate_dcs = code;
                self.gate_inv = inv;
                Ok(())
            }
            "aircraft" if self.selcal_only => {
                let mut t = Vec::new();
                for item in value.split([',', '\n', ';']) {
                    let item = item.trim();
                    if item.is_empty() || item.starts_with('#') {
                        continue;
                    }
                    let mut it = item.split_whitespace();
                    let (Some(c), Some(r)) = (it.next(), it.next()) else {
                        return Err(Error::Format(format!("\"{item}\"")));
                    };
                    let mut c: String = c
                        .chars()
                        .filter(|c| *c != '-')
                        .collect::<String>()
                        .to_ascii_uppercase();
                    if c.len() != 4 || selcal_code_tones(&c).is_none() {
                        return Err(Error::Format(format!("\"{item}\": not a SELCAL code")));
                    }
                    c.insert(2, '-');
                    if t.len() < 10_000 {
                        t.push((c, r.to_string()));
                    }
                }
                self.aircraft = t;
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let d = center + offset;
        self.dial = if d.is_finite() && d > 0.0 { d } else { 0.0 };
    }
}

// ------------------------------------------------------------------ generator

/// A tone scene: analytic audio at 48 kHz (the real part is the audio; amplitude 1 is 5 kHz of FM deviation).
pub struct ToneScene {
    a: Vec<C32>,
    seed: u64,
}

impl ToneScene {
    pub fn new(seed: u64) -> ToneScene {
        ToneScene {
            a: Vec::new(),
            seed,
        }
    }
    pub fn pad(&mut self, sec: f64) {
        let n = (sec * RATE).round() as usize;
        if self.a.len() < n {
            self.a.resize(n, C32::new(0.0, 0.0));
        }
    }
    pub fn seconds(&self) -> f64 {
        self.a.len() as f64 / RATE
    }
    fn add_tone(&mut self, hz: f64, t0: f64, sec: f64, amp: f64, ramp: bool, local_phase: bool) {
        self.pad(t0 + sec);
        let i0 = (t0 * RATE).round() as usize;
        let n = (sec * RATE).round() as usize;
        let r = (RATE * 0.001).max(1.0);
        for i in 0..n {
            let g = if ramp {
                (i as f64 / r).min((n - i) as f64 / r).min(1.0)
            } else {
                1.0
            };
            let k = if local_phase { i } else { i0 + i } as f64;
            let ph = TWO_PI * hz * k / RATE;
            // sin as the real part of -j e^{j ph}
            self.a[i0 + i] += C32::new((amp * g * ph.sin()) as f32, (-amp * g * ph.cos()) as f32);
        }
    }
    pub fn tone(&mut self, hz: f64, t0: f64, sec: f64, amp: f64) {
        self.add_tone(hz, t0, sec, amp, false, false);
    }
    pub fn dcs(&mut self, code: u32, inverted: bool, t0: f64, sec: f64, amp: f64) {
        self.pad(t0 + sec);
        let w = dcs_word(code);
        let i0 = (t0 * RATE).round() as usize;
        let n = (sec * RATE).round() as usize;
        let al = 1.0 - (-TWO_PI * 250.0 / RATE).exp();
        let (mut y1, mut y2) = (0.0, 0.0);
        for i in 0..n {
            let bit = i as f64 / RATE * DCS_BAUD;
            let mut b = (w >> ((bit as u64) % 23)) & 1;
            if inverted {
                b ^= 1;
            }
            let d = if b == 1 { 1.0 } else { -1.0 };
            if i == 0 {
                y1 = d;
                y2 = d;
            }
            y1 += al * (d - y1);
            y2 += al * (y1 - y2);
            // the DCS data is below 300 Hz: its analytic part does not matter for the FM path
            self.a[i0 + i].re += (amp * y2) as f32;
        }
    }
    pub fn dtmf(&mut self, keys: &str, t0: f64, tone_sec: f64, gap: f64, amp: f64) {
        let mut t = t0;
        for k in keys.chars() {
            if let Some(i) = DTMF_KEYS.iter().position(|&c| c == k) {
                self.tone(DTMF_ROWS[i / 4], t, tone_sec, amp * 0.5);
                self.tone(DTMF_COLS[i % 4], t, tone_sec, amp * 0.5);
            }
            t += tone_sec + gap;
        }
    }
    pub fn sequential(&mut self, set: &str, digits: &str, t0: f64, tone_ms: f64, amp: f64) {
        let Some(st) = SEQ_SETS.iter().find(|s| s.id == set) else {
            return;
        };
        let mut t = t0;
        let mut prev = None;
        for c in digits.chars() {
            let Some(d) = c.to_digit(10) else { continue };
            let f = if prev == Some(c) {
                st.rep
            } else {
                st.digit[d as usize]
            };
            self.add_tone(f, t, tone_ms / 1000.0, amp, true, true);
            t += tone_ms / 1000.0;
            prev = Some(c);
        }
    }
    pub fn selcal(&mut self, code: &str, t0: f64, amp: f64) {
        let c: Vec<char> = code.chars().filter(|c| *c != '-').collect();
        for p in 0..c.len() / 2 {
            let t = t0 + p as f64 * 1.2;
            for q in 0..2 {
                if let Some(i) = selcal_idx(c[2 * p + q]) {
                    self.tone(SELCAL_HZ[i], t, 1.0, amp * 0.5);
                }
            }
        }
    }
    pub fn two_tone(&mut self, a: f64, b: f64, t0: f64, sa: f64, sb: f64, amp: f64) {
        self.tone(a, t0, sa, amp);
        self.tone(b, t0 + sa, sb, amp);
    }
    /// A voice-like sound: a wandering pitch with formants near 500, 1500 and 2500 Hz and a syllable rhythm.
    pub fn speech(&mut self, t0: f64, sec: f64, amp: f64) {
        self.pad(t0 + sec);
        let mut rng = Noise::new(self.seed ^ (t0 * 1000.0) as u64);
        let i0 = (t0 * RATE).round() as usize;
        let n = (sec * RATE).round() as usize;
        let mut ph = 0.0;
        let mut f0 = 100.0 + 40.0 * rng.uniform();
        let mut target = f0;
        for i in 0..n {
            let t = i as f64 / RATE;
            if i % (RATE * 0.08) as usize == 0 {
                target = 85.0 + 120.0 * rng.uniform();
            }
            f0 += (target - f0) * 0.0006 * 8.0;
            ph += TWO_PI * f0 / RATE;
            let syl = 0.5 + 0.5 * (TWO_PI * 3.7 * t + 1.3 * (TWO_PI * 0.9 * t).sin()).sin();
            let mut v = C64::new(0.0, 0.0);
            for h in 1..=24 {
                let fh = f0 * h as f64;
                if fh > 3400.0 {
                    break;
                }
                let env = (-((fh - 500.0) / 350.0).powi(2)).exp()
                    + 0.6 * (-((fh - 1500.0) / 500.0).powi(2)).exp()
                    + 0.3 * (-((fh - 2500.0) / 600.0).powi(2)).exp()
                    + 0.25 / h as f64;
                v += C64::from_polar(env, h as f64 * ph - std::f64::consts::FRAC_PI_2);
            }
            let s = v * (amp * 0.22 * syl);
            self.a[i0 + i] += C32::new(s.re as f32, s.im as f32);
        }
    }
    /// The demonstration scene of the Tones mode: CTCSS under speech, DCS, DTMF, ZVEI1, SELCAL and a two-tone page.
    pub fn demo(seed: u64) -> ToneScene {
        let mut s = ToneScene::new(seed);
        s.tone(123.0, 0.0, 10.0, 0.12);
        s.speech(2.0, 2.2, 0.4);
        s.speech(5.0, 3.0, 0.4);
        s.dcs(23, false, 10.2, 7.6, 0.15);
        s.dtmf("159#", 18.5, 0.12, 0.1, 0.5);
        s.sequential("zvei1", "12345", 22.0, 70.0, 0.5);
        s.selcal("AMCP", 24.5, 0.5);
        s.two_tone(682.5, 1000.0, 29.5, 1.0, 3.0, 0.5);
        s.pad(36.0);
        s
    }
    /// The demonstration scene of the SELCAL mode: voice, three calls (one code twice) with voice between.
    pub fn selcal_demo(seed: u64) -> ToneScene {
        let mut s = ToneScene::new(seed);
        s.speech(0.5, 3.0, 0.4);
        s.selcal("AMCP", 4.0, 0.5);
        s.speech(8.0, 2.0, 0.4);
        s.selcal("DHKS", 10.5, 0.5);
        s.speech(14.5, 2.0, 0.4);
        s.selcal("AMCP", 17.0, 0.5);
        s.pad(22.0);
        s
    }
}

pub struct TonesGen {
    id: ModeId,
    audio: Vec<C32>,
    /// FM, USB, LSB or AM.
    demod: Demod,
    pos: usize,
    th: f64,
    cfo: f64,
    sigma: f64,
    amp: f64,
    rng: Noise,
}

impl TonesGen {
    /// `snr_db`: FM carrier over noise in 25 kHz; SSB / AM: audio power over noise in 3 kHz.
    pub fn new(
        id: ModeId,
        scene: ToneScene,
        demod: Demod,
        snr_db: f64,
        cfo_hz: f64,
        seed: u64,
    ) -> TonesGen {
        let amp = 0.4;
        let sigma = if snr_db < 90.0 {
            match demod {
                Demod::Fm | Demod::Auto => {
                    (amp * amp * RATE / 25_000.0 / 10f64.powf(snr_db / 10.0) / 2.0).sqrt()
                }
                _ => {
                    let p = scene.a.iter().map(|v| v.norm_sqr() as f64).sum::<f64>()
                        / scene.a.len().max(1) as f64;
                    let p = if demod == Demod::Am {
                        p / 2.0 * 0.25
                    } else {
                        p * 0.25
                    };
                    (p.max(1e-6) * amp * amp / 0.16 * RATE
                        / 3000.0
                        / 10f64.powf(snr_db / 10.0)
                        / 2.0)
                        .sqrt()
                }
            }
        } else {
            0.0
        };
        let mut audio = scene.a;
        if audio.is_empty() {
            audio.push(C32::new(0.0, 0.0));
        }
        TonesGen {
            id,
            audio,
            demod,
            pos: 0,
            th: 0.0,
            cfo: cfo_hz,
            sigma,
            amp,
            rng: Noise::new(seed),
        }
    }
}

impl Generator for TonesGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [C32]) {
        let w = TWO_PI * self.cfo / RATE;
        for o in out.iter_mut() {
            let v = self.audio[self.pos];
            self.pos = (self.pos + 1) % self.audio.len();
            let s = match self.demod {
                Demod::Fm | Demod::Auto => {
                    self.th = (self.th + TWO_PI * 5000.0 * v.re as f64 / RATE + w) % TWO_PI;
                    C64::from_polar(self.amp, self.th)
                }
                Demod::Usb | Demod::Lsb | Demod::Am => {
                    self.th = (self.th + w) % TWO_PI;
                    let b = match self.demod {
                        Demod::Usb => C64::new(v.re as f64, v.im as f64) * 0.5,
                        Demod::Lsb => C64::new(v.re as f64, -v.im as f64) * 0.5,
                        _ => C64::new(0.5 + 0.5 * v.re as f64, 0.0),
                    };
                    b * C64::from_polar(self.amp, self.th)
                }
            };
            let s = if self.sigma > 0.0 {
                s + self.rng.cgauss(self.sigma)
            } else {
                s
            };
            *o = C32::new(s.re as f32, s.im as f32);
        }
    }
}

pub fn tones_test_gen() -> TonesGen {
    TonesGen::new(TONES_ID, ToneScene::demo(1), Demod::Fm, 25.0, 0.0, 1)
}

pub fn selcal_test_gen() -> TonesGen {
    // the SELCAL mode is tuned to 8.891 MHz (HF, upper sideband) by default
    TonesGen::new(
        SELCAL_ID,
        ToneScene::selcal_demo(1),
        Demod::Usb,
        20.0,
        0.0,
        1,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(rx: &mut TonesRx, g: &mut TonesGen, secs: f64, block: usize) -> Vec<Decode> {
        let mut out = RxOutput::default();
        let mut v = Vec::new();
        let mut buf = vec![C32::default(); block];
        let mut done = 0;
        while done < (secs * RATE) as usize {
            g.generate(&mut buf);
            out.clear();
            rx.process(&buf, &mut out);
            v.append(&mut out.decodes);
            done += block;
        }
        v
    }

    fn sums(d: &[Decode]) -> Vec<String> {
        d.iter().map(|x| x.summary.clone()).collect()
    }

    #[test]
    fn protocol_tables() {
        assert_eq!(dcs_word(23) & 0xFFF, 0x800 | 0o23);
        for &c in &DCS_STD {
            let w = dcs_word(c);
            let h = dcs_decode(w).unwrap();
            assert_eq!((h.code, h.inverted), (c, false), "{c}");
            // any rotation reads the same
            assert_eq!(dcs_decode(rotl23(w, 7)).unwrap().code, c);
        }
        assert!(seq_pool().windows(2).all(|w| w[1] > w[0]));
        assert_eq!(selcal_code_tones("AM-CP").unwrap()[0], 312.6);
        assert!(selcal_code_tones("AI-CP").is_none());
        assert_eq!(ctcss_index(123.3), Some(18));
    }

    #[test]
    fn demo_scene_fm() {
        for (snr, cfo) in [(25.0, 0.0), (15.0, 2500.0)] {
            let mut g = TonesGen::new(TONES_ID, ToneScene::demo(1), Demod::Fm, snr, cfo, 3);
            let mut rx = TonesRx::new(false);
            let d = sums(&run(&mut rx, &mut g, 36.0, 4096));
            for want in [
                "CTCSS 123.0 Hz",
                "DCS D023N",
                "DTMF 159#",
                "ZVEI1 / PZVEI 12345",
                "SELCAL AM-CP",
                "Two-tone page",
            ] {
                assert!(
                    d.iter().any(|s| s.starts_with(want)),
                    "snr {snr} cfo {cfo}: {want} missing in {d:?}"
                );
            }
            assert!(d.len() <= 8, "extra decodes {d:?}");
        }
    }

    #[test]
    fn other_sets_and_codes() {
        let mut s = ToneScene::new(2);
        s.sequential("ccir", "11223", 0.5, 100.0, 0.5);
        s.sequential("eea", "90817", 2.0, 40.0, 0.5);
        s.tone(254.1, 3.0, 4.0, 0.12);
        s.dcs(754, true, 7.5, 4.0, 0.15);
        s.pad(12.0);
        let mut g = TonesGen::new(TONES_ID, s, Demod::Fm, 20.0, 0.0, 5);
        let mut rx = TonesRx::new(false);
        let dd = run(&mut rx, &mut g, 12.0, 4096);
        let d = sums(&dd);
        for want in ["CCIR 11223", "EEA 90817", "CTCSS 254.1 Hz"] {
            assert!(
                d.iter().any(|s| s.starts_with(want)),
                "{want} missing in {d:?}"
            );
        }
        // D754I is the same waveform as D116N: the normal polarity is reported, the other reading named
        let dcs = dd
            .iter()
            .find(|x| x.summary.starts_with("DCS"))
            .expect("no DCS");
        assert!(
            dcs.summary == "DCS D754I" || dcs.fields.iter().any(|f| f.1 == "D754I"),
            "{dcs:?}"
        );
    }

    #[test]
    fn selcal_usb_am_and_offsets() {
        for (dm, dial, snr, cfo) in [
            (Demod::Usb, 8.891e6, 10.0, 0.0),
            (Demod::Usb, 8.891e6, 15.0, 20.0),
            (Demod::Lsb, 0.0, 15.0, -15.0),
            (Demod::Am, 131.0e6, 10.0, 300.0),
        ] {
            let mut g = TonesGen::new(SELCAL_ID, ToneScene::selcal_demo(4), dm, snr, cfo, 7);
            let mut rx = TonesRx::new(true);
            rx.set_tuning(dial, 0.0);
            if dm == Demod::Lsb {
                rx.set_param("demod", "LSB").unwrap();
            }
            rx.set_param("aircraft", "AMCP G-ABCD, DH-KS N123").unwrap();
            let d = sums(&run(&mut rx, &mut g, 22.0, 4096));
            assert_eq!(
                d,
                vec![
                    "SELCAL AM-CP (G-ABCD)",
                    "SELCAL DH-KS (N123)",
                    "SELCAL AM-CP (G-ABCD)"
                ],
                "{dm:?} snr {snr} cfo {cfo}"
            );
        }
    }

    #[test]
    fn speech_and_noise_are_quiet() {
        let mut s = ToneScene::new(9);
        s.speech(0.0, 8.0, 0.5);
        let mut g = TonesGen::new(TONES_ID, s, Demod::Fm, 20.0, 0.0, 2);
        let mut rx = TonesRx::new(false);
        let d = run(&mut rx, &mut g, 8.0, 4096);
        assert!(d.is_empty(), "{:?}", sums(&d));
        let mut rx = TonesRx::new(false);
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        rx.process(&vec![C32::new(f32::NAN, f32::INFINITY); 5000], &mut out);
        let mut n = Noise::new(1);
        let v: Vec<C32> = (0..(4.0 * RATE) as usize)
            .map(|_| C32::new(n.gauss() as f32, n.gauss() as f32))
            .collect();
        rx.process(&v, &mut out);
        assert!(out.decodes.is_empty(), "{:?}", sums(&out.decodes));
        assert!(rx.set_param("gate", "nope").is_err());
        assert!(rx.set_param("gate_dcs", "D089N").is_err());
        rx.set_param("gate_dcs", "D023N").unwrap();
    }

    #[test]
    fn gate_follows_the_code() {
        let mut s = ToneScene::new(3);
        s.tone(100.0, 0.0, 3.0, 0.12);
        s.speech(0.0, 6.0, 0.4);
        s.tone(88.5, 3.2, 2.8, 0.12);
        let mut g = TonesGen::new(TONES_ID, s, Demod::Fm, 25.0, 0.0, 1);
        let mut rx = TonesRx::new(false);
        rx.set_param("gate", "CTCSS tone").unwrap();
        rx.set_param("gate_ctcss", "100").unwrap();
        run(&mut rx, &mut g, 2.5, 4096);
        assert!(rx.gate_open);
        run(&mut rx, &mut g, 3.0, 4096);
        assert!(!rx.gate_open);
    }

    #[test]
    fn block_sizes_agree() {
        let mut res = Vec::new();
        for b in [1usize, 37, 4096] {
            let mut s = ToneScene::new(1);
            s.dtmf("42", 0.2, 0.1, 0.1, 0.5);
            s.selcal("BEHM", 1.0, 0.5);
            s.pad(6.0);
            let mut g = TonesGen::new(TONES_ID, s, Demod::Fm, 25.0, 0.0, 1);
            let mut rx = TonesRx::new(false);
            res.push(sums(&run(&mut rx, &mut g, 6.0, b)));
        }
        assert_eq!(res[0], vec!["DTMF 42", "SELCAL BE-HM"]);
        assert_eq!(res[0], res[1]);
        assert_eq!(res[0], res[2]);
    }
}
