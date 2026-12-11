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
use rusty_air_sdr_core::{
    AudioBlock, Decode, Error, Generator, ModeId, Param, ParamKind, Receiver, Result, RxOutput,
    RxStatus, TableOut, TextOut,
};

mod codes;
mod keys;
mod long;
mod receiver;
mod scene;
mod subtone;

pub use codes::*;
pub use scene::*;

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
}

#[cfg(test)]
mod tests;
