// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Which digital voice system a narrowband signal is, from its frame syncs (after core/src/autodet/autodet_voice.cpp).
//!
//! The signal is low-passed for each symbol rate tried and turned into one soft level per symbol: the phase advance over one
//! symbol period, from the unwrapped phase. For 4FSK that is 2 pi f T (four levels), for pi/4-DQPSK the phase step itself
//! (+-1, +-3 in units of pi/4), for GMSK two levels. The symbol timing is the phase (of eight per symbol) with the most level
//! energy, chosen per block of 256 symbols; the levels are normalised per block (mean removed, mean magnitude 2). The frame
//! syncs are then searched with a symbol-error count (at most L/8 wrong; short syncs exact or one off and only when another hit
//! is a whole number of frames away), both polarities, and the evidence (hits times sync length) decides.

use crate::tetra::phy::{TRAIN_N, TRAIN_P, TRAIN_Y, dibit_phase};
use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;
use std::sync::OnceLock;

const PHASES: usize = 8;
const BLOCK: usize = 256;
/// Least share of mid levels (+-2) in the four-level reading of a two-level (GMSK, 2FSK) signal. A two-level signal
/// gives about all its symbols there; a four-level signal about a quarter or less.
const MIN_MID_TWO_LEVEL: f64 = 0.35;

/// The systems told apart.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash)]
pub enum Sys {
    Dmr,
    P25,
    Nxdn96,
    Nxdn48,
    Dpmr,
    Ysf,
    Dstar,
    Tetra,
}

pub const ALL: [Sys; 8] = [
    Sys::Dmr,
    Sys::P25,
    Sys::Nxdn96,
    Sys::Nxdn48,
    Sys::Dpmr,
    Sys::Ysf,
    Sys::Dstar,
    Sys::Tetra,
];

impl Sys {
    pub fn name(self) -> &'static str {
        match self {
            Sys::Dmr => "DMR",
            Sys::P25 => "P25 phase 1",
            Sys::Nxdn96 => "NXDN 9600",
            Sys::Nxdn48 => "NXDN 4800",
            Sys::Dpmr => "dPMR",
            Sys::Ysf => "Yaesu System Fusion",
            Sys::Dstar => "D-STAR",
            Sys::Tetra => "TETRA",
        }
    }
    /// Decoded by this crate.
    pub fn decoded(self) -> bool {
        matches!(self, Sys::Dmr | Sys::P25 | Sys::Tetra)
    }
    fn need_hits(self) -> usize {
        if matches!(self, Sys::P25 | Sys::Dstar) {
            2
        } else {
            3
        }
    }
    fn index(self) -> usize {
        ALL.iter().position(|&s| s == self).unwrap_or(0)
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Verdict {
    Sure,
    Likely,
    Unsure,
}

/// The finding for one analysis window.
#[derive(Clone, Debug)]
pub struct Finding {
    pub sys: Option<Sys>,
    pub verdict: Verdict,
    pub confidence: f64,
    pub hits: usize,
    pub baud: f64,
    pub inverted: bool,
    pub dev_hz: f64,
    pub why: String,
}

struct Pattern {
    sys: Sys,
    what: &'static str,
    p: Vec<i8>,
    two_level: bool,
    period: i64,
}

struct RateSet {
    baud: f64,
    two_level: bool,
    cut_hz: f64,
    pats: Vec<Pattern>,
}

/// Dibit -> level of dPMR and System Fusion (1 -> +3, 0 -> +1, 2 -> -1, 3 -> -3).
fn dibit_level(d: u64) -> i8 {
    match d & 3 {
        0 => 1,
        1 => 3,
        2 => -1,
        _ => -3,
    }
}

fn word_levels(w: u64, n: usize) -> Vec<i8> {
    (0..n)
        .map(|i| dibit_level(w >> (2 * (n - 1 - i))))
        .collect()
}

pub const NXDN_FSW: [i8; 10] = [-3, 1, -3, 3, -3, -3, 3, 3, -1, 3];
pub const NXDN_FRAME: usize = 192;
pub const DPMR_FS1: u64 = 0x57FF_5F75_D577;
pub const DPMR_FS2: u64 = 0x5FF7D7;
pub const DPMR_FS3: u64 = 0x7DFF_D5F5_5D5F;
pub const DPMR_FS4: u64 = 0xFD55_F5DF_7FDD;
pub const DPMR_FRAME: usize = 192;
pub const YSF_SYNC: u64 = 0xD4_71C9_634D;
pub const DSTAR_SYNC: [u8; 24] = [
    1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 1, 0, 1, 0, 0, 0, 1, 1, 0, 1, 0, 0, 0,
];
pub const DSTAR_PERIOD: usize = 21 * 96;

pub fn dpmr_levels(w: u64, n: usize) -> Vec<i8> {
    word_levels(w, n)
}

pub fn ysf_levels() -> Vec<i8> {
    word_levels(YSF_SYNC, 20)
}

fn dmr_sync(k: usize) -> Vec<i8> {
    let mut p = [0i8; 24];
    rusty_air_sdr_dmr::burst::sync_symbols(k as i32, &mut p);
    p.to_vec()
}

fn rate_sets() -> &'static [RateSet] {
    static S: OnceLock<Vec<RateSet>> = OnceLock::new();
    S.get_or_init(|| {
        let mut r4 = RateSet {
            baud: 4800.0,
            two_level: false,
            cut_hz: 5500.0,
            pats: Vec::new(),
        };
        for k in 0..rusty_air_sdr_dmr::burst::SYNC_COUNT {
            r4.pats.push(Pattern {
                sys: Sys::Dmr,
                what: "DMR sync",
                p: dmr_sync(k),
                two_level: false,
                period: 0,
            });
        }
        r4.pats.push(Pattern {
            sys: Sys::P25,
            what: "P25 frame sync",
            p: crate::p25::signal::SYNC.to_vec(),
            two_level: false,
            period: 0,
        });
        r4.pats.push(Pattern {
            sys: Sys::Nxdn96,
            what: "NXDN frame sync word",
            p: NXDN_FSW.to_vec(),
            two_level: false,
            period: NXDN_FRAME as i64,
        });
        r4.pats.push(Pattern {
            sys: Sys::Ysf,
            what: "System Fusion frame sync",
            p: ysf_levels(),
            two_level: false,
            period: 0,
        });
        let mut r2 = RateSet {
            baud: 2400.0,
            two_level: false,
            cut_hz: 3000.0,
            pats: Vec::new(),
        };
        r2.pats.push(Pattern {
            sys: Sys::Nxdn48,
            what: "NXDN frame sync word",
            p: NXDN_FSW.to_vec(),
            two_level: false,
            period: NXDN_FRAME as i64,
        });
        for w in [DPMR_FS1, DPMR_FS3, DPMR_FS4] {
            r2.pats.push(Pattern {
                sys: Sys::Dpmr,
                what: "dPMR frame sync",
                p: word_levels(w, 24),
                two_level: false,
                period: 0,
            });
        }
        r2.pats.push(Pattern {
            sys: Sys::Dpmr,
            what: "dPMR frame sync 2",
            p: word_levels(DPMR_FS2, 12),
            two_level: false,
            period: 2 * DPMR_FRAME as i64,
        });
        let rd = RateSet {
            baud: 4800.0,
            two_level: true,
            cut_hz: 4000.0,
            pats: vec![Pattern {
                sys: Sys::Dstar,
                what: "D-STAR data sync",
                p: DSTAR_SYNC
                    .iter()
                    .map(|&b| if b != 0 { 1 } else { -1 })
                    .collect(),
                two_level: true,
                period: DSTAR_PERIOD as i64,
            }],
        };
        let dib =
            |b: &[u8]| -> Vec<i8> { b.chunks(2).map(|c| dibit_phase(c[0], c[1]) as i8).collect() };
        let rt = RateSet {
            baud: 18000.0,
            two_level: false,
            cut_hz: 13000.0,
            pats: vec![
                Pattern {
                    sys: Sys::Tetra,
                    what: "TETRA synchronisation training sequence",
                    p: dib(&TRAIN_Y),
                    two_level: false,
                    period: 0,
                },
                Pattern {
                    sys: Sys::Tetra,
                    what: "TETRA normal training sequence",
                    p: dib(&TRAIN_N),
                    two_level: false,
                    period: 255,
                },
                Pattern {
                    sys: Sys::Tetra,
                    what: "TETRA normal training sequence 2",
                    p: dib(&TRAIN_P),
                    two_level: false,
                    period: 255,
                },
            ],
        };
        vec![r4, r2, rd, rt]
    })
}

mod levels;
use levels::*;

#[derive(Default, Clone)]
struct Evidence {
    hits: usize,
    weight: f64,
    pol: f32,
    baud: f64,
    unit_rad: f64,
    errs: Vec<usize>,
    what: &'static str,
}

/// Classifies `z` (complex baseband at `rate`, the signal near 0 Hz).
pub fn classify(z: &[Complex32], rate: f64) -> Finding {
    let mut ev: Vec<Evidence> = vec![Evidence::default(); ALL.len()];
    let (mut best_eye, mut best_eye_baud, mut eye_unit) = (0.0, 0.0, 0.0);
    // the share of mid levels (+-2) of the four-level reading at each symbol rate
    let mut mid_at: Vec<(f64, f64)> = Vec::new();
    for rs in rate_sets() {
        if rate < rs.baud * 3.5 {
            continue;
        }
        let Some(l) = levels(&lowpass(z, rate, rs.cut_hz), rate, rs.baud, rs.two_level) else {
            continue;
        };
        if !rs.two_level {
            mid_at.push((rs.baud, l.mid));
            if l.eye > best_eye {
                best_eye = l.eye;
                best_eye_baud = rs.baud;
                eye_unit = l.unit_rad;
            }
        }
        // A four-level signal (P25, DMR) read as two levels matches a two-level sync on its signs only; a P25 control
        // channel repeats its frames, so a chance match repeats at the D-STAR frame period too. A two-level signal read
        // as four levels sits at +-2: a two-level sync is only searched when the four-level reading says so.
        let four_level = mid_at
            .iter()
            .any(|&(b, m)| b == rs.baud && m < MIN_MID_TWO_LEVEL);
        for pt in &rs.pats {
            if !pt.two_level && l.mid > 0.5 {
                continue;
            }
            if pt.two_level && four_level {
                continue;
            }
            let h = search(&l.s, pt);
            if h.n == 0 {
                continue;
            }
            let e = &mut ev[pt.sys.index()];
            if h.n > e.hits {
                e.pol = h.pol;
                e.what = pt.what;
            }
            e.hits += h.n;
            e.baud = rs.baud;
            e.unit_rad = l.unit_rad;
            e.weight += h.n as f64 * pt.p.len() as f64 * if pt.two_level { 0.5 } else { 1.0 };
            e.errs.extend_from_slice(&h.errs);
        }
    }
    let mut order: Vec<usize> = (0..ALL.len()).filter(|&i| ev[i].hits > 0).collect();
    order.sort_by(|&a, &b| ev[b].weight.total_cmp(&ev[a].weight));
    if let Some(&bi) = order.first() {
        let e = &ev[bi];
        let sys = ALL[bi];
        let second = order.get(1).copied();
        let (h2, w2) = second.map_or((0, 0.0), |s| (ev[s].hits, ev[s].weight));
        let need = sys.need_hits();
        let (mut verdict, mut conf): (Verdict, f64) = if e.hits >= need && w2 * 4.0 <= e.weight {
            (
                Verdict::Sure,
                if e.hits >= 2 * need && w2 * 10.0 <= e.weight {
                    0.99
                } else {
                    0.95
                },
            )
        } else if e.hits >= need || (e.hits >= 2 && w2 * 2.0 <= e.weight) {
            (Verdict::Likely, 0.8)
        } else {
            (Verdict::Unsure, 0.45)
        };
        if w2 > 0.0 && verdict != Verdict::Sure {
            conf = conf.min(e.weight / (e.weight + w2));
        }
        if verdict == Verdict::Likely && conf < 0.6 {
            verdict = Verdict::Unsure;
        }
        let mut errs = e.errs.clone();
        errs.sort_unstable();
        let med = errs.get(errs.len() / 2).copied().unwrap_or(0);
        let fsk = !matches!(sys, Sys::Tetra | Sys::Dstar);
        let dev_hz = if fsk {
            3.0 * e.unit_rad * e.baud / (2.0 * PI)
        } else {
            0.0
        };
        let mut why = format!(
            "{} found {} time{} (median {} symbol error{}), {:.0} Bd",
            e.what,
            e.hits,
            if e.hits == 1 { "" } else { "s" },
            med,
            if med == 1 { "" } else { "s" },
            e.baud
        );
        if dev_hz > 0.0 {
            why.push_str(&format!(", outer deviation +-{:.2} kHz", dev_hz / 1e3));
        }
        if e.pol < 0.0 {
            why.push_str(", inverted");
        }
        if let Some(s) = second {
            why.push_str(&format!(
                "; {} sync {} time{}",
                ALL[s].name(),
                h2,
                if h2 == 1 { "" } else { "s" }
            ));
        }
        return Finding {
            sys: Some(sys),
            verdict,
            confidence: conf,
            hits: e.hits,
            baud: e.baud,
            inverted: e.pol < 0.0,
            dev_hz,
            why,
        };
    }
    let why = if best_eye >= 1.25 {
        format!(
            "a digital signal with a {:.0} Bd symbol clock (+-{:.1} kHz), but no frame sync of a known system",
            best_eye_baud,
            3.0 * eye_unit * best_eye_baud / (2.0 * PI) / 1e3
        )
    } else {
        format!("no frame sync and no symbol clock (eye {best_eye:.2})")
    };
    Finding {
        sys: None,
        verdict: Verdict::Unsure,
        confidence: 0.0,
        hits: 0,
        baud: best_eye_baud,
        inverted: false,
        dev_hz: 0.0,
        why,
    }
}
