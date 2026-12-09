// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Protocol Lab: the whole analysis. Several demodulators, both polarities
//! and every line coding are tried; the reading that explains the packets
//! best (a CRC that holds, a sync word that the packets share, a clean baud
//! rate) comes first.

use super::crc::{CrcHit, CrcOptions, search_crc};
use super::demod::{
    Burst, BurstParams, Demod, Soft, demodulate, estimate_baud, find_bursts, slice_bits,
};
use super::fields::{FieldReport, analyse_fields};
use super::frame::{
    Coding, SyncInfo, WHITENINGS, bits_to_bytes, decode_line, find_sync, has_flag, hdlc_frames,
    whiten,
};
use crate::util::{Cf, sanitise};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Candidate {
    pub demod: Demod,
    pub coding: Coding,
    pub invert: bool,
    pub lsb_first: bool,
    pub baud: f64,
    pub baud_quality: f64,
    pub levels: usize,
    pub sync: SyncInfo,
    /// Empty: none.
    pub whitening: String,
    /// Bytes from the sync word on.
    pub packets: Vec<Vec<u8>>,
    pub crc: Vec<CrcHit>,
    pub score: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AnalyseOptions {
    pub demod: Demod,
    /// 0: estimate.
    pub baud: f64,
    pub try_crc: bool,
    pub generic_crc: bool,
    pub bursts: BurstParams,
}

impl Default for AnalyseOptions {
    fn default() -> Self {
        AnalyseOptions {
            demod: Demod::Auto,
            baud: 0.0,
            try_crc: true,
            generic_crc: true,
            bursts: BurstParams::default(),
        }
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Report {
    pub packets_found: usize,
    pub bursts: Vec<Burst>,
    /// Best first.
    pub candidates: Vec<Candidate>,
    pub fields: FieldReport,
    pub note: String,
}

#[derive(Clone, Default)]
struct Stage {
    c: Candidate,
    /// Decoded bits per packet.
    bits: Vec<Vec<u8>>,
    /// Sync start per packet (bit index).
    ss: Vec<Option<usize>>,
    /// How many bits before the sync the first byte starts (a guess).
    delta0: usize,
    hdlc: bool,
    structural: f64,
}

fn pair_fraction_one(p: &[u8], phase: usize) -> f64 {
    let lim = p.len().min(96);
    let (mut good, mut all) = (0, 0);
    let mut i = phase;
    while i + 1 < lim {
        all += 1;
        good += (p[i] != p[i + 1]) as usize;
        i += 2;
    }
    if all > 0 {
        good as f64 / all as f64
    } else {
        0.0
    }
}

/// A catalogue model beats one fitted to the packets; a longer covered range
/// beats a short one.
fn crc_score(h: &CrcHit) -> f64 {
    let named = !h.name.contains("unnamed");
    let base = if h.is_checksum {
        55.0
    } else if named {
        100.0
    } else {
        75.0
    };
    base + 10.0 * h.matches as f64 / h.total.max(1) as f64
        + h.covered_bytes.min(10) as f64 * 0.5
        + if h.init == 0 && h.xorout == 0 {
            1.0
        } else {
            0.0
        }
}

/// The first hit that holds in enough packets.
pub fn best_confident(h: &[CrcHit]) -> Option<usize> {
    h.iter()
        .position(|h| h.total >= 3 && h.matches >= 3 && h.matches * 10 >= h.total * 6)
}

fn to_bytes(s: &Stage, delta: usize, lsb: bool) -> Vec<Vec<u8>> {
    let mut out = Vec::new();
    for (i, b) in s.bits.iter().enumerate() {
        if s.hdlc {
            out.push(bits_to_bytes(b, 0, true));
            continue;
        }
        let Some(st) = s.ss[i] else { continue };
        if st < delta {
            continue;
        }
        out.push(bits_to_bytes(b, st - delta, lsb));
    }
    out
}

/// The catalogue CRCs on every byte grid and bit order (cheap).
fn catalog_pass(s: &mut Stage, o: &AnalyseOptions) {
    s.c.score = s.structural;
    if !o.try_crc {
        return;
    }
    let mut best_delta = s.delta0;
    let mut best_lsb = s.hdlc;
    let mut best_hits = Vec::new();
    let mut best_score = 0;
    let sync_bits = s.c.sync.sync.len();
    let mut co = CrcOptions {
        generic: false,
        ..Default::default()
    };
    for lsb in [false, true] {
        if s.hdlc && lsb {
            continue;
        }
        for d in 0..(if s.hdlc { 1 } else { 8 }) {
            let l = s.hdlc || lsb;
            let bytes = to_bytes(s, d, l);
            if bytes.len() < 3 {
                continue;
            }
            co.max_start = if s.hdlc {
                2
            } else {
                ((d + sync_bits) / 8 + 4).min(12)
            };
            let hint = if s.hdlc {
                0
            } else {
                (d + sync_bits).div_ceil(8)
            };
            let hits = search_crc(&bytes, hint, &co);
            let mut sc = best_confident(&hits)
                .map(|i| hits[i].matches * 10 + if hits[i].is_checksum { 0 } else { 5 })
                .unwrap_or(0);
            if sc > 0 && d == s.delta0 {
                sc += 1;
            }
            if sc > best_score {
                best_score = sc;
                best_delta = d;
                best_lsb = l;
                best_hits = hits;
            }
        }
    }
    s.delta0 = best_delta;
    s.c.lsb_first = best_lsb;
    s.c.packets = to_bytes(s, best_delta, best_lsb);
    if let Some(i) = best_confident(&best_hits) {
        s.c.score += crc_score(&best_hits[i]);
    }
    s.c.crc = best_hits;
}

/// The expensive part, for the candidates with no CRC yet: the whitening
/// sequences, then an unknown polynomial solved from the packets.
fn deep_pass(s: &mut Stage, o: &AnalyseOptions) {
    if !o.try_crc || best_confident(&s.c.crc).is_some() || s.c.packets.len() < 3 {
        return;
    }
    let sync_bits = s.c.sync.sync.len();
    if !s.hdlc {
        for dd in [0i32, -1, 1] {
            let delta = ((s.delta0 as i32 + dd + 8) % 8) as usize;
            let base = to_bytes(s, delta, false);
            if base.len() < 3 {
                continue;
            }
            let from = (delta + sync_bits) / 8;
            for w in WHITENINGS {
                for start in from.saturating_sub(3)..=from + 1 {
                    let mut trial = base.clone();
                    for p in trial.iter_mut() {
                        if p.len() > start {
                            whiten(&mut p[start..], w);
                        }
                    }
                    let wo = CrcOptions {
                        generic: false,
                        min_width: 16,
                        max_slack: 1,
                        max_start: start + 3,
                        ..Default::default()
                    };
                    let hits = search_crc(&trial, start, &wo);
                    if let Some(wi) = best_confident(&hits)
                        && hits[wi].matches == hits[wi].total
                    {
                        s.c.lsb_first = false;
                        s.c.packets = trial;
                        s.c.score += crc_score(&hits[wi]) - 8.0;
                        s.c.crc = hits;
                        s.c.whitening = w.name.into();
                        return;
                    }
                }
            }
        }
    }
    if o.generic_crc {
        for lsb in [false, true] {
            if s.hdlc && lsb {
                continue;
            }
            let l = s.hdlc || lsb;
            let bytes = to_bytes(s, s.delta0, l);
            if bytes.len() < 3 {
                continue;
            }
            let co = CrcOptions {
                generic: true,
                max_start: if s.hdlc {
                    2
                } else {
                    ((s.delta0 + sync_bits) / 8 + 4).min(12)
                },
                ..Default::default()
            };
            let hint = if s.hdlc {
                0
            } else {
                (s.delta0 + sync_bits).div_ceil(8)
            };
            let hits = search_crc(&bytes, hint, &co);
            if let Some(bi) = best_confident(&hits) {
                s.c.lsb_first = l;
                s.c.packets = bytes;
                s.c.score += crc_score(&hits[bi]);
                s.c.crc = hits;
                return;
            }
        }
    }
}

fn dedupe(v: &mut Vec<Candidate>) {
    let mut out: Vec<Candidate> = Vec::new();
    for c in v.drain(..) {
        if !out
            .iter()
            .any(|k| k.coding == c.coding && k.packets == c.packets && k.whitening == c.whitening)
        {
            out.push(c);
        }
    }
    *v = out;
}

/// From bit packets (after the slicer) to staged candidates, one per coding.
fn stages(raw: &[Vec<u8>], base: &Candidate) -> Vec<Stage> {
    let mut out = Vec::new();
    if raw.len() < 2 {
        return out;
    }
    let mut make = |coding: Coding, dec: Vec<Vec<u8>>, hdlc: bool| {
        let mut s = Stage {
            c: base.clone(),
            hdlc,
            ..Default::default()
        };
        s.c.coding = coding;
        if hdlc {
            s.ss = vec![Some(0); dec.len()];
            s.c.sync.found = dec.len();
            s.c.sync.total = dec.len();
            s.structural = 30.0 * dec.len().min(8) as f64 / 8.0 + 10.0;
        } else {
            s.c.sync = find_sync(&dec);
            s.ss = s.c.sync.start.clone();
            if s.c.sync.total > 0 {
                s.structural = 20.0 * s.c.sync.found as f64 / s.c.sync.total as f64
                    + (s.c.sync.sync.len() as f64).min(32.0) / 4.0
                    + if s.c.sync.preamble_bits >= 16 {
                        10.0
                    } else {
                        0.0
                    };
                if s.c.sync.found < 2 {
                    s.structural = 0.0;
                }
            }
            s.delta0 = if s.c.sync.preamble_bits >= 16 {
                s.c.sync.grid_delta
            } else {
                0
            };
        }
        s.bits = dec;
        if s.c.sync.total >= 2 || hdlc {
            out.push(s);
        }
    };
    make(Coding::Nrz, raw.to_vec(), false);
    let d: Vec<Vec<u8>> = raw
        .iter()
        .map(|p| decode_line(p, Coding::Nrzi, 0))
        .collect();
    let with_flag = d.iter().filter(|p| has_flag(p)).count();
    let frames: Vec<Vec<u8>> = d.iter().flat_map(|p| hdlc_frames(p)).collect();
    make(Coding::Nrzi, d.clone(), false);
    if with_flag * 2 >= d.len() && frames.len() >= 2 {
        make(Coding::Hdlc, frames, true);
    }
    // the Manchester family: the pair boundary can fall on either chip
    let mut phase = vec![0usize; raw.len()];
    let mut sum = 0.0;
    for (i, p) in raw.iter().enumerate() {
        let (f0, f1) = (pair_fraction_one(p, 0), pair_fraction_one(p, 1));
        phase[i] = (f1 > f0) as usize;
        sum += f0.max(f1);
    }
    let manchester = sum / raw.len() as f64 >= 0.93;
    if manchester {
        for c in [
            Coding::ManchesterIeee,
            Coding::ManchesterThomas,
            Coding::DiffManchester,
        ] {
            let d: Vec<Vec<u8>> = raw
                .iter()
                .enumerate()
                .map(|(i, p)| decode_line(p, c, phase[i]))
                .collect();
            make(c, d, false);
        }
    }
    if manchester {
        // Almost all chip pairs are valid, so the NRZ and NRZI readings show
        // chips, not bits. A CRC can match chips by chance (the packets are
        // much the same), so these readings must lose to the decoded ones.
        // (Change from the C++.)
        for s in out.iter_mut() {
            if matches!(s.c.coding, Coding::Nrz | Coding::Nrzi) {
                s.structural -= 15.0;
            }
        }
    }
    out
}

fn fields_for(b: &Candidate) -> FieldReport {
    let crc_bytes = best_confident(&b.crc)
        .filter(|i| !b.crc[*i].is_checksum && b.crc[*i].end_slack == 0)
        .map(|i| (b.crc[i].width / 8) as usize)
        .unwrap_or(0);
    analyse_fields(&b.packets, crc_bytes)
}

/// The same analysis from packets whose bits are known already (bit text).
pub fn analyse_packets(raw: &[Vec<u8>], baud: f64, o: &AnalyseOptions) -> Report {
    let mut r = Report {
        packets_found: raw.len(),
        ..Default::default()
    };
    let base = Candidate {
        demod: if o.demod == Demod::Auto {
            Demod::Fsk2
        } else {
            o.demod
        },
        baud,
        baud_quality: 1.0,
        levels: 2,
        ..Default::default()
    };
    let mut st = stages(raw, &base);
    st.sort_by(|a, b| b.structural.total_cmp(&a.structural));
    st.truncate(4);
    for s in st.iter_mut() {
        catalog_pass(s, o);
    }
    st.sort_by(|a, b| b.c.score.total_cmp(&a.c.score));
    for (i, s) in st.iter_mut().enumerate() {
        if i < 2 {
            deep_pass(s, o);
        }
        r.candidates.push(s.c.clone());
    }
    r.candidates.sort_by(|a, b| b.score.total_cmp(&a.score));
    match r.candidates.first() {
        Some(b) => r.fields = fields_for(b),
        None => r.note = "no structure found in the packets".into(),
    }
    r
}

/// Analyse IQ at `fs` samples per second.
pub fn analyse(iq: &[Cf], fs: f64, o: &AnalyseOptions) -> Report {
    let iq = sanitise(iq);
    let mut r = Report {
        bursts: find_bursts(&iq, fs, &o.bursts),
        ..Default::default()
    };
    r.packets_found = r.bursts.len();
    if r.bursts.len() < 2 {
        r.note = if r.bursts.is_empty() {
            "no bursts found: raise the level or choose a stronger signal".into()
        } else {
            "only one burst: at least two packets are needed to compare".into()
        };
        return r;
    }
    let demods: Vec<Demod> = if o.demod == Demod::Auto {
        vec![
            Demod::Ook,
            Demod::Fsk2,
            Demod::Fsk4,
            Demod::Psk2,
            Demod::Psk4,
        ]
    } else {
        vec![o.demod]
    };
    let mut all: Vec<Stage> = Vec::new();
    for d in demods {
        let psk = matches!(d, Demod::Psk2 | Demod::Psk4);
        // phase modulation only when nothing simpler explained the packets
        if o.demod == Demod::Auto && psk && all.iter().any(|s| s.structural >= 40.0) {
            break;
        }
        let soft: Vec<Soft> = r
            .bursts
            .iter()
            .take(64)
            .map(|b| demodulate(&iq[b.start..b.end], d, fs))
            .collect();
        let ptr: Vec<&Soft> = soft.iter().collect();
        let levels = if d == Demod::Fsk4 { 4 } else { 2 };
        let be = estimate_baud(&ptr, fs, levels);
        let baud = if o.baud > 0.0 { o.baud } else { be.baud };
        if baud <= 0.0 || (o.baud <= 0.0 && be.quality < 0.3) {
            continue;
        }
        for inv in [false, true] {
            let raw: Vec<Vec<u8>> = soft
                .iter()
                .map(|s| slice_bits(s, fs, baud, levels, inv))
                .filter(|b| b.len() >= 16)
                .collect();
            let base = Candidate {
                demod: d,
                baud,
                baud_quality: be.quality,
                levels: if d == Demod::Psk4 { 4 } else { levels },
                invert: inv,
                ..Default::default()
            };
            let mut st = stages(&raw, &base);
            st.sort_by(|a, b| b.structural.total_cmp(&a.structural));
            st.truncate(3);
            for mut s in st {
                if s.structural < 8.0 {
                    continue;
                }
                // differential and Manchester readings do not depend on the polarity
                if inv && s.c.coding != Coding::Nrz {
                    continue;
                }
                s.structural += 10.0 * be.quality - if psk { 4.0 } else { 0.0 };
                if inv {
                    s.structural -= 0.5;
                }
                all.push(s);
            }
        }
    }
    all.sort_by(|a, b| b.structural.total_cmp(&a.structural));
    all.truncate(12);
    for s in all.iter_mut() {
        catalog_pass(s, o);
    }
    all.sort_by(|a, b| b.c.score.total_cmp(&a.c.score));
    for s in all.iter_mut().take(4) {
        deep_pass(s, o);
    }
    r.candidates = all.into_iter().map(|s| s.c).collect();
    r.candidates.sort_by(|a, b| b.score.total_cmp(&a.score));
    dedupe(&mut r.candidates);
    r.candidates.truncate(8);
    match r.candidates.first() {
        Some(b) => r.fields = fields_for(b),
        None => {
            r.note = "no demodulator gave bits with a clear structure; try another demodulator, a baud rate by hand, or a cleaner capture".into()
        }
    }
    r
}
