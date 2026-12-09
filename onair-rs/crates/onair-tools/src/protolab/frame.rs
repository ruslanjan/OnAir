// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Protocol Lab: line codings, HDLC framing, preamble and sync search,
//! whitening.

use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Coding {
    #[default]
    Nrz,
    Nrzi,
    ManchesterIeee,
    ManchesterThomas,
    DiffManchester,
    Hdlc,
}

impl Coding {
    pub fn name(self) -> &'static str {
        match self {
            Coding::Nrz => "NRZ",
            Coding::Nrzi => "NRZI (differential)",
            Coding::ManchesterIeee => "Manchester (01 = 1)",
            Coding::ManchesterThomas => "Manchester (10 = 1)",
            Coding::DiffManchester => "Differential Manchester",
            Coding::Hdlc => "HDLC (NRZI + bit stuffing)",
        }
    }
}

/// Decode a line coding. NRZI here: no change is a 1 (HDLC style). The
/// Manchester codes stop at the first pair that is not a Manchester pair.
pub fn decode_line(b: &[u8], c: Coding, phase: usize) -> Vec<u8> {
    let mut o = Vec::with_capacity(b.len());
    match c {
        Coding::Nrz => return b.to_vec(),
        Coding::Nrzi | Coding::Hdlc => {
            for i in 1..b.len() {
                o.push((b[i] == b[i - 1]) as u8);
            }
        }
        Coding::ManchesterIeee | Coding::ManchesterThomas => {
            let mut i = phase;
            while i + 1 < b.len() {
                if b[i] == b[i + 1] {
                    break;
                }
                let one_is_01 = c == Coding::ManchesterIeee;
                o.push(((b[i] == 0 && b[i + 1] == 1) == one_is_01) as u8);
                i += 2;
            }
        }
        Coding::DiffManchester => {
            let mut i = phase;
            while i + 1 < b.len() {
                if b[i] == b[i + 1] {
                    break;
                }
                let prev = if i >= 1 { b[i - 1] } else { 1 - (b[i] & 1) };
                o.push((b[i] == prev) as u8);
                i += 2;
            }
        }
    }
    o
}

const FLAG: [u8; 8] = [0, 1, 1, 1, 1, 1, 1, 0];

pub(crate) fn has_flag(b: &[u8]) -> bool {
    b.windows(8).any(|w| w == FLAG)
}

/// HDLC: the frames between flags with the stuffing removed (bit order as
/// sent). `b` is the stream after NRZI decoding.
pub fn hdlc_frames(b: &[u8]) -> Vec<Vec<u8>> {
    let mut flags = Vec::new();
    let mut i = 0;
    while i + 8 <= b.len() {
        if b[i..i + 8] == FLAG {
            flags.push(i);
            i += 8;
        } else {
            i += 1;
        }
    }
    let mut frames = Vec::new();
    for k in 0..flags.len().saturating_sub(1) {
        let from = flags[k] + 8;
        let to = flags[k + 1];
        if to <= from + 16 {
            continue;
        }
        let mut f = Vec::new();
        let mut ones = 0;
        let mut bad = false;
        for &v in &b[from..to] {
            if ones == 5 {
                ones = 0;
                if v == 0 {
                    continue; // a stuffed zero
                }
                bad = true;
                break;
            }
            f.push(v);
            ones = if v != 0 { ones + 1 } else { 0 };
        }
        if bad {
            continue;
        }
        f.truncate(f.len() / 8 * 8);
        if f.len() >= 16 {
            frames.push(f);
        }
    }
    frames
}

pub fn bits_to_bytes(bits: &[u8], from: usize, lsb: bool) -> Vec<u8> {
    let mut o = Vec::new();
    let mut i = from;
    while i + 8 <= bits.len() {
        let mut v = 0u8;
        for j in 0..8 {
            let bit = bits[i + j] & 1;
            if lsb {
                v |= bit << j;
            } else {
                v = (v << 1) | bit;
            }
        }
        o.push(v);
        i += 8;
    }
    o
}

pub fn bytes_to_bits(bytes: &[u8], lsb: bool) -> Vec<u8> {
    let mut o = Vec::with_capacity(bytes.len() * 8);
    for v in bytes {
        for j in 0..8 {
            o.push(if lsb {
                (v >> j) & 1
            } else {
                (v >> (7 - j)) & 1
            });
        }
    }
    o
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct SyncInfo {
    /// Bits between the last whole preamble byte boundary and the end of the
    /// preamble (a guess for the byte grid).
    pub grid_delta: usize,
    /// Length of the leading repeating pattern (0: none).
    pub preamble_bits: usize,
    /// One period of it.
    pub preamble_pattern: Vec<u8>,
    /// The bits shared after the preamble (at most 32).
    pub sync: Vec<u8>,
    /// Packets that hold it.
    pub found: usize,
    pub total: usize,
    /// Per packet, the bit index of the sync word (None: missing).
    pub start: Vec<Option<usize>>,
}

#[derive(Clone, Copy, Default)]
struct Pre {
    period: usize,
    start: usize,
    end: usize,
}

fn preamble_of(b: &[u8]) -> Pre {
    let mut best = Pre::default();
    let n = b.len();
    for p in 1..=16usize {
        let (mut best_run, mut best_start) = (0usize, 0usize);
        let (mut run, mut st) = (0usize, 0usize);
        for i in p..n.min(400) {
            if b[i] == b[i - p] {
                if run == 0 {
                    st = i - p;
                }
                run += 1;
            } else {
                if run > best_run && st < 16 {
                    best_run = run;
                    best_start = st;
                }
                run = 0;
            }
        }
        if run > best_run && st < 16 {
            best_run = run;
            best_start = st;
        }
        let total = best_run + p;
        if total > best.end - best.start + 1 && total >= 12 && best_run >= 10 && best_start < 16 {
            best = Pre {
                period: p,
                start: best_start,
                end: best_start + total,
            };
        }
    }
    best
}

fn periodic_window(b: &[u8], at: usize, len: usize) -> bool {
    (1..=8).any(|p| (p..len).all(|i| b[at + i] == b[at + i - p]))
}

fn find_from(q: &[u8], win: &[u8], lim: usize) -> Option<usize> {
    let lim = q.len().min(lim);
    if lim < win.len() {
        return None;
    }
    (0..=lim - win.len()).find(|&t| &q[t..t + win.len()] == win)
}

pub fn find_sync(pk: &[Vec<u8>]) -> SyncInfo {
    let mut si = SyncInfo::default();
    let usable: Vec<usize> = (0..pk.len()).filter(|i| pk[*i].len() >= 24).collect();
    si.total = usable.len();
    si.start = vec![None; pk.len()];
    if usable.len() < 2 {
        return si;
    }
    let pre: Vec<Pre> = usable.iter().map(|i| preamble_of(&pk[*i])).collect();
    let mut lens: Vec<usize> = pre
        .iter()
        .filter(|p| p.period > 0)
        .map(|p| p.end - p.start)
        .collect();
    let with_pre = lens.len();
    const L: usize = 16;
    if with_pre * 10 >= usable.len() * 6 {
        lens.sort_unstable();
        si.preamble_bits = lens[lens.len() / 2];
        let mut g: Vec<usize> = lens.iter().map(|l| l % 8).collect();
        g.sort_unstable();
        si.grid_delta = g[g.len() / 2];
        let rf = pre.iter().position(|p| p.period > 0).unwrap_or(0);
        for j in 0..pre[rf].period {
            si.preamble_pattern.push(pk[usable[rf]][pre[rf].start + j]);
        }
        for (k, p) in pre.iter().enumerate() {
            if p.period > 0 {
                si.start[usable[k]] = Some(p.end);
            }
        }
    } else {
        // no preamble: the 16-bit window that most packets share
        let p0 = &pk[usable[0]];
        let mut best_support = 0;
        let mut best_win: Option<Vec<u8>> = None;
        let mut pos = 0;
        while pos + L <= p0.len().min(160) {
            if !periodic_window(p0, pos, L) {
                let win = &p0[pos..pos + L];
                let support = usable
                    .iter()
                    .filter(|i| find_from(&pk[**i], win, 320).is_some())
                    .count();
                if support > best_support {
                    best_support = support;
                    best_win = Some(win.to_vec());
                }
            }
            pos += 1;
        }
        let Some(win) = best_win else { return si };
        if best_support * 10 < usable.len() * 6 {
            return si;
        }
        for i in &usable {
            si.start[*i] = find_from(&pk[*i], &win, 320);
        }
    }
    // the bits the packets share from there on (at most 32)
    let Some(&rf) = usable.iter().find(|i| si.start[**i].is_some()) else {
        return si;
    };
    let ref_start = si.start[rf].unwrap_or(0);
    let have = usable.iter().filter(|i| si.start[**i].is_some()).count();
    si.found = have;
    let r = &pk[rf];
    for k in 0..32 {
        if ref_start + k >= r.len() {
            break;
        }
        let (mut agree, mut present) = (0, 0);
        for i in &usable {
            let Some(st) = si.start[*i] else { continue };
            let at = st + k;
            if at >= pk[*i].len() {
                continue;
            }
            present += 1;
            agree += (pk[*i][at] == r[ref_start + k]) as usize;
        }
        if present * 10 < have * 8 || agree * 10 < present * 9 {
            break;
        }
        si.sync.push(r[ref_start + k]);
    }
    si
}

/// A whitening (LFSR) sequence.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Whitening {
    pub name: &'static str,
    pub width: u32,
    pub poly: u32,
    pub seed: u32,
    pub byte_wise: bool,
}

pub const WHITENINGS: &[Whitening] = &[
    Whitening {
        name: "PN9 (x^9+x^5+1, seed 0x1FF)",
        width: 9,
        poly: 0x021,
        seed: 0x1FF,
        byte_wise: true,
    },
    Whitening {
        name: "PN7 (x^7+x^4+1, seed 0x7F)",
        width: 7,
        poly: 0x09,
        seed: 0x7F,
        byte_wise: false,
    },
    Whitening {
        name: "PN9 (x^9+x^4+1, seed 0x1FF)",
        width: 9,
        poly: 0x011,
        seed: 0x1FF,
        byte_wise: true,
    },
];

/// XOR the bytes with the sequence; the same call undoes it.
pub fn whiten(bytes: &mut [u8], w: &Whitening) {
    let mut reg = w.seed;
    for v in bytes.iter_mut() {
        let mut x = 0u8;
        for b in 0..8 {
            x |= ((reg & 1) as u8) << b;
            let fb = (reg & w.poly).count_ones() & 1;
            reg = (reg >> 1) | (fb << (w.width - 1));
        }
        *v ^= x;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pn9_sequence() {
        let mut z = vec![0u8; 8];
        whiten(&mut z, &WHITENINGS[0]);
        assert_eq!(&z[..4], &[0xFF, 0xE1, 0x1D, 0x9A]);
        whiten(&mut z, &WHITENINGS[0]);
        assert_eq!(z, vec![0u8; 8]);
    }

    #[test]
    fn codings() {
        let bits = vec![1u8, 0, 1, 1, 0, 0, 1];
        let chips: Vec<u8> = bits
            .iter()
            .flat_map(|b| if *b == 1 { [0, 1] } else { [1, 0] })
            .collect();
        assert_eq!(decode_line(&chips, Coding::ManchesterIeee, 0), bits);
        let inv: Vec<u8> = bits.iter().map(|b| b ^ 1).collect();
        assert_eq!(decode_line(&chips, Coding::ManchesterThomas, 0), inv);
        assert!(decode_line(&[0, 0, 1, 1], Coding::ManchesterIeee, 0).is_empty());
        assert_eq!(
            decode_line(&[0, 0, 1, 1, 1, 0], Coding::Nrzi, 0),
            vec![1, 0, 1, 1, 0]
        );
        assert_eq!(
            bits_to_bytes(&[1, 0, 1, 0, 1, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 1], 0, false),
            vec![0xAB, 0x01]
        );
        assert_eq!(
            bits_to_bytes(&[1, 0, 1, 0, 1, 0, 1, 1], 0, true),
            vec![0xD5]
        );
        assert_eq!(bytes_to_bits(&[0xA5], false), vec![1, 0, 1, 0, 0, 1, 0, 1]);
        assert_eq!(
            bits_to_bytes(&bytes_to_bits(&[1, 2, 3, 200], true), 0, true),
            vec![1, 2, 3, 200]
        );
    }

    #[test]
    fn hdlc_unstuffs() {
        let frame = vec![0x7Eu8, 0xFF, 0x1F, 0x00, 0xF8];
        let mut bits = Vec::new();
        let mut ones = 0;
        for v in &frame {
            for k in 0..8 {
                let b = (v >> k) & 1;
                bits.push(b);
                ones = if b == 1 { ones + 1 } else { 0 };
                if ones == 5 {
                    bits.push(0);
                    ones = 0;
                }
            }
        }
        let mut all = FLAG.to_vec();
        all.extend(&bits);
        all.extend(FLAG);
        let fr = hdlc_frames(&all);
        assert_eq!(fr.len(), 1);
        assert_eq!(bits_to_bytes(&fr[0], 0, true), frame);
    }

    #[test]
    fn sync_after_preamble() {
        let mut pk = Vec::new();
        for i in 0..8u8 {
            let mut b: Vec<u8> = (0..32).map(|k| ((k + 1) & 1) as u8).collect();
            b.extend(bytes_to_bits(
                &[0x2D, 0xD4, i, i.wrapping_mul(37), 0x55 ^ i],
                false,
            ));
            pk.push(b);
        }
        let si = find_sync(&pk);
        assert_eq!((si.found, si.total), (8, 8));
        assert!(si.preamble_bits >= 20);
        assert!(si.sync.len() >= 8);
    }
}
