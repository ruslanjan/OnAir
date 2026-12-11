// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ATSC PSIP beyond the channel table (A/65): MGT, the source_id of the virtual channels, EIT titles, ETT
//! descriptions and the system time. Multiple string text is decoded in plain form (Latin-1 / Unicode blocks, UTF-16)
//! and Huffman coded (compression 1 and 2, the Annex C tables in `psip_huff.txt`).

use rusty_air_sdr_ts::crc::mpeg_crc32;
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::sync::LazyLock;

/// One EIT event of a virtual channel.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PsipEvent {
    pub source_id: u16,
    pub event_id: u16,
    /// Seconds since 1970 UTC.
    pub start: i64,
    pub duration: u32,
    pub title: String,
    /// The title could not be decoded (an unknown compression).
    pub compressed: bool,
}

/// What the PSIP tables have said so far.
#[derive(Clone, Debug)]
pub struct PsipState {
    pub eit_pids: BTreeSet<u16>,
    pub ett_pids: BTreeSet<u16>,
    /// source_id -> program_number.
    pub source_to_program: BTreeMap<u16, u16>,
    /// GPS - UTC leap seconds (from the STT).
    pub gps_utc_offset: i64,
    pub system_time_utc: i64,
    /// ETM_id -> text (bounded).
    pub ett: BTreeMap<u32, String>,
    pub mgt: u64,
    pub eit: u64,
    pub ett_count: u64,
    pub stt: u64,
}

impl Default for PsipState {
    fn default() -> Self {
        PsipState {
            eit_pids: BTreeSet::new(),
            ett_pids: BTreeSet::new(),
            source_to_program: BTreeMap::new(),
            gps_utc_offset: 18,
            system_time_utc: 0,
            ett: BTreeMap::new(),
            mgt: 0,
            eit: 0,
            ett_count: 0,
            stt: 0,
        }
    }
}

/// GPS seconds to Unix seconds.
pub fn gps_to_utc(gps: i64, offset: i64) -> i64 {
    gps + 315_964_800 - offset
}

fn crc_ok(s: &[u8]) -> bool {
    s.len() >= 12 && mpeg_crc32(s) == 0
}

fn rd(s: &[u8], i: usize) -> usize {
    s.get(i).copied().unwrap_or(0) as usize
}

/// The two code sets: (table 1 title / 2 description) -> prior symbol -> code (bit string) -> symbol.
/// Code (length, bits) -> symbol.
type CodeMap = HashMap<(u8, u32), u8>;

struct Huff {
    trees: [HashMap<u8, CodeMap>; 2],
}

static HUFF: LazyLock<Huff> = LazyLock::new(|| {
    let mut trees = [HashMap::new(), HashMap::new()];
    for line in include_str!("psip_huff.txt").lines() {
        if line.starts_with('#') {
            continue;
        }
        let f: Vec<&str> = line.split_whitespace().collect();
        if f.len() != 4 {
            continue;
        }
        let t = if f[0] == "T" { 0 } else { 1 };
        let (Ok(p), Ok(sym)) = (f[1].parse::<u8>(), f[2].parse::<u8>()) else {
            continue;
        };
        let code = f[3];
        if code.is_empty() || code.len() > 32 {
            continue;
        }
        let v = u32::from_str_radix(code, 2).unwrap_or(0);
        let tree: &mut HashMap<u8, HashMap<(u8, u32), u8>> = &mut trees[t];
        tree.entry(p)
            .or_default()
            .insert((code.len() as u8, v), sym);
    }
    Huff { trees }
});

/// Huffman coded text (A/65 Annex C): compression 1 (titles) or 2 (descriptions). Returns the text and whether the
/// end symbol was found.
pub fn huffman(p: &[u8], comp: u8) -> (String, bool) {
    let h = &HUFF.trees[if comp == 1 { 0 } else { 1 }];
    let total = p.len() * 8;
    let get = |i: usize| (p[i / 8] >> (7 - (i & 7))) & 1;
    let mut bit = 0;
    let mut prior = 0u8;
    let mut out = String::new();
    loop {
        let Some(tr) = h.get(&prior) else {
            return (out, false);
        };
        let mut sym = None;
        let (mut len, mut v) = (0u8, 0u32);
        while bit < total && len < 32 {
            v = (v << 1) | get(bit) as u32;
            bit += 1;
            len += 1;
            if let Some(&s) = tr.get(&(len, v)) {
                sym = Some(s);
                break;
            }
        }
        let Some(sym) = sym else { return (out, false) };
        match sym {
            0 => return (out, true),
            27 => loop {
                // escape: the next character (or a run of 128..255) is plain
                if bit + 8 > total {
                    return (out, false);
                }
                let mut c = 0u8;
                for _ in 0..8 {
                    c = (c << 1) | get(bit);
                    bit += 1;
                }
                if c == 0 {
                    return (out, true);
                }
                out.push(c as char);
                prior = c;
                if c < 128 {
                    break;
                }
            },
            s => {
                out.push(s as char);
                prior = s;
            }
        }
        if out.len() > 4096 {
            return (out, false);
        }
    }
}

/// Multiple string structure (A/65 6.10): the segments of the first string. Returns the text and whether some part
/// could not be decoded.
pub fn mss(p: &[u8]) -> (String, bool) {
    let mut out = String::new();
    let mut bad = false;
    if p.len() < 5 || p[0] < 1 {
        return (out, false);
    }
    let nseg = p[4] as usize;
    let mut i = 5;
    for _ in 0..nseg {
        if i + 3 > p.len() {
            break;
        }
        let (comp, mode, n) = (p[i], p[i + 1], p[i + 2] as usize);
        i += 3;
        if i + n > p.len() {
            break;
        }
        let d = &p[i..i + n];
        if comp == 1 || comp == 2 {
            let (t, ok) = huffman(d, comp);
            if ok {
                out.push_str(&t);
            } else {
                bad = true;
            }
        } else if comp != 0 {
            bad = true;
        } else if mode == 0x3F {
            let u: Vec<u16> = d
                .chunks_exact(2)
                .map(|c| ((c[0] as u16) << 8) | c[1] as u16)
                .collect();
            out.push_str(&String::from_utf16_lossy(&u));
        } else if mode <= 0x33 {
            for &b in d {
                out.push(char::from_u32(((mode as u32) << 8) | b as u32).unwrap_or('\u{FFFD}'));
            }
        }
        i += n;
    }
    (out, bad)
}

/// Master guide table: where the EIT and ETT tables are.
pub fn parse_mgt(s: &[u8], st: &mut PsipState) -> bool {
    if s.len() < 14 || s[0] != 0xC7 || !crc_ok(s) {
        return false;
    }
    let n = (rd(s, 9) << 8) | rd(s, 10);
    let mut i = 11;
    for _ in 0..n {
        if i + 11 > s.len() - 4 {
            return false;
        }
        let typ = (rd(s, i) << 8) | rd(s, i + 1);
        let pid = (((rd(s, i + 2) & 0x1F) << 8) | rd(s, i + 3)) as u16;
        let dl = ((rd(s, i + 9) & 0x0F) << 8) | rd(s, i + 10);
        if (0x100..=0x17F).contains(&typ) && st.eit_pids.len() < 256 {
            st.eit_pids.insert(pid);
        } else if (0x200..=0x27F).contains(&typ) && st.ett_pids.len() < 256 {
            st.ett_pids.insert(pid);
        }
        i += 11 + dl;
    }
    st.mgt += 1;
    true
}

/// The source_id -> program_number map of a TVCT / CVCT.
pub fn parse_vct_sources(s: &[u8], st: &mut PsipState) -> bool {
    if s.len() < 16 || (s[0] != 0xC8 && s[0] != 0xC9) || !crc_ok(s) {
        return false;
    }
    let n = rd(s, 9);
    let mut i = 10;
    for _ in 0..n {
        if i + 32 > s.len() - 4 {
            return false;
        }
        let prog = ((rd(s, i + 24) << 8) | rd(s, i + 25)) as u16;
        let src = ((rd(s, i + 28) << 8) | rd(s, i + 29)) as u16;
        let dl = ((rd(s, i + 30) & 3) << 8) | rd(s, i + 31);
        if st.source_to_program.len() < 1024 || st.source_to_program.contains_key(&src) {
            st.source_to_program.insert(src, prog);
        }
        i += 32 + dl;
    }
    true
}

/// An event information table (0xCB).
pub fn parse_eit(s: &[u8], st: &mut PsipState, out: &mut Vec<PsipEvent>) -> bool {
    if s.len() < 14 || s[0] != 0xCB || !crc_ok(s) {
        return false;
    }
    let src = ((rd(s, 3) << 8) | rd(s, 4)) as u16;
    let n = rd(s, 9);
    let end = s.len() - 4;
    let mut i = 10;
    for _ in 0..n {
        if i + 10 > end {
            return false;
        }
        let eid = (((rd(s, i) & 0x3F) << 8) | rd(s, i + 1)) as u16;
        let gps = ((rd(s, i + 2) << 24) | (rd(s, i + 3) << 16) | (rd(s, i + 4) << 8) | rd(s, i + 5))
            as i64;
        let dur = (((rd(s, i + 6) & 0x0F) << 16) | (rd(s, i + 7) << 8) | rd(s, i + 8)) as u32;
        let tl = rd(s, i + 9);
        if i + 10 + tl + 2 > end {
            return false;
        }
        let (title, compressed) = mss(&s[i + 10..i + 10 + tl]);
        let dpos = i + 10 + tl;
        let dl = ((rd(s, dpos) & 0x0F) << 8) | rd(s, dpos + 1);
        i = dpos + 2 + dl;
        out.push(PsipEvent {
            source_id: src,
            event_id: eid,
            start: gps_to_utc(gps, st.gps_utc_offset),
            duration: dur,
            title,
            compressed,
        });
    }
    st.eit += 1;
    true
}

/// An extended text table (0xCC): the ETM_id and its text.
pub fn parse_ett(s: &[u8], st: &mut PsipState) -> Option<(u32, String)> {
    if s.len() < 18 || s[0] != 0xCC || !crc_ok(s) {
        return None;
    }
    let etm = ((rd(s, 9) << 24) | (rd(s, 10) << 16) | (rd(s, 11) << 8) | rd(s, 12)) as u32;
    let (t, _) = mss(&s[13..s.len() - 4]);
    if st.ett.len() >= 4096 && !st.ett.contains_key(&etm) {
        st.ett.pop_first();
    }
    st.ett.insert(etm, t.clone());
    st.ett_count += 1;
    Some((etm, t))
}

/// The system time table (0xCD).
pub fn parse_stt(s: &[u8], st: &mut PsipState) -> bool {
    if s.len() < 17 || s[0] != 0xCD || !crc_ok(s) {
        return false;
    }
    let gps = ((rd(s, 9) << 24) | (rd(s, 10) << 16) | (rd(s, 11) << 8) | rd(s, 12)) as i64;
    st.gps_utc_offset = rd(s, 13) as i64;
    st.system_time_utc = gps_to_utc(gps, st.gps_utc_offset);
    st.stt += 1;
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ts::finish_section;

    #[test]
    fn mss_plain_and_eit() {
        let title = [1u8, b'e', b'n', b'g', 1, 0, 0, 4, b'N', b'e', b'w', b's'];
        assert_eq!(mss(&title), ("News".to_owned(), false));
        let mut s = vec![0xCB, 0xF0, 0, 0x00, 0x05, 0xC1, 0, 0, 0, 1];
        s.extend_from_slice(&[
            0xC0,
            0x07,
            0x50,
            0,
            0,
            0,
            0xC0,
            0x0E,
            0x10,
            title.len() as u8,
        ]);
        s.extend_from_slice(&title);
        s.extend_from_slice(&[0xF0, 0]);
        let s = finish_section(s);
        let mut st = PsipState::default();
        let mut ev = Vec::new();
        assert!(parse_eit(&s, &mut st, &mut ev));
        assert_eq!(ev.len(), 1);
        assert_eq!(ev[0].title, "News");
        assert_eq!(ev[0].duration, 3600);
        assert_eq!(ev[0].source_id, 5);
        assert_eq!(ev[0].start, gps_to_utc(0x5000_0000, 18));
    }

    #[test]
    fn huffman_escape_and_end() {
        // title table, prior 0: escape is 11001011, then 'A' plain, then from prior 'A' ... use escape + 0 to end.
        // prior 65 ('A') must have an escape code; find it in the table.
        let tr = &HUFF.trees[0];
        let esc_a = tr[&65]
            .iter()
            .find(|(_, s)| **s == 27)
            .map(|(k, _)| *k)
            .unwrap();
        let mut bits: Vec<u8> = "11001011".bytes().map(|b| b - b'0').collect();
        bits.extend((0..8).rev().map(|k| (b'A' >> k) & 1));
        bits.extend((0..esc_a.0).rev().map(|k| ((esc_a.1 >> k) & 1) as u8));
        bits.extend([0u8; 8]);
        let mut bytes = vec![0u8; bits.len().div_ceil(8)];
        for (i, b) in bits.iter().enumerate() {
            bytes[i / 8] |= b << (7 - (i & 7));
        }
        assert_eq!(huffman(&bytes, 1), ("A".to_owned(), true));
        let _ = huffman(&[0xFF; 40], 2);
        let _ = huffman(&[], 1);
    }
}
