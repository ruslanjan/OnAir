// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ARIB STD-B24 8-unit character code (the text of ISDB service names and guide entries) to Unicode, and a small
//! SDT reader that gives the service and provider names in it. The TV front end of `onair-mode-tvcore` decodes text
//! as DVB text; the ISDB receivers replace its names with these.
//!
//! Supported: the G0..G3 designations (one-byte and two-byte sets, DRCS skipped), the locking and single shifts
//! (LS0, LS1, LS2, LS3, LS1R, LS2R, LS3R, SS2, SS3), Kanji (JIS X 0208, through the EUC-JP decoder of
//! `encoding_rs`; the JIS compatible Kanji planes the same way), alphanumeric, hiragana, katakana, JIS X 0201
//! katakana and the proportional sets. The C1 controls (colours, sizes, CSI, TIME...) are skipped with their
//! parameters. Mosaics, DRCS and the ARIB additional symbols (rows 90 to 94) come out as U+3013 (geta mark).

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Set {
    Kanji,
    Alnum,
    Hira,
    Kata,
    JisKata,
    Symbols,
    Other1,
    Other2,
}

impl Set {
    fn bytes(self) -> usize {
        match self {
            Set::Kanji | Set::Symbols | Set::Other2 => 2,
            _ => 1,
        }
    }
}

fn one_byte_set(f: u8) -> Set {
    match f {
        0x4A | 0x36 => Set::Alnum,
        0x30 | 0x37 => Set::Hira,
        0x31 | 0x38 => Set::Kata,
        0x49 => Set::JisKata,
        _ => Set::Other1,
    }
}

fn two_byte_set(f: u8) -> Set {
    match f {
        0x42 | 0x39 | 0x3A => Set::Kanji,
        0x3B => Set::Symbols,
        _ => Set::Other2,
    }
}

const GETA: char = '\u{3013}';
const TAIL: [char; 8] = ['ゝ', 'ゞ', 'ー', '。', '「', '」', '、', '・'];

fn kanji(b1: u8, b2: u8, out: &mut String) {
    if b1 >= 0x7A {
        out.push(GETA);
        return;
    }
    let bytes = [b1 | 0x80, b2 | 0x80];
    let (s, _, bad) = encoding_rs::EUC_JP.decode(&bytes);
    if bad {
        out.push(GETA);
    } else {
        out.push_str(&s);
    }
}

fn one(set: Set, c: u8, out: &mut String) {
    match set {
        Set::Alnum => out.push(match c {
            0x5C => '¥',
            0x7E => '‾',
            _ => c as char,
        }),
        Set::Hira | Set::Kata => {
            if c >= 0x77 {
                let t = TAIL[(c - 0x77) as usize];
                out.push(match (set, t) {
                    (Set::Kata, 'ゝ') => 'ヽ',
                    (Set::Kata, 'ゞ') => 'ヾ',
                    _ => t,
                });
            } else if c <= 0x73 || set == Set::Kata {
                let base = if set == Set::Hira { 0x3041 } else { 0x30A1 };
                out.push(char::from_u32(base + (c - 0x21) as u32).unwrap_or(GETA));
            } else {
                out.push(GETA);
            }
        }
        Set::JisKata => {
            if c <= 0x5F {
                out.push(char::from_u32(0xFF61 + (c - 0x21) as u32).unwrap_or(GETA));
            } else {
                out.push(GETA);
            }
        }
        _ => out.push(GETA),
    }
}

/// Converts ARIB STD-B24 8-unit coded text.
pub fn decode(b: &[u8]) -> String {
    let mut g = [Set::Kanji, Set::Alnum, Set::Hira, Set::Kata];
    let (mut gl, mut gr) = (0usize, 2usize);
    let mut single: Option<usize> = None;
    let mut out = String::new();
    let mut i = 0;
    while i < b.len() {
        let c = b[i];
        match c {
            0x0E => gl = 1,
            0x0F => gl = 0,
            0x19 => single = Some(2),
            0x1D => single = Some(3),
            0x0D | 0x0A => out.push('\n'),
            0x20 | 0xA0 => out.push(' '),
            0x16 => i += 1,
            0x1C => i += 2,
            0x1B => {
                // escape sequences
                let n1 = b.get(i + 1).copied().unwrap_or(0);
                let n2 = b.get(i + 2).copied().unwrap_or(0);
                let n3 = b.get(i + 3).copied().unwrap_or(0);
                match n1 {
                    0x6E => gl = 2,
                    0x6F => gl = 3,
                    0x7E => gr = 1,
                    0x7D => gr = 2,
                    0x7C => gr = 3,
                    0x28..=0x2B => {
                        let slot = (n1 - 0x28) as usize;
                        if n2 == 0x20 {
                            g[slot] = Set::Other1; // DRCS
                            i += 1;
                        } else {
                            g[slot] = one_byte_set(n2);
                        }
                        i += 1;
                    }
                    0x24 => {
                        if (0x28..=0x2B).contains(&n2) {
                            let slot = (n2 - 0x28) as usize;
                            if n3 == 0x20 {
                                g[slot] = Set::Other2;
                                i += 1;
                            } else {
                                g[slot] = two_byte_set(n3);
                            }
                            i += 2;
                        } else {
                            g[0] = two_byte_set(n2);
                            i += 1;
                        }
                    }
                    _ => {}
                }
                i += 1;
            }
            0x80..=0x87 | 0x88..=0x8A | 0x99 | 0x9A => {}
            0x8B | 0x91 | 0x93 | 0x94 | 0x97 | 0x98 => i += 1,
            0x90 => i += if b.get(i + 1) == Some(&0x20) { 2 } else { 1 },
            0x92 => i += if b.get(i + 1) == Some(&0x20) { 3 } else { 1 },
            0x9D => i += 2,
            0x95 => {
                // MACRO: up to the end marker 0x95 0x4F
                while i + 1 < b.len() && !(b[i] == 0x95 && b[i + 1] == 0x4F && i > 0) {
                    i += 1;
                }
                i += 1;
            }
            0x9B => {
                while i + 1 < b.len() && !(0x40..=0x7E).contains(&b[i + 1]) {
                    i += 1;
                }
                i += 1;
            }
            0x21..=0x7E | 0xA1..=0xFE => {
                let slot = single.take().unwrap_or(if c < 0x80 { gl } else { gr });
                let set = g[slot];
                let c7 = c & 0x7F;
                if set.bytes() == 2 {
                    let d = b.get(i + 1).copied().unwrap_or(0x21) & 0x7F;
                    i += 1;
                    match set {
                        Set::Kanji => kanji(c7, d, &mut out),
                        _ => out.push(GETA),
                    }
                } else {
                    one(set, c7, &mut out);
                }
            }
            _ => {}
        }
        i += 1;
    }
    out
}

/// True when text bytes look ARIB coded rather than DVB coded: shifts or escapes, or bytes of the right half,
/// and no DVB character-table selector in front.
pub fn looks_arib(b: &[u8]) -> bool {
    if b.is_empty() {
        return false;
    }
    if matches!(b[0], 0x01..=0x0B | 0x10..=0x15 | 0x1F) {
        return false;
    }
    b.iter()
        .any(|&c| matches!(c, 0x0E | 0x0F | 0x19 | 0x1B | 0x1D | 0xA1..=0xFE))
}

/// Service names from SDT sections (actual transport stream), collected from TS packets on PID 0x11.
#[derive(Default)]
pub struct SdtNames {
    sec: Vec<u8>,
    have: bool,
    /// service id -> (provider, name), decoded from ARIB text (only names that look ARIB coded).
    pub names: std::collections::BTreeMap<u16, (String, String)>,
}

impl SdtNames {
    pub fn push_packet(&mut self, p: &[u8; 188]) {
        let pid = (((p[1] & 0x1F) as u16) << 8) | p[2] as u16;
        if pid != 0x11 || p[1] & 0x80 != 0 {
            return;
        }
        let afc = (p[3] >> 4) & 3;
        if afc & 1 == 0 {
            return;
        }
        let mut o = 4;
        if afc == 3 {
            o += 1 + p[4] as usize;
        }
        if o >= 188 {
            return;
        }
        let pusi = p[1] & 0x40 != 0;
        if pusi {
            let ptr = p[o] as usize;
            o += 1;
            if self.have && o + ptr <= 188 {
                self.sec.extend_from_slice(&p[o..o + ptr]);
                self.try_section();
            }
            self.sec.clear();
            self.have = true;
            if o + ptr < 188 {
                self.sec.extend_from_slice(&p[o + ptr..]);
            }
            self.try_section();
        } else if self.have {
            self.sec.extend_from_slice(&p[o..]);
            self.try_section();
        }
        if self.sec.len() > 4096 {
            self.sec.clear();
            self.have = false;
        }
    }

    fn try_section(&mut self) {
        if self.sec.len() < 3 {
            return;
        }
        let len = (((self.sec[1] & 0x0F) as usize) << 8) | self.sec[2] as usize;
        if self.sec.len() < 3 + len {
            return;
        }
        let s = self.sec[..3 + len].to_vec();
        self.sec.drain(..3 + len);
        if s[0] != 0x42 || len < 12 || crc32(&s) != 0 {
            return;
        }
        let end = s.len() - 4;
        let mut i = 11;
        while i + 5 <= end {
            let sid = u16::from_be_bytes([s[i], s[i + 1]]);
            let dl = (((s[i + 3] & 0x0F) as usize) << 8) | s[i + 4] as usize;
            let mut j = i + 5;
            let dend = (j + dl).min(end);
            while j + 2 <= dend {
                let tag = s[j];
                let l = s[j + 1] as usize;
                let d = &s[(j + 2).min(dend)..(j + 2 + l).min(dend)];
                if tag == 0x48 && d.len() >= 2 {
                    let pl = d[1] as usize;
                    let prov = d.get(2..2 + pl).unwrap_or(&[]);
                    let nl = d.get(2 + pl).copied().unwrap_or(0) as usize;
                    let name = d.get(3 + pl..3 + pl + nl).unwrap_or(&[]);
                    if (looks_arib(name) || looks_arib(prov))
                        && (self.names.len() < 1024 || self.names.contains_key(&sid))
                    {
                        self.names.insert(sid, (decode(prov), decode(name)));
                    }
                }
                j += 2 + l;
            }
            i = dend;
        }
    }
}

fn crc32(d: &[u8]) -> u32 {
    let mut c = 0xFFFF_FFFFu32;
    for &b in d {
        c ^= (b as u32) << 24;
        for _ in 0..8 {
            c = if c & 0x8000_0000 != 0 {
                (c << 1) ^ 0x04C1_1DB7
            } else {
                c << 1
            };
        }
    }
    c
}

/// Builds an SDT section (tests and the generator): (service id, provider bytes, name bytes).
pub fn sdt_section(tsid: u16, onid: u16, services: &[(u16, &[u8], &[u8])]) -> Vec<u8> {
    let mut body = Vec::new();
    for (sid, prov, name) in services {
        let mut d = vec![0x48, 0, 0x01, prov.len() as u8];
        d.extend_from_slice(prov);
        d.push(name.len() as u8);
        d.extend_from_slice(name);
        d[1] = (d.len() - 2) as u8;
        body.extend_from_slice(&sid.to_be_bytes());
        body.push(0xFC);
        body.push(0x80 | ((d.len() >> 8) as u8 & 0x0F));
        body.push(d.len() as u8);
        body.extend_from_slice(&d);
    }
    let len = 8 + body.len() + 4;
    let mut s = vec![0x42, 0xF0 | ((len >> 8) as u8 & 0x0F), len as u8];
    s.extend_from_slice(&tsid.to_be_bytes());
    s.extend_from_slice(&[0xC1, 0, 0]);
    s.extend_from_slice(&onid.to_be_bytes());
    s.push(0xFF);
    s.extend_from_slice(&body);
    let c = crc32(&s);
    s.extend_from_slice(&c.to_be_bytes());
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn kanji_kana_and_alnum() {
        // kanji set by default (JIS 0x3967 = 合), LS1 to alphanumeric, hiragana in GR
        let mut b = vec![0x0E];
        b.extend_from_slice(b"NHK");
        b.push(0x0F);
        b.extend_from_slice(&[0x41, 0x6D, 0x39, 0x67]);
        b.extend_from_slice(&[0xA4, 0xCB]); // GR = hiragana: い, に
        let s = decode(&b);
        assert!(s.starts_with("NHK"), "{s}");
        assert!(s.contains('合'), "{s}");
        assert!(s.contains('に'), "{s}");
        // escape: katakana into G0
        assert_eq!(decode(&[0x1B, 0x28, 0x31, 0x48]), "ト");
        assert!(looks_arib(&b));
        assert!(!looks_arib(b"OnAir One"));
        // junk never panics
        for n in 0..300u32 {
            let v: Vec<u8> = (0..n)
                .map(|i| (i.wrapping_mul(2654435761) >> 13) as u8)
                .collect();
            let _ = decode(&v);
        }
    }

    #[test]
    fn sdt_names() {
        let name = [0x0E, b'T', b'V', 0x0F, 0x3D, 0x6D, 0x39, 0x67];
        let sec = sdt_section(1, 2, &[(0x400, b"", &name)]);
        let mut pkt = [0xFFu8; 188];
        pkt[..5].copy_from_slice(&[0x47, 0x40, 0x11, 0x10, 0x00]);
        pkt[5..5 + sec.len()].copy_from_slice(&sec);
        let mut r = SdtNames::default();
        r.push_packet(&pkt);
        pkt[1] = 0x40;
        pkt[3] = 0x11;
        r.push_packet(&pkt);
        let n = &r.names[&0x400].1;
        assert!(n.starts_with("TV"), "{n}");
        assert!(n.contains('合'), "{n}");
    }
}
