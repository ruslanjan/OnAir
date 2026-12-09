// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Protocol Lab: CRC models and the search for the CRC of an unknown
//! protocol: the catalogue first, then simple sums, then the difference
//! method of CRC RevEng (for messages of equal length the init and xorout
//! cancel in m1 ^ m2, so the polynomial can be solved from the packets
//! alone).

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::sync::OnceLock;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CrcModel {
    pub name: &'static str,
    pub width: u32,
    pub poly: u32,
    pub init: u32,
    pub refin: bool,
    pub refout: bool,
    pub xorout: u32,
}

const fn m(
    name: &'static str,
    width: u32,
    poly: u32,
    init: u32,
    refl: bool,
    xorout: u32,
) -> CrcModel {
    CrcModel {
        name,
        width,
        poly,
        init,
        refin: refl,
        refout: refl,
        xorout,
    }
}

pub const CRC_CATALOG: &[CrcModel] = &[
    m("CRC-8", 8, 0x07, 0x00, false, 0x00),
    m("CRC-8/CDMA2000", 8, 0x9B, 0xFF, false, 0x00),
    m("CRC-8/DARC", 8, 0x39, 0x00, true, 0x00),
    m("CRC-8/DVB-S2", 8, 0xD5, 0x00, false, 0x00),
    m("CRC-8/EBU", 8, 0x1D, 0xFF, true, 0x00),
    m("CRC-8/I-CODE", 8, 0x1D, 0xFD, false, 0x00),
    m("CRC-8/ITU", 8, 0x07, 0x00, false, 0x55),
    m("CRC-8/MAXIM (Dallas 1-Wire)", 8, 0x31, 0x00, true, 0x00),
    m("CRC-8/ROHC", 8, 0x07, 0xFF, true, 0x00),
    m("CRC-8/WCDMA", 8, 0x9B, 0x00, true, 0x00),
    m("CRC-8/SAE-J1850", 8, 0x1D, 0xFF, false, 0xFF),
    m("CRC-8/AUTOSAR", 8, 0x2F, 0xFF, false, 0xFF),
    m("CRC-8/BLUETOOTH", 8, 0xA7, 0x00, true, 0x00),
    m(
        "CRC-8/NRSC-5 (poly 0x31, init 0xFF)",
        8,
        0x31,
        0xFF,
        false,
        0x00,
    ),
    m("CRC-8 (poly 0x31, init 0)", 8, 0x31, 0x00, false, 0x00),
    m("CRC-16/ARC", 16, 0x8005, 0x0000, true, 0x0000),
    m("CRC-16/CCITT-FALSE", 16, 0x1021, 0xFFFF, false, 0x0000),
    m("CRC-16/XMODEM", 16, 0x1021, 0x0000, false, 0x0000),
    m(
        "CRC-16/KERMIT (CCITT-TRUE)",
        16,
        0x1021,
        0x0000,
        true,
        0x0000,
    ),
    m(
        "CRC-16/X-25 (HDLC, PPP FCS)",
        16,
        0x1021,
        0xFFFF,
        true,
        0xFFFF,
    ),
    m("CRC-16/GENIBUS", 16, 0x1021, 0xFFFF, false, 0xFFFF),
    m("CRC-16/AUG-CCITT", 16, 0x1021, 0x1D0F, false, 0x0000),
    m("CRC-16/MODBUS", 16, 0x8005, 0xFFFF, true, 0x0000),
    m("CRC-16/USB", 16, 0x8005, 0xFFFF, true, 0xFFFF),
    m("CRC-16/MAXIM", 16, 0x8005, 0x0000, true, 0xFFFF),
    m("CRC-16/DNP", 16, 0x3D65, 0x0000, true, 0xFFFF),
    m(
        "CRC-16/EN-13757 (wM-Bus)",
        16,
        0x3D65,
        0x0000,
        false,
        0xFFFF,
    ),
    m("CRC-16/T10-DIF", 16, 0x8BB7, 0x0000, false, 0x0000),
    m("CRC-16/TELEDISK", 16, 0xA097, 0x0000, false, 0x0000),
    m("CRC-16/CDMA2000", 16, 0xC867, 0xFFFF, false, 0x0000),
    m("CRC-16/DECT-X", 16, 0x0589, 0x0000, false, 0x0000),
    m("CRC-16/DECT-R", 16, 0x0589, 0x0000, false, 0x0001),
    m("CRC-16/MCRF4XX", 16, 0x1021, 0xFFFF, true, 0x0000),
    m("CRC-16/RIELLO", 16, 0x1021, 0xB2AA, true, 0x0000),
    m("CRC-16/TMS37157", 16, 0x1021, 0x89EC, true, 0x0000),
    m("CRC-16/ISO-IEC-14443-3-A", 16, 0x1021, 0xC6C6, true, 0x0000),
    m("CRC-16/DDS-110", 16, 0x8005, 0x800D, false, 0x0000),
    m("CRC-16/BUYPASS", 16, 0x8005, 0x0000, false, 0x0000),
    m("CRC-16/CMS", 16, 0x8005, 0xFFFF, false, 0x0000),
    m(
        "CRC-32/ISO-HDLC (Ethernet, zip)",
        32,
        0x04C1_1DB7,
        0xFFFF_FFFF,
        true,
        0xFFFF_FFFF,
    ),
    m(
        "CRC-32/BZIP2",
        32,
        0x04C1_1DB7,
        0xFFFF_FFFF,
        false,
        0xFFFF_FFFF,
    ),
    m("CRC-32/MPEG-2", 32, 0x04C1_1DB7, 0xFFFF_FFFF, false, 0),
    m(
        "CRC-32C (Castagnoli)",
        32,
        0x1EDC_6F41,
        0xFFFF_FFFF,
        true,
        0xFFFF_FFFF,
    ),
    m("CRC-32/JAMCRC", 32, 0x04C1_1DB7, 0xFFFF_FFFF, true, 0),
    m(
        "CRC-32/POSIX (cksum)",
        32,
        0x04C1_1DB7,
        0,
        false,
        0xFFFF_FFFF,
    ),
    m("CRC-32/XFER", 32, 0x0000_00AF, 0, false, 0),
    m("CRC-32D", 32, 0xA833_982B, 0xFFFF_FFFF, true, 0xFFFF_FFFF),
    m("CRC-32Q", 32, 0x8141_41AB, 0, false, 0),
];

fn reflect(v: u32, w: u32) -> u32 {
    let mut r = 0;
    for i in 0..w {
        if v & (1 << i) != 0 {
            r |= 1 << (w - 1 - i);
        }
    }
    r
}

fn mask_of(w: u32) -> u32 {
    if w >= 32 { u32::MAX } else { (1 << w) - 1 }
}

/// The CRC of `d` with a model (bit by bit).
pub fn crc_compute(m: &CrcModel, d: &[u8]) -> u32 {
    let w = m.width;
    let mask = mask_of(w);
    let mut reg;
    if m.refin {
        reg = reflect(m.init, w);
        let rp = reflect(m.poly, w);
        for &b in d {
            reg ^= b as u32;
            for _ in 0..8 {
                reg = if reg & 1 != 0 {
                    (reg >> 1) ^ rp
                } else {
                    reg >> 1
                };
            }
        }
    } else {
        reg = m.init & mask;
        let top = 1u32 << (w - 1);
        for &b in d {
            reg ^= (b as u32) << (w - 8);
            for _ in 0..8 {
                reg = if reg & top != 0 {
                    ((reg << 1) ^ m.poly) & mask
                } else {
                    (reg << 1) & mask
                };
            }
        }
    }
    if m.refin != m.refout {
        reg = reflect(reg, w);
    }
    (reg ^ m.xorout) & mask
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct CrcHit {
    /// The catalogue name, or "CRC-16/unnamed".
    pub name: String,
    pub width: u32,
    pub poly: u32,
    pub init: u32,
    pub xorout: u32,
    pub refin: bool,
    pub refout: bool,
    /// Byte order of the CRC value in the packet.
    pub crc_big_endian: bool,
    /// The first covered byte (0: the first byte of the packet, sync included).
    pub data_start: usize,
    /// Bytes after the CRC.
    pub end_slack: usize,
    /// Bytes the CRC covers (in the first packet that has it).
    pub covered_bytes: usize,
    pub matches: usize,
    pub total: usize,
    /// A plain sum or XOR, not a CRC.
    pub is_checksum: bool,
}

#[derive(Debug, Clone)]
pub struct CrcOptions {
    pub generic: bool,
    pub max_start: usize,
    pub max_slack: usize,
    pub min_packets: usize,
    pub min_width: u32,
}

impl Default for CrcOptions {
    fn default() -> Self {
        CrcOptions {
            generic: true,
            max_start: 12,
            max_slack: 2,
            min_packets: 3,
            min_width: 8,
        }
    }
}

fn name_of(w: u32, poly: u32, init: u32, ri: bool, ro: bool, xo: u32) -> String {
    CRC_CATALOG
        .iter()
        .find(|m| {
            m.width == w
                && m.poly == poly
                && m.init == init
                && m.refin == ri
                && m.refout == ro
                && m.xorout == xo
        })
        .map(|m| m.name.to_owned())
        .unwrap_or_else(|| format!("CRC-{w}/unnamed"))
}

#[derive(Clone, Copy)]
struct Geo {
    w: u32,
    d: usize,
    s: usize,
    be: bool,
}

/// The stored CRC value and the covered length of a packet.
fn read_crc(p: &[u8], g: &Geo) -> Option<(u32, usize)> {
    let cb = (g.w / 8) as usize;
    if p.len() < g.d + cb + g.s + 1 {
        return None;
    }
    let at = p.len() - g.s - cb;
    let mut val = 0u32;
    for i in 0..cb {
        let b = p[at + i] as u32;
        if g.be {
            val = (val << 8) | b;
        } else {
            val |= b << (8 * i);
        }
    }
    Some((val, at - g.d))
}

fn starts_for(max_start: usize, hint: usize) -> Vec<usize> {
    let mut s = Vec::new();
    for d in [hint, hint + 1, hint + 2, hint + 3, hint + 4, 0, 1, 2] {
        if d <= max_start && !s.contains(&d) {
            s.push(d);
        }
    }
    for d in 0..=max_start {
        if !s.contains(&d) {
            s.push(d);
        }
    }
    s
}

/// A catalogue model with its table, for the fast search.
struct Fast {
    m: CrcModel,
    tab: [u32; 256],
    init_reg: u32,
}

fn build_tab(w: u32, poly: u32, refin: bool) -> [u32; 256] {
    let mask = mask_of(w);
    let mut t = [0u32; 256];
    for (b, tv) in t.iter_mut().enumerate() {
        let b = b as u32;
        *tv = if refin {
            let rp = reflect(poly, w);
            let mut r = b;
            for _ in 0..8 {
                r = if r & 1 != 0 { (r >> 1) ^ rp } else { r >> 1 };
            }
            r
        } else {
            let mut r = b << (w - 8);
            for _ in 0..8 {
                r = if r & (1 << (w - 1)) != 0 {
                    ((r << 1) ^ poly) & mask
                } else {
                    (r << 1) & mask
                };
            }
            r
        };
    }
    t
}

fn models() -> &'static Vec<Fast> {
    static F: OnceLock<Vec<Fast>> = OnceLock::new();
    F.get_or_init(|| {
        let same = |k: &CrcModel, m: &CrcModel, init: u32, xo: u32| {
            k.width == m.width
                && k.poly == m.poly
                && k.refin == m.refin
                && k.refout == m.refout
                && k.init == init
                && k.xorout == xo
        };
        let mut list: Vec<CrcModel> = Vec::new();
        for m in CRC_CATALOG {
            list.push(*m);
            let ones = mask_of(m.width);
            for init in [0, ones] {
                for xo in [0, ones] {
                    let known = CRC_CATALOG.iter().any(|k| same(k, m, init, xo))
                        || list.iter().any(|k| same(k, m, init, xo));
                    if !known {
                        list.push(CrcModel {
                            name: "",
                            init,
                            xorout: xo,
                            ..*m
                        });
                    }
                }
            }
        }
        list.into_iter()
            .map(|m| Fast {
                tab: build_tab(m.width, m.poly, m.refin),
                init_reg: if m.refin {
                    reflect(m.init, m.width)
                } else {
                    m.init
                },
                m,
            })
            .collect()
    })
}

fn fast_crc(f: &Fast, d: &[u8]) -> u32 {
    let w = f.m.width;
    let mut reg = f.init_reg;
    if f.m.refin {
        for &b in d {
            reg = (reg >> 8) ^ f.tab[((reg ^ b as u32) & 0xFF) as usize];
        }
    } else {
        for &b in d {
            reg =
                ((reg << 8) ^ f.tab[(((reg >> (w - 8)) ^ b as u32) & 0xFF) as usize]) & mask_of(w);
        }
    }
    if f.m.refin != f.m.refout {
        reg = reflect(reg, w);
    }
    (reg ^ f.m.xorout) & mask_of(w)
}

pub fn search_crc(pk: &[Vec<u8>], hint: usize, o: &CrcOptions) -> Vec<CrcHit> {
    let mut hits: Vec<CrcHit> = Vec::new();
    let mut usable: Vec<&Vec<u8>> = Vec::new();
    for p in pk {
        // a repeated packet is one observation, not two
        if p.len() >= 4 && !usable.contains(&p) {
            usable.push(p);
        }
    }
    if usable.len() < 3 {
        return hits;
    }
    let total = usable.len();
    let need = ((total * 6).div_ceil(10)).max(2);
    let starts = starts_for(o.max_start, hint);
    let add_hit = |hits: &mut Vec<CrcHit>, h: CrcHit| {
        for e in hits.iter_mut() {
            if e.name == h.name
                && e.width == h.width
                && e.data_start == h.data_start
                && e.end_slack == h.end_slack
                && e.crc_big_endian == h.crc_big_endian
            {
                if h.matches > e.matches {
                    *e = h;
                }
                return;
            }
        }
        hits.push(h);
    };
    // phase 1: the catalogue, with the common init / xorout variants
    for w in [8u32, 16, 32] {
        if w < o.min_width {
            continue;
        }
        for s in 0..=o.max_slack {
            for &d in &starts {
                for be in [true, false] {
                    if w == 8 && !be {
                        continue;
                    }
                    let g = Geo { w, d, s, be };
                    let rd: Vec<Option<(u32, usize)>> =
                        usable.iter().map(|p| read_crc(p, &g)).collect();
                    if rd.iter().flatten().count() < need {
                        continue;
                    }
                    for fm in models().iter().filter(|f| f.m.width == w) {
                        let (mut matched, mut seen) = (0, 0);
                        for (i, r) in rd.iter().enumerate() {
                            let Some((val, len)) = r else { continue };
                            seen += 1;
                            if fast_crc(fm, &usable[i][d..d + len]) == *val {
                                matched += 1;
                            } else if seen - matched > total - need {
                                break;
                            }
                        }
                        if matched >= need {
                            let mm = &fm.m;
                            let mut name = if mm.name.is_empty() {
                                name_of(w, mm.poly, mm.init, mm.refin, mm.refout, mm.xorout)
                            } else {
                                mm.name.to_owned()
                            };
                            if mm.name.is_empty() && name.contains("unnamed") {
                                name.push_str(" (init/xorout variant)");
                            }
                            let covered = rd.iter().flatten().next().map(|r| r.1).unwrap_or(0);
                            add_hit(
                                &mut hits,
                                CrcHit {
                                    name,
                                    width: w,
                                    poly: mm.poly,
                                    init: mm.init,
                                    xorout: mm.xorout,
                                    refin: mm.refin,
                                    refout: mm.refout,
                                    crc_big_endian: be,
                                    data_start: d,
                                    end_slack: s,
                                    covered_bytes: covered,
                                    matches: matched,
                                    total,
                                    is_checksum: false,
                                },
                            );
                        }
                    }
                }
            }
        }
    }
    // phase 2: simple checksums
    for s in 0..=o.max_slack {
        for &d in &starts {
            for kind in 0..4 {
                let w = if kind == 3 { 16 } else { 8 };
                for be in [true, false] {
                    if w == 8 && !be {
                        continue;
                    }
                    let g = Geo { w, d, s, be };
                    let mut matched = 0;
                    for p in &usable {
                        let Some((val, len)) = read_crc(p, &g) else {
                            continue;
                        };
                        let data = &p[d..d + len];
                        let sum: u32 = data.iter().map(|v| *v as u32).sum();
                        let x = data.iter().fold(0u32, |a, v| a ^ *v as u32);
                        let want = match kind {
                            0 => sum & 0xFF,
                            1 => x,
                            2 => 0u32.wrapping_sub(sum) & 0xFF,
                            _ => sum & 0xFFFF,
                        };
                        if want == val {
                            matched += 1;
                        }
                    }
                    if matched >= need {
                        let name = [
                            "sum of bytes (8 bit)",
                            "XOR of bytes",
                            "two's complement sum (8 bit)",
                            "sum of bytes (16 bit)",
                        ][kind];
                        add_hit(
                            &mut hits,
                            CrcHit {
                                name: name.into(),
                                width: w,
                                crc_big_endian: be,
                                data_start: d,
                                end_slack: s,
                                matches: matched,
                                total,
                                is_checksum: true,
                                covered_bytes: read_crc(usable[0], &g).map(|r| r.1).unwrap_or(0),
                                ..Default::default()
                            },
                        );
                    }
                }
            }
        }
    }
    // phase 3: solve the polynomial from the differences of packets of equal length
    let has_crc = hits
        .iter()
        .any(|h| !h.is_checksum && h.matches >= need && total >= 3);
    if o.generic && !has_crc && total >= o.min_packets {
        for w in [8u32, 16] {
            if w < o.min_width {
                continue;
            }
            for s in 0..=o.max_slack {
                for &d in &starts {
                    for be in [true, false] {
                        if w == 8 && !be {
                            continue;
                        }
                        let g = Geo { w, d, s, be };
                        solve_generic(&usable, &g, o.min_packets, total, &mut |h| {
                            add_hit(&mut hits, h)
                        });
                    }
                }
            }
        }
    }
    hits.sort_by(|a, b| {
        b.matches
            .cmp(&a.matches)
            .then(a.is_checksum.cmp(&b.is_checksum))
            .then((b.data_start == hint).cmp(&(a.data_start == hint)))
            .then(a.end_slack.cmp(&b.end_slack))
            .then(b.width.cmp(&a.width))
    });
    hits.truncate(12);
    hits
}

/// The raw CRC (init 0, xorout 0) bit by bit; `rp` is the reflected
/// polynomial (used when `ri`).
#[inline]
fn raw_crc(w: u32, poly: u32, rp: u32, ri: bool, ro: bool, d: &[u8]) -> u32 {
    let mask = mask_of(w);
    let mut reg = 0u32;
    if ri {
        for &b in d {
            reg ^= b as u32;
            for _ in 0..8 {
                reg = (reg >> 1) ^ (rp & 0u32.wrapping_sub(reg & 1));
            }
        }
    } else {
        let sh = w - 1;
        for &b in d {
            reg ^= (b as u32) << (w - 8);
            for _ in 0..8 {
                reg = ((reg << 1) ^ (poly & 0u32.wrapping_sub((reg >> sh) & 1))) & mask;
            }
        }
    }
    if ri != ro { reflect(reg, w) } else { reg }
}

fn solve_generic(
    usable: &[&Vec<u8>],
    g: &Geo,
    min_packets: usize,
    total: usize,
    add: &mut dyn FnMut(CrcHit),
) {
    let w = g.w;
    let d = g.d;
    let rd: Vec<Option<(u32, usize)>> = usable.iter().map(|p| read_crc(p, g)).collect();
    let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (i, r) in rd.iter().enumerate() {
        if let Some((_, l)) = r {
            groups.entry(*l).or_default().push(i);
        }
    }
    let Some(best) = groups.values().fold(None::<&Vec<usize>>, |b, v| match b {
        Some(b) if b.len() >= v.len() => Some(b),
        _ => Some(v),
    }) else {
        return;
    };
    if best.len() < min_packets {
        return;
    }
    let (v0, l) = rd[best[0]].unwrap_or((0, 0));
    let r0 = &usable[best[0]][d..d + l];
    let mut diff: Vec<Vec<u8>> = Vec::new();
    let mut dval: Vec<u32> = Vec::new();
    for &k in best.iter().skip(1) {
        let (vk, _) = rd[k].unwrap_or((0, 0));
        let q = &usable[k][d..d + l];
        let x: Vec<u8> = r0.iter().zip(q.iter()).map(|(a, b)| a ^ b).collect();
        let dv = v0 ^ vk;
        if x.iter().all(|v| *v == 0) || dv == 0 {
            continue; // the same message tells nothing about the polynomial
        }
        diff.push(x);
        dval.push(dv);
    }
    if diff.len() + 1 < min_packets {
        return;
    }
    let ones = mask_of(w);
    let npoly = 1u32 << w;
    for ri in [false, true] {
        for ro in [false, true] {
            let mut i = 0u32;
            while i < npoly / 2 {
                let poly = 2 * i + 1;
                i += 1;
                let rp = reflect(poly, w);
                if !diff
                    .iter()
                    .zip(dval.iter())
                    .all(|(x, v)| raw_crc(w, poly, rp, ri, ro, x) == *v)
                {
                    continue;
                }
                // init and xorout: K(L) = value ^ raw = crc(init, L zero bytes) ^ xorout.
                // One length cannot tell init and xorout apart (the first
                // "nice" pair is taken); two lengths or more fix them.
                let base = CrcModel {
                    name: "",
                    width: w,
                    poly,
                    init: 0,
                    refin: ri,
                    refout: ro,
                    xorout: 0,
                };
                let mut kmap: BTreeMap<usize, u32> = BTreeMap::new();
                let mut consistent = true;
                for (k, r) in rd.iter().enumerate() {
                    let Some((val, len)) = r else { continue };
                    let kk = val ^ crc_compute(&base, &usable[k][d..d + len]);
                    match kmap.get(len) {
                        None => {
                            kmap.insert(*len, kk);
                        }
                        Some(e) if *e != kk => {
                            consistent = false;
                            break;
                        }
                        _ => {}
                    }
                }
                if !consistent || kmap.is_empty() {
                    continue;
                }
                let zero_crc = |init: u32, len: usize| {
                    crc_compute(&CrcModel { init, ..base }, &vec![0u8; len])
                };
                let (&fl, &fk) = kmap.iter().next().unwrap_or((&0, &0));
                let mut found: Option<(u32, u32)> = None;
                if kmap.len() == 1 {
                    for init in [0, ones] {
                        let xo = fk ^ zero_crc(init, fl);
                        if xo == 0 || xo == ones {
                            found = Some((init, xo));
                            break;
                        }
                    }
                    if found.is_none() {
                        found = Some((0, fk ^ zero_crc(0, fl)));
                    }
                } else {
                    let order = [0, ones].into_iter().chain(1..ones);
                    for init in order {
                        let xo = fk ^ zero_crc(init, fl);
                        if kmap.iter().all(|(len, k)| (k ^ zero_crc(init, *len)) == xo) {
                            found = Some((init, xo));
                            break;
                        }
                    }
                }
                let Some((fi, fx)) = found else { continue };
                let mm = CrcModel {
                    init: fi,
                    xorout: fx,
                    ..base
                };
                let matched = rd
                    .iter()
                    .enumerate()
                    .filter(|(k, r)| {
                        r.is_some_and(|(v, len)| crc_compute(&mm, &usable[*k][d..d + len]) == v)
                    })
                    .count();
                add(CrcHit {
                    name: name_of(w, poly, fi, ri, ro, fx),
                    width: w,
                    poly,
                    init: fi,
                    xorout: fx,
                    refin: ri,
                    refout: ro,
                    crc_big_endian: g.be,
                    data_start: d,
                    end_slack: g.s,
                    covered_bytes: l,
                    matches: matched,
                    total,
                    is_checksum: false,
                });
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::Rng;

    #[test]
    fn catalogue_check_values() {
        // values over "123456789" from the CRC catalogue
        let want = [
            ("CRC-8", 0xF4),
            ("CRC-16/CCITT-FALSE", 0x29B1),
            ("CRC-16/X-25 (HDLC, PPP FCS)", 0x906E),
            ("CRC-16/ARC", 0xBB3D),
            ("CRC-32/ISO-HDLC (Ethernet, zip)", 0xCBF4_3926),
            ("CRC-32C (Castagnoli)", 0xE306_9283),
            ("CRC-16/DECT-X", 0x007F),
            ("CRC-8/MAXIM (Dallas 1-Wire)", 0xA1),
        ];
        for (n, v) in want {
            let m = CRC_CATALOG.iter().find(|m| m.name == n).unwrap();
            assert_eq!(crc_compute(m, b"123456789"), v, "{n}");
        }
    }

    fn packets(m: &CrcModel, r: &mut Rng, n: usize, len: usize, head: &[u8]) -> Vec<Vec<u8>> {
        (0..n)
            .map(|_| {
                let mut p = head.to_vec();
                let body: Vec<u8> = (0..len).map(|_| r.int(0, 255) as u8).collect();
                p.extend(&body);
                let c = crc_compute(m, &body);
                for k in (0..m.width / 8).rev() {
                    p.push((c >> (8 * k)) as u8);
                }
                p
            })
            .collect()
    }

    #[test]
    fn catalogue_search() {
        let mut r = Rng::new(4);
        let m = CRC_CATALOG
            .iter()
            .find(|m| m.name == "CRC-16/CCITT-FALSE")
            .unwrap();
        let pk = packets(m, &mut r, 8, 10, &[0x2D, 0xD4]);
        let h = search_crc(&pk, 2, &CrcOptions::default());
        assert!(!h.is_empty());
        assert_eq!(h[0].name, m.name);
        assert_eq!(h[0].data_start, 2);
        assert_eq!(h[0].matches, 8);
    }

    #[test]
    fn generic_search_solves_unknown_polynomials() {
        let mut r = Rng::new(5);
        let odd = CrcModel {
            name: "",
            width: 16,
            poly: 0x4F13,
            init: 0xFFFF,
            refin: false,
            refout: false,
            xorout: 0,
        };
        let pk = packets(&odd, &mut r, 6, 12, &[]);
        let h = search_crc(&pk, 0, &CrcOptions::default());
        assert!(
            h.iter().any(|h| h.poly == 0x4F13 && h.matches == 6),
            "{h:?}"
        );
        let odd8 = CrcModel {
            name: "",
            width: 8,
            poly: 0x5D,
            init: 0,
            refin: true,
            refout: true,
            xorout: 0,
        };
        let pk = packets(&odd8, &mut r, 6, 9, &[]);
        let h = search_crc(&pk, 0, &CrcOptions::default());
        assert!(h.iter().any(|h| h.width == 8 && h.matches == 6), "{h:?}");
    }

    #[test]
    fn no_false_crc_in_random_data() {
        let mut r = Rng::new(6);
        let mut confident = 0;
        for _ in 0..5 {
            let pk: Vec<Vec<u8>> = (0..8)
                .map(|_| (0..14).map(|_| r.int(0, 255) as u8).collect())
                .collect();
            let h = search_crc(&pk, 0, &CrcOptions::default());
            confident += h
                .iter()
                .filter(|h| h.matches * 10 >= h.total * 6 && h.matches >= 3)
                .count();
        }
        assert_eq!(confident, 0);
    }
}
