// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-NIP announcement channel transport (ETSI TS 103 876 clause 8.2, the FLUTE profile of ETSI TS 103 769 annex F):
//! ALC / LCT packets (RFC 5775, RFC 5651) over UDP carry files described by a File Delivery Table (FDT, RFC 6726) that
//! is itself an object with TOI 0. FEC encoding id 0 (no code): the FEC payload ID is a 16-bit source block number and a
//! 16-bit encoding symbol id; blocks are cut as in RFC 5052 clause 9.1. The receiver collects the packets of every
//! object, so files can arrive before the FDT, in any order, with losses (the carousel repeats them) and duplicates.

use std::collections::{BTreeMap, HashMap, VecDeque};

/// The fixed part of an LCT header and the extensions FLUTE uses.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LctHeader {
    pub version: u8,
    pub psi: u8,
    pub codepoint: u8,
    pub tsi: u64,
    pub toi: u64,
    pub tsi_bits: u32,
    pub toi_bits: u32,
    pub close_session: bool,
    pub close_object: bool,
    /// EXT_FDT (HET 192): the FDT instance id.
    pub fdt_instance: Option<u32>,
    /// EXT_FTI (HET 64): transfer length, symbol length, maximum source block length.
    pub fti: Option<(u64, u32, u32)>,
    /// Bytes up to the FEC payload ID.
    pub header_len: usize,
}

/// RFC 5052 clause 9.1: how an object of L bytes is cut into source blocks of at most B symbols of E bytes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BlockPlan {
    pub t: u64,
    pub n: u64,
    pub large: u64,
    pub small: u64,
    pub n_large: u64,
}

impl BlockPlan {
    /// `None` for L = 0, B = 0, E = 0 or a plan that needs more than 65536 blocks.
    pub fn new(l: u64, b: u32, e: u32) -> Option<BlockPlan> {
        if l == 0 || b == 0 || e == 0 {
            return None;
        }
        let t = l.div_ceil(e as u64);
        let n = t.div_ceil(b as u64);
        let p = BlockPlan {
            t,
            n,
            large: t.div_ceil(n),
            small: t / n,
            n_large: t - (t / n) * n,
        };
        (p.n <= 65536 && p.large <= 65536).then_some(p)
    }
    pub fn symbols(&self, sbn: u64) -> u64 {
        if sbn < self.n_large {
            self.large
        } else {
            self.small
        }
    }
    pub fn first_symbol(&self, sbn: u64) -> u64 {
        if sbn <= self.n_large {
            sbn * self.large
        } else {
            self.n_large * self.large + (sbn - self.n_large) * self.small
        }
    }
}

/// One File entry of an FDT instance.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FdtFile {
    pub location: String,
    pub ty: String,
    pub encoding: String,
    pub md5: String,
    pub toi: u64,
    pub content_length: u64,
    pub transfer_length: u64,
    pub fec_id: u32,
    pub e: u32,
    pub b: u32,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Fdt {
    pub files: Vec<FdtFile>,
    pub expires: u64,
}

fn num(s: Option<&str>) -> u64 {
    s.and_then(|v| v.trim().parse().ok()).unwrap_or(0)
}

/// The FDT-Instance defaults are copied into each File that does not give its own.
pub fn parse_fdt(xml: &str) -> Option<Fdt> {
    let doc = roxmltree::Document::parse(xml).ok()?;
    let root = doc.root_element();
    if root.tag_name().name() != "FDT-Instance" {
        return None;
    }
    let d_enc = num(root.attribute("FEC-OTI-FEC-Encoding-ID")) as u32;
    let d_b = num(root.attribute("FEC-OTI-Maximum-Source-Block-Length")) as u32;
    let d_e = num(root.attribute("FEC-OTI-Encoding-Symbol-Length")) as u32;
    let d_encoding = root.attribute("Content-Encoding").unwrap_or("");
    let mut out = Fdt {
        files: Vec::new(),
        expires: num(root.attribute("Expires")),
    };
    for f in root
        .children()
        .filter(|n| n.is_element() && n.tag_name().name() == "File")
    {
        let Some(toi) = f.attribute("TOI") else {
            continue;
        };
        let content_length = num(f.attribute("Content-Length"));
        out.files.push(FdtFile {
            location: f.attribute("Content-Location").unwrap_or("").into(),
            ty: f.attribute("Content-Type").unwrap_or("").into(),
            encoding: f.attribute("Content-Encoding").unwrap_or(d_encoding).into(),
            md5: f.attribute("Content-MD5").unwrap_or("").into(),
            toi: num(Some(toi)),
            content_length,
            transfer_length: f
                .attribute("Transfer-Length")
                .map_or(content_length, |v| num(Some(v))),
            fec_id: f
                .attribute("FEC-OTI-FEC-Encoding-ID")
                .map_or(d_enc, |v| num(Some(v)) as u32),
            b: f.attribute("FEC-OTI-Maximum-Source-Block-Length")
                .map_or(d_b, |v| num(Some(v)) as u32),
            e: f.attribute("FEC-OTI-Encoding-Symbol-Length")
                .map_or(d_e, |v| num(Some(v)) as u32),
        });
        if out.files.len() >= 4096 {
            break;
        }
    }
    Some(out)
}

// ------------------------------------------------------------------ MD5 (RFC 1321) and base64 (RFC 4648)
fn md5_block(st: &mut [u32; 4], p: &[u8]) {
    const K: [u32; 64] = [
        0xd76aa478, 0xe8c7b756, 0x242070db, 0xc1bdceee, 0xf57c0faf, 0x4787c62a, 0xa8304613,
        0xfd469501, 0x698098d8, 0x8b44f7af, 0xffff5bb1, 0x895cd7be, 0x6b901122, 0xfd987193,
        0xa679438e, 0x49b40821, 0xf61e2562, 0xc040b340, 0x265e5a51, 0xe9b6c7aa, 0xd62f105d,
        0x02441453, 0xd8a1e681, 0xe7d3fbc8, 0x21e1cde6, 0xc33707d6, 0xf4d50d87, 0x455a14ed,
        0xa9e3e905, 0xfcefa3f8, 0x676f02d9, 0x8d2a4c8a, 0xfffa3942, 0x8771f681, 0x6d9d6122,
        0xfde5380c, 0xa4beea44, 0x4bdecfa9, 0xf6bb4b60, 0xbebfbc70, 0x289b7ec6, 0xeaa127fa,
        0xd4ef3085, 0x04881d05, 0xd9d4d039, 0xe6db99e5, 0x1fa27cf8, 0xc4ac5665, 0xf4292244,
        0x432aff97, 0xab9423a7, 0xfc93a039, 0x655b59c3, 0x8f0ccc92, 0xffeff47d, 0x85845dd1,
        0x6fa87e4f, 0xfe2ce6e0, 0xa3014314, 0x4e0811a1, 0xf7537e82, 0xbd3af235, 0x2ad7d2bb,
        0xeb86d391,
    ];
    const R: [u32; 16] = [7, 12, 17, 22, 5, 9, 14, 20, 4, 11, 16, 23, 6, 10, 15, 21];
    let mut m = [0u32; 16];
    for (i, w) in m.iter_mut().enumerate() {
        *w = u32::from_le_bytes([p[4 * i], p[4 * i + 1], p[4 * i + 2], p[4 * i + 3]]);
    }
    let [mut a, mut b, mut c, mut d] = *st;
    for i in 0..64 {
        let (f, g) = match i / 16 {
            0 => ((b & c) | (!b & d), i),
            1 => ((d & b) | (!d & c), (5 * i + 1) & 15),
            2 => (b ^ c ^ d, (3 * i + 5) & 15),
            _ => (c ^ (b | !d), (7 * i) & 15),
        };
        let t = d;
        d = c;
        c = b;
        let x = a.wrapping_add(f).wrapping_add(K[i]).wrapping_add(m[g]);
        b = b.wrapping_add(x.rotate_left(R[(i / 16) * 4 + i % 4]));
        a = t;
    }
    st[0] = st[0].wrapping_add(a);
    st[1] = st[1].wrapping_add(b);
    st[2] = st[2].wrapping_add(c);
    st[3] = st[3].wrapping_add(d);
}

pub fn md5(d: &[u8]) -> [u8; 16] {
    let mut st = [0x67452301u32, 0xefcdab89, 0x98badcfe, 0x10325476];
    let mut chunks = d.chunks_exact(64);
    for c in &mut chunks {
        md5_block(&mut st, c);
    }
    let r = chunks.remainder();
    let mut tail = [0u8; 128];
    tail[..r.len()].copy_from_slice(r);
    tail[r.len()] = 0x80;
    let total = if r.len() + 9 <= 64 { 64 } else { 128 };
    tail[total - 8..total].copy_from_slice(&(d.len() as u64).wrapping_mul(8).to_le_bytes());
    for c in tail[..total].chunks_exact(64) {
        md5_block(&mut st, c);
    }
    let mut out = [0u8; 16];
    for (k, w) in st.iter().enumerate() {
        out[4 * k..4 * k + 4].copy_from_slice(&w.to_le_bytes());
    }
    out
}

pub fn base64(d: &[u8]) -> String {
    const T: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut o = String::with_capacity(d.len().div_ceil(3) * 4);
    for c in d.chunks(3) {
        let v = (c[0] as u32) << 16
            | (*c.get(1).unwrap_or(&0) as u32) << 8
            | *c.get(2).unwrap_or(&0) as u32;
        o.push(T[(v >> 18) as usize] as char);
        o.push(T[((v >> 12) & 63) as usize] as char);
        o.push(if c.len() > 1 {
            T[((v >> 6) & 63) as usize] as char
        } else {
            '='
        });
        o.push(if c.len() > 2 {
            T[(v & 63) as usize] as char
        } else {
            '='
        });
    }
    o
}

/// The Content-MD5 of an FDT entry: base64 of the MD5 digest.
pub fn md5_base64(d: &[u8]) -> String {
    base64(&md5(d))
}

/// gzip (RFC 1952) to bytes, at most `limit` bytes out.
pub fn gunzip(d: &[u8], limit: usize) -> Option<Vec<u8>> {
    if d.len() < 18 || d[0] != 0x1F || d[1] != 0x8B || d[2] != 8 {
        return None;
    }
    let flg = d[3];
    let mut p = 10;
    if flg & 4 != 0 {
        let xl = u16::from_le_bytes([*d.get(p)?, *d.get(p + 1)?]) as usize;
        p += 2 + xl;
    }
    for bit in [8u8, 16] {
        if flg & bit != 0 {
            while *d.get(p)? != 0 {
                p += 1;
            }
            p += 1;
        }
    }
    if flg & 2 != 0 {
        p += 2;
    }
    let body = d.get(p..d.len().checked_sub(8)?)?;
    miniz_oxide::inflate::decompress_to_vec_with_limit(body, limit).ok()
}

// ------------------------------------------------------------------ the receiver
/// One file of a session as the receiver sees it.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FluteFileInfo {
    pub tsi: u64,
    pub toi: u64,
    /// Empty until the FDT names the TOI.
    pub location: String,
    pub ty: String,
    /// Transfer length in bytes, 0 until known.
    pub length: u64,
    pub symbols_have: u64,
    pub symbols_total: u64,
    /// The FDT describes it.
    pub known: bool,
    pub complete: bool,
    /// `Some(true)` the digest matched; `None` none given.
    pub md5: Option<bool>,
    pub unsupported_fec: bool,
    pub e: u32,
    pub b: u32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct FluteStats {
    pub packets: u64,
    pub bad: u64,
    pub duplicates: u64,
    pub ignored: u64,
    pub fdt_instances: u64,
    pub files_complete: u64,
    pub md5_bad: u64,
    pub unsupported_fec: u64,
    pub dropped: u64,
}

type Key = (u64, u64, u32); // tsi, toi, FDT instance (0 for files)

#[derive(Default)]
struct Obj {
    syms: BTreeMap<u32, Vec<u8>>,
    plan: Option<(BlockPlan, u64, u32, u32)>, // plan, L, E, B
    got: u64,
    bytes: usize,
    seen: u64,
    fti: Option<(u64, u32, u32)>,
}

#[derive(Default)]
struct Entry {
    f: FdtFile,
    unsupported: bool,
}

/// The largest object taken.
pub const MAX_OBJECT_BYTES: u64 = 32 << 20;
/// Bytes of incomplete objects kept, at most.
pub const MAX_PENDING_BYTES: usize = 24 << 20;
/// Bytes of complete files kept, at most (the oldest go first).
pub const MAX_KEPT_BYTES: usize = 32 << 20;
pub const MAX_ENTRIES: usize = 512;

/// A complete file.
#[derive(Clone, Debug)]
pub struct FluteFile {
    pub info: FluteFileInfo,
    pub data: Vec<u8>,
}

/// Receives the objects of FLUTE sessions (one, or any with `tsi` `None`).
pub struct FluteReceiver {
    tsi: Option<u64>,
    pending: HashMap<Key, Obj>,
    /// Complete objects waiting for their FDT entry (raw), or delivered (None).
    done: HashMap<Key, Option<Vec<u8>>>,
    done_order: VecDeque<Key>,
    entries: BTreeMap<(u64, u64), Entry>,
    data: HashMap<(u64, u64), Vec<u8>>,
    data_order: VecDeque<(u64, u64)>,
    data_bytes: usize,
    by_location: HashMap<String, (u64, u64)>,
    md5s: HashMap<(u64, u64), Option<bool>>,
    stats: FluteStats,
    pending_bytes: usize,
    tick: u64,
    /// Files completed since the last [`FluteReceiver::take_files`].
    out: Vec<FluteFile>,
}

// ------------------------------------------------------------------ the sender (test signals)
/// A file to send.
#[derive(Clone, Debug, Default)]
pub struct AlcFile {
    pub location: String,
    pub ty: String,
    pub toi: u64,
    pub data: Vec<u8>,
    /// 0: the sender's default.
    pub e: u32,
    pub b: u32,
    pub md5: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct AlcParams {
    pub tsi: u64,
    pub e: u32,
    pub b: u32,
    /// 16 (S = 0, H = 1) or 48 (S = 0, O = 1, H = 1).
    pub toi_bits: u32,
    pub fdt_instance: u32,
    /// EXT_FTI on every packet.
    pub fti: bool,
    /// Written to the FDT; only 0 is something the receiver can use.
    pub fec_id: u32,
}

impl Default for AlcParams {
    fn default() -> Self {
        AlcParams {
            tsi: 0,
            e: 1380,
            b: 5500,
            toi_bits: 16,
            fdt_instance: 1,
            fti: true,
            fec_id: 0,
        }
    }
}

fn xml_esc(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

/// A FLUTE sender for test signals.
#[derive(Clone, Debug, Default)]
pub struct FluteSender {
    pub p: AlcParams,
    pub files: Vec<AlcFile>,
}

impl FluteSender {
    pub fn new(p: AlcParams) -> Self {
        FluteSender {
            p,
            files: Vec::new(),
        }
    }

    /// The FDT instance document.
    pub fn fdt(&self) -> String {
        let p = &self.p;
        let mut o = format!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<FDT-Instance xmlns=\"urn:IETF:metadata:2005:FLUTE:FDT\" xmlns:sv=\"urn:3gpp:metadata:2009:MBMS:schemaVersion\" Expires=\"3911896521\" FEC-OTI-FEC-Encoding-ID=\"{}\" FEC-OTI-FEC-Instance-ID=\"0\" FEC-OTI-Maximum-Source-Block-Length=\"{}\" FEC-OTI-Encoding-Symbol-Length=\"{}\">\n",
            p.fec_id, p.b, p.e
        );
        for f in &self.files {
            let e = if f.e > 0 { f.e } else { p.e };
            let b = if f.b > 0 { f.b } else { p.b };
            o += &format!(
                "<File Content-Location=\"{}\" TOI=\"{}\" Content-Length=\"{}\" Transfer-Length=\"{}\" Content-Type=\"{}\" Content-Encoding=\"null\"",
                xml_esc(&f.location),
                f.toi,
                f.data.len(),
                f.data.len(),
                xml_esc(&f.ty)
            );
            if f.md5 {
                o += &format!(" Content-MD5=\"{}\"", md5_base64(&f.data));
            }
            o += &format!(
                " FEC-OTI-FEC-Encoding-ID=\"{}\" FEC-OTI-Maximum-Source-Block-Length=\"{b}\" FEC-OTI-Encoding-Symbol-Length=\"{e}\">\n<sv:delimiter>0</sv:delimiter>\n</File>\n",
                p.fec_id
            );
        }
        o + "<sv:schemaVersion>4</sv:schemaVersion>\n</FDT-Instance>\n"
    }

    /// One carousel cycle: the FDT packets, then every file's (`fdt_first` false: the FDT last).
    pub fn cycle(&self, fdt_first: bool) -> Vec<Vec<u8>> {
        let x = self.fdt();
        let f = alc_packets(&self.p, 0, x.as_bytes(), true, self.p.e, self.p.b);
        let mut out = Vec::new();
        if fdt_first {
            out.extend(f.iter().cloned());
        }
        for a in &self.files {
            out.extend(alc_packets(
                &self.p,
                a.toi,
                &a.data,
                false,
                if a.e > 0 { a.e } else { self.p.e },
                if a.b > 0 { a.b } else { self.p.b },
            ));
        }
        if !fdt_first {
            out.extend(f);
        }
        out
    }
}

mod alc_packets;
mod flute_receiver;
mod parse_lct;
pub use alc_packets::*;
pub use parse_lct::*;

#[cfg(test)]
mod tests;
