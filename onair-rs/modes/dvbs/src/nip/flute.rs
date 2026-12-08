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

pub fn parse_lct(d: &[u8]) -> Option<LctHeader> {
    if d.len() < 8 {
        return None;
    }
    let mut h = LctHeader {
        version: d[0] >> 4,
        ..Default::default()
    };
    if h.version != 1 {
        return None;
    }
    let c = ((d[0] >> 2) & 3) as usize;
    h.psi = d[0] & 3;
    let s = (d[1] >> 7) as usize;
    let o = ((d[1] >> 5) & 3) as usize;
    let hh = ((d[1] >> 4) & 1) as usize;
    h.close_session = d[1] & 2 != 0;
    h.close_object = d[1] & 1 != 0;
    let hl = d[2] as usize * 4;
    h.codepoint = d[3];
    if hl < 8 || hl > d.len() {
        return None;
    }
    let mut p = 4 + (c + 1) * 4;
    let tsi_bytes = s * 4 + hh * 2;
    let toi_bytes = o * 4 + hh * 2;
    if p + tsi_bytes + toi_bytes > hl {
        return None;
    }
    for i in 0..tsi_bytes {
        h.tsi = (h.tsi << 8) | d[p + i] as u64;
    }
    p += tsi_bytes;
    for i in 0..toi_bytes {
        // wider than 64 bits: the low 64 bits
        h.toi = (h.toi << 8) | d[p + i] as u64;
    }
    p += toi_bytes;
    h.tsi_bits = tsi_bytes as u32 * 8;
    h.toi_bits = toi_bytes as u32 * 8;
    while p < hl {
        let het = d[p];
        let mut len = 4;
        if het < 128 {
            if p + 1 >= hl {
                return None;
            }
            len = d[p + 1] as usize * 4;
            if len < 4 {
                return None;
            }
        }
        if p + len > hl {
            return None;
        }
        if het == 192 {
            h.fdt_instance =
                Some(((d[p + 1] as u32 & 15) << 16) | ((d[p + 2] as u32) << 8) | d[p + 3] as u32);
        } else if het == 64 && len >= 8 {
            let mut l = 0u64;
            for i in 0..6 {
                l = (l << 8) | d[p + 2 + i] as u64;
            }
            let (e, b) = if len >= 12 {
                (
                    u16::from_be_bytes([d[p + 8], d[p + 9]]) as u32,
                    u16::from_be_bytes([d[p + 10], d[p + 11]]) as u32,
                )
            } else {
                (0, 0)
            };
            h.fti = Some((l, e, b));
        }
        p += len;
    }
    h.header_len = hl;
    Some(h)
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

impl FluteReceiver {
    pub fn new(tsi: Option<u64>) -> Self {
        FluteReceiver {
            tsi,
            pending: HashMap::new(),
            done: HashMap::new(),
            done_order: VecDeque::new(),
            entries: BTreeMap::new(),
            data: HashMap::new(),
            data_order: VecDeque::new(),
            data_bytes: 0,
            by_location: HashMap::new(),
            md5s: HashMap::new(),
            stats: FluteStats::default(),
            pending_bytes: 0,
            tick: 0,
            out: Vec::new(),
        }
    }

    pub fn stats(&self) -> &FluteStats {
        &self.stats
    }

    /// Files completed (after gunzip when the FDT says gzip, MD5 checked) since the last call, once per object.
    pub fn take_files(&mut self) -> Vec<FluteFile> {
        std::mem::take(&mut self.out)
    }

    fn valid_symbol(o: &Obj, sbn: u32, esi: u32, len: usize) -> bool {
        let Some((p, l, e, _)) = o.plan else {
            return false;
        };
        if sbn as u64 >= p.n || esi as u64 >= p.symbols(sbn as u64) {
            return false;
        }
        let idx = p.first_symbol(sbn as u64) + esi as u64;
        let start = idx * e as u64;
        if start >= l {
            return false;
        }
        let want = (e as u64).min(l - start);
        // a last symbol may be padded to the symbol length
        len as u64 == want || (idx + 1 == p.t && len as u64 > want && len as u64 <= e as u64)
    }

    fn set_params(&mut self, k: &Key, l: u64, e: u32, b: u32) {
        let Some(o) = self.pending.get_mut(k) else {
            return;
        };
        if l > MAX_OBJECT_BYTES {
            return;
        }
        let Some(p) = BlockPlan::new(l, b, e) else {
            return;
        };
        o.plan = Some((p, l, e, b));
        // rescan
        o.got = 0;
        let keys: Vec<u32> = o.syms.keys().copied().collect();
        for key in keys {
            let len = o.syms[&key].len();
            if Self::valid_symbol(o, key >> 16, key & 0xFFFF, len) {
                o.got += 1;
            } else {
                o.syms.remove(&key);
                o.bytes -= len;
                self.pending_bytes -= len;
                self.stats.bad += 1;
            }
        }
    }

    fn try_complete(&mut self, k: &Key) -> bool {
        let Some(o) = self.pending.get(k) else {
            return false;
        };
        let Some((p, l, e, _)) = o.plan else {
            return false;
        };
        if o.got < p.t {
            return false;
        }
        let mut data = vec![0u8; l as usize];
        for sbn in 0..p.n {
            for esi in 0..p.symbols(sbn) {
                let Some(s) = o.syms.get(&((sbn << 16 | esi) as u32)) else {
                    return false;
                };
                let start = ((p.first_symbol(sbn) + esi) * e as u64) as usize;
                let n = s.len().min(l as usize - start);
                data[start..start + n].copy_from_slice(&s[..n]);
            }
        }
        if let Some(o) = self.pending.remove(k) {
            self.pending_bytes -= o.bytes;
        }
        self.completed(*k, data);
        true
    }

    fn completed(&mut self, k: Key, data: Vec<u8>) {
        if k.1 == 0 {
            // an FDT instance is read again whenever a carousel cycle completes it
            self.fdt_done(k.0, &data);
            return;
        }
        if !self.done.contains_key(&k) {
            self.done_order.push_back(k);
            while self.done_order.len() > 8192 {
                if let Some(old) = self.done_order.pop_front() {
                    self.done.remove(&old);
                }
            }
        }
        self.done.insert(k, Some(data));
        self.deliver(&k);
        // complete objects still waiting for their FDT entry: bounded too
        let mut waiting: usize = self
            .done
            .values()
            .map(|d| d.as_ref().map_or(0, |v| v.len()))
            .sum();
        let mut i = 0;
        while waiting > MAX_PENDING_BYTES && i < self.done_order.len() {
            let key = self.done_order[i];
            if let Some(Some(v)) = self.done.get(&key) {
                waiting -= v.len();
                self.done.remove(&key);
                self.stats.dropped += 1;
            }
            i += 1;
        }
    }

    fn fdt_done(&mut self, tsi: u64, data: &[u8]) {
        let n = data.iter().rposition(|&b| b != 0).map_or(0, |i| i + 1);
        let Some(f) = std::str::from_utf8(&data[..n]).ok().and_then(parse_fdt) else {
            self.stats.bad += 1;
            return;
        };
        self.stats.fdt_instances += 1;
        for x in f.files {
            if x.toi == 0 {
                continue;
            }
            let ek = (tsi, x.toi);
            if !self.entries.contains_key(&ek) && self.entries.len() >= MAX_ENTRIES {
                continue;
            }
            let e = self.entries.entry(ek).or_default();
            let fresh = e.f.location.is_empty() && e.f.ty.is_empty() && e.f.transfer_length == 0;
            e.f = x.clone();
            if !x.location.is_empty() && self.by_location.len() < 4 * MAX_ENTRIES {
                self.by_location.insert(x.location.clone(), ek);
            }
            let k = (tsi, x.toi, 0);
            if x.fec_id != 0 {
                if fresh {
                    self.stats.unsupported_fec += 1;
                }
                e.unsupported = true;
                if let Some(o) = self.pending.remove(&k) {
                    self.pending_bytes -= o.bytes;
                }
                continue;
            }
            e.unsupported = false;
            if let Some(o) = self.pending.get(&k) {
                let fti = o.fti.unwrap_or((0, 0, 0));
                let l = if x.transfer_length > 0 {
                    x.transfer_length
                } else {
                    fti.0
                };
                let ee = if x.e > 0 { x.e } else { fti.1 };
                let bb = if x.b > 0 { x.b } else { fti.2 };
                self.set_params(&k, l, ee, bb);
                self.try_complete(&k);
            } else if self.done.contains_key(&k) {
                self.deliver(&k);
            }
        }
    }

    fn deliver(&mut self, k: &Key) {
        let id = (k.0, k.1);
        let Some(e) = self.entries.get(&id) else {
            return;
        };
        let Some(Some(raw)) = self.done.get(k) else {
            return;
        };
        let f = &e.f;
        let mut out = raw.clone();
        if f.encoding.eq_ignore_ascii_case("gzip")
            && let Some(g) = gunzip(&out, MAX_OBJECT_BYTES as usize)
        {
            out = g;
        }
        let mut md5 = None;
        if !f.md5.is_empty() {
            let ok = md5_base64(raw) == f.md5 || md5_base64(&out) == f.md5;
            if !ok {
                // damaged in transit: the carousel sends it again
                self.stats.md5_bad += 1;
                self.done.remove(k);
                return;
            }
            md5 = Some(true);
        }
        if self.md5s.len() < 4 * MAX_ENTRIES || self.md5s.contains_key(&id) {
            self.md5s.insert(id, md5);
        }
        self.done.insert(*k, None);
        // keep the file (bounded)
        if let Some(old) = self.data.insert(id, out.clone()) {
            self.data_bytes -= old.len();
        } else {
            self.data_order.push_back(id);
        }
        self.data_bytes += out.len();
        while self.data_bytes > MAX_KEPT_BYTES && self.data_order.len() > 1 {
            if let Some(old) = self.data_order.pop_front()
                && let Some(d) = self.data.remove(&old)
            {
                self.data_bytes -= d.len();
            }
        }
        self.stats.files_complete += 1;
        let info = self.file_info(id);
        if self.out.len() < 256 {
            self.out.push(FluteFile { info, data: out });
        }
    }

    fn trim(&mut self) {
        while self.pending_bytes > MAX_PENDING_BYTES && !self.pending.is_empty() {
            let Some(victim) = self
                .pending
                .iter()
                .min_by_key(|(_, o)| o.seen)
                .map(|(k, _)| *k)
            else {
                break;
            };
            if let Some(o) = self.pending.remove(&victim) {
                self.pending_bytes -= o.bytes;
            }
            self.stats.dropped += 1;
        }
    }

    /// One UDP payload. True when it was an ALC packet of this session.
    pub fn push(&mut self, udp: &[u8]) -> bool {
        let Some(h) = parse_lct(udp) else {
            return false;
        };
        if self.tsi.is_some_and(|t| t != h.tsi) {
            self.stats.ignored += 1;
            return false;
        }
        if udp.len() < h.header_len + 5 {
            self.stats.bad += 1;
            return true;
        }
        let p = &udp[h.header_len..];
        let sbn = u16::from_be_bytes([p[0], p[1]]) as u32;
        let esi = u16::from_be_bytes([p[2], p[3]]) as u32;
        let pay = &p[4..];
        self.stats.packets += 1;
        let fdt = h.toi == 0;
        let k: Key = (
            h.tsi,
            h.toi,
            if fdt { h.fdt_instance.unwrap_or(0) } else { 0 },
        );
        if self.done.contains_key(&k) {
            self.stats.duplicates += 1;
            return true;
        }
        let ent = self.entries.get(&(h.tsi, h.toi));
        if !fdt && ent.is_some_and(|e| e.unsupported) {
            self.stats.ignored += 1;
            return true;
        }
        let ent_params = ent.map(|e| (e.f.transfer_length, e.f.e, e.f.b));
        if !self.pending.contains_key(&k) && self.pending.len() >= 4 * MAX_ENTRIES {
            self.stats.dropped += 1;
            return true;
        }
        self.tick += 1;
        let tick = self.tick;
        let o = self.pending.entry(k).or_default();
        o.seen = tick;
        if o.fti.is_none() {
            o.fti = h.fti;
        }
        if o.plan.is_none() {
            let fti = o.fti.unwrap_or((0, 0, 0));
            let params = if let (false, Some((l, e, b))) = (fdt, ent_params) {
                Some((
                    if l > 0 { l } else { fti.0 },
                    if e > 0 { e } else { fti.1 },
                    if b > 0 { b } else { fti.2 },
                ))
            } else if o.fti.is_some() {
                Some(fti)
            } else if fdt && h.close_object && sbn == 0 && esi == 0 {
                // one packet, no FTI
                Some((pay.len() as u64, pay.len() as u32, 1))
            } else {
                None
            };
            if let Some((l, e, b)) = params {
                self.set_params(&k, l, e, b);
            }
        }
        let Some(o) = self.pending.get_mut(&k) else {
            return true;
        };
        let key = sbn << 16 | esi;
        if o.syms.contains_key(&key) {
            self.stats.duplicates += 1;
            return true;
        }
        if o.plan.is_some() && !Self::valid_symbol(o, sbn, esi, pay.len()) {
            self.stats.bad += 1;
            return true;
        }
        if pay.len() > 65536 {
            self.stats.bad += 1;
            return true;
        }
        o.syms.insert(key, pay.to_vec());
        o.bytes += pay.len();
        self.pending_bytes += pay.len();
        if o.plan.is_some() {
            o.got += 1;
        }
        if self.pending_bytes > MAX_PENDING_BYTES {
            self.trim();
        }
        self.try_complete(&k);
        true
    }

    fn file_info(&self, id: (u64, u64)) -> FluteFileInfo {
        let mut i = FluteFileInfo {
            tsi: id.0,
            toi: id.1,
            ..Default::default()
        };
        if let Some(e) = self.entries.get(&id) {
            let f = &e.f;
            i.location = f.location.clone();
            i.ty = f.ty.clone();
            i.length = f.transfer_length;
            i.known = true;
            i.e = f.e;
            i.b = f.b;
            i.unsupported_fec = e.unsupported;
        }
        if let Some(m) = self.md5s.get(&id) {
            i.md5 = *m;
        }
        if let Some(d) = self.data.get(&id) {
            i.complete = true;
            i.symbols_total = if i.e > 0 {
                (d.len() as u64).div_ceil(i.e as u64)
            } else {
                0
            };
            i.symbols_have = i.symbols_total;
            if i.length == 0 {
                i.length = d.len() as u64;
            }
        } else if self.done.get(&(id.0, id.1, 0)).is_some_and(|d| d.is_none()) {
            i.complete = true;
        } else if let Some(o) = self.pending.get(&(id.0, id.1, 0))
            && let Some((p, l, e, b)) = o.plan
        {
            i.symbols_have = o.got;
            i.symbols_total = p.t;
            i.length = l;
            i.e = e;
            i.b = b;
        }
        i
    }

    /// Every file this session knows of, by TOI.
    pub fn files(&self) -> Vec<FluteFileInfo> {
        let mut ids: Vec<(u64, u64)> = self.entries.keys().copied().collect();
        for k in self.pending.keys() {
            if k.1 != 0 && !self.entries.contains_key(&(k.0, k.1)) {
                ids.push((k.0, k.1));
            }
        }
        ids.sort();
        ids.dedup();
        ids.into_iter().map(|id| self.file_info(id)).collect()
    }

    /// The latest complete file of that Content-Location.
    pub fn file_data(&self, location: &str) -> Option<&[u8]> {
        let id = self.by_location.get(location)?;
        self.data.get(id).map(|v| v.as_slice())
    }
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

/// UDP payloads of one object: `fdt` true for the FDT (TOI 0, EXT_FDT), else a file with `toi`.
pub fn alc_packets(
    p: &AlcParams,
    toi: u64,
    data: &[u8],
    fdt: bool,
    e: u32,
    b: u32,
) -> Vec<Vec<u8>> {
    let mut out = Vec::new();
    let n = data.len();
    let Some(bp) = BlockPlan::new(n as u64, b, e) else {
        return out;
    };
    let wide_tsi = p.tsi > 0xFFFF;
    let wide_toi = p.toi_bits > 16;
    let tsi_bytes = if wide_tsi { 6 } else { 2 };
    let toi_bytes = if wide_toi { 6 } else { 2 };
    let fti = p.fti || fdt;
    let ext = if fdt { 4 } else { 0 } + if fti { 12 } else { 0 };
    let hdr = 8 + tsi_bytes + toi_bytes + ext;
    for sbn in 0..bp.n {
        for esi in 0..bp.symbols(sbn) {
            let start = ((bp.first_symbol(sbn) + esi) * e as u64) as usize;
            let len = (e as usize).min(n - start);
            let last = sbn + 1 == bp.n && esi + 1 == bp.symbols(sbn);
            let mut v = Vec::with_capacity(hdr + 4 + len);
            v.push(0x10);
            v.push(
                if wide_tsi { 0x80 } else { 0 }
                    | if wide_toi { 0x20 } else { 0 }
                    | 0x10
                    | last as u8,
            );
            v.push((hdr / 4) as u8);
            v.push(0);
            v.extend_from_slice(&[0; 4]); // CCI
            for i in 0..tsi_bytes {
                v.push((p.tsi >> (8 * (tsi_bytes - 1 - i))) as u8);
            }
            for i in 0..toi_bytes {
                v.push((toi >> (8 * (toi_bytes - 1 - i))) as u8);
            }
            if fdt {
                v.extend_from_slice(&[
                    192,
                    0x10 | ((p.fdt_instance >> 16) & 15) as u8,
                    (p.fdt_instance >> 8) as u8,
                    p.fdt_instance as u8,
                ]);
            }
            if fti {
                v.extend_from_slice(&[64, 3]);
                v.extend_from_slice(&(n as u64).to_be_bytes()[2..]);
                v.extend_from_slice(&(e as u16).to_be_bytes());
                v.extend_from_slice(&(b as u16).to_be_bytes());
            }
            v.extend_from_slice(&(sbn as u16).to_be_bytes());
            v.extend_from_slice(&(esi as u16).to_be_bytes());
            v.extend_from_slice(&data[start..start + len]);
            out.push(v);
        }
    }
    out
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn md5_and_base64_vectors() {
        assert_eq!(md5_base64(b""), "1B2M2Y8AsgTpgAmY7PhCfg==");
        let h = md5(b"The quick brown fox jumps over the lazy dog");
        assert_eq!(h[..4], [0x9e, 0x10, 0x7d, 0x9d]);
        assert_eq!(base64(b"foob"), "Zm9vYg==");
        let long: Vec<u8> = (0..1000u32).map(|i| i as u8).collect();
        assert_eq!(md5(&long).len(), 16);
    }

    fn sender() -> FluteSender {
        let mut s = FluteSender::new(AlcParams {
            tsi: 5,
            ..Default::default()
        });
        for k in 0..4u64 {
            s.files.push(AlcFile {
                location: format!("file{k}.bin"),
                ty: "application/octet-stream".into(),
                toi: k + 1,
                data: (0..(3000 + 7919 * k as usize))
                    .map(|i| (i * 13 + k as usize) as u8)
                    .collect(),
                e: if k == 3 { 1000 } else { 0 },
                b: if k == 3 { 9 } else { 0 },
                md5: true,
            });
        }
        s
    }

    #[test]
    fn files_in_any_order_with_losses() {
        let s = sender();
        // the files first, the FDT last; a third of the packets lost in the first cycle; shuffled
        let mut pk = s.cycle(false);
        let mut x = 12345u32;
        let mut rnd = move || {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            x
        };
        for i in (1..pk.len()).rev() {
            let j = rnd() as usize % (i + 1);
            pk.swap(i, j);
        }
        let mut r = FluteReceiver::new(Some(5));
        for p in &pk {
            if rnd() % 3 != 0 {
                r.push(p);
            }
        }
        for p in &s.cycle(true) {
            r.push(p);
        }
        let got = r.take_files();
        assert_eq!(got.len(), 4);
        for f in &s.files {
            assert_eq!(r.file_data(&f.location), Some(&f.data[..]));
        }
        assert!(got.iter().all(|g| g.info.md5 == Some(true)));
        // a third cycle: nothing new
        for p in &s.cycle(true) {
            r.push(p);
        }
        assert!(r.take_files().is_empty());
        // garbage
        for n in [0usize, 1, 7, 8, 30, 2000] {
            let v: Vec<u8> = (0..n).map(|_| rnd() as u8).collect();
            r.push(&v);
            let mut w = v.clone();
            if w.len() > 3 {
                w[0] = 0x10;
                w[2] = 3;
            }
            r.push(&w);
        }
    }
}
