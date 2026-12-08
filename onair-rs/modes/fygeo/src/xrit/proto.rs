// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LRIT / HRIT (xRIT) above the frame layer (port of core/src/goes/goes_proto.cpp, copied from the
//! wxsat crate's GOES port and widened to the GK-2A dialect, other packet zone sizes and whole-file
//! output for FengYun-4).
//!
//! GOES dialect (Elektro-L uses it too): VCDU (892 bytes): 6-byte primary header, 2-byte M_PDU header (11-bit first header pointer), 884
//! bytes of packet zone; virtual channel 63 is fill. CP_PDUs (space packets, APID 2047 idle) carry user
//! data ending in a CRC-16. A file is the user data of the packets of one APID from a "first" to a
//! "last" segment flag: a 10-byte transport header, then the LRIT / HRIT file (primary header type 0,
//! secondary headers 1 .. 131, data field). Rice images send one scan line a packet after the header
//! packet; the segments of a full disk or mesoscale image (header 128) are put together here.
//!
//! GK-2A dialect: header 7 is the DES key number (non-zero: the data field is encrypted), header 128
//! is a short segment record (sequence, count, first line), header 131 the observation time. A picture
//! segment is a JPEG 2000 codestream; the segments of a picture share their file name up to the last
//! `_`. Encrypted segments wait (bounded) until a key file with their key is loaded.

use crate::ccsds::{self, Packet, PacketDemux, RiceParams};
use crate::des::Des;
use std::collections::{HashMap, VecDeque};

/// Packet zone of a GOES / Elektro / GK-2A VCDU (VCDU 892 bytes).
pub const ZONE_BYTES: usize = 884;
pub const FILL_VCID: usize = 63;
pub const IDLE_APID: u16 = 2047;
pub const TP_HEADER: usize = 10;
/// Pictures larger than this (pixels) are not kept.
const MAX_PIXELS: usize = 6000 * 6000;
/// All kept pictures together.
const PIXEL_BUDGET: usize = 80_000_000;
/// A file larger than this is cut off (marked with errors).
const MAX_FILE: usize = 48 << 20;
const MAX_PRODUCTS: usize = 40;

fn be16(p: &[u8]) -> u32 {
    (p[0] as u32) << 8 | p[1] as u32
}
fn be32(p: &[u8]) -> u32 {
    be16(p) << 16 | be16(&p[2..])
}
fn text(p: &[u8]) -> String {
    let s = String::from_utf8_lossy(p).into_owned();
    s.trim_end_matches(['\0', ' ']).to_string()
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Headers {
    pub file_type: i32,
    pub header_length: u32,
    pub data_bits: u64,
    pub has_image: bool,
    pub bpp: i32,
    pub columns: i32,
    pub lines: i32,
    pub compression: i32,
    pub has_nav: bool,
    pub projection: String,
    pub cfac: i32,
    pub lfac: i32,
    pub coff: i32,
    pub loff: i32,
    pub annotation: String,
    pub has_time: bool,
    pub days: i32,
    pub ms_of_day: u32,
    pub ancillary: String,
    pub header_text: String,
    pub has_seg: bool,
    pub image_id: i32,
    pub seg_seq: i32,
    pub start_col: i32,
    pub start_line: i32,
    pub max_seg: i32,
    pub max_col: i32,
    pub max_row: i32,
    pub has_noaa: bool,
    pub product_id: i32,
    pub sub_id: i32,
    pub parameter: i32,
    pub noaa_compression: i32,
    pub has_rice: bool,
    pub rice_flags: i32,
    pub rice_ppb: i32,
    pub rice_lines: i32,
    /// GK-2A: the DES key number (0: not encrypted).
    pub key_no: i32,
    /// GK-2A: observation time text (header 131).
    pub obs_time: String,
}

/// The header layout of a downlink.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Dialect {
    #[default]
    Goes,
    Gk2a,
}

/// None when the primary header is missing or the records do not fit.
pub fn parse_headers(p: &[u8], dialect: Dialect) -> Option<Headers> {
    let gk = dialect == Dialect::Gk2a;
    if p.len() < 16 || p[0] != 0 || be16(&p[1..]) != 16 {
        return None;
    }
    let mut h = Headers {
        file_type: p[3] as i32,
        header_length: be32(&p[4..]),
        data_bits: (be32(&p[8..]) as u64) << 32 | be32(&p[12..]) as u64,
        ..Default::default()
    };
    let hl = h.header_length as usize;
    if hl < 16 || hl > p.len() {
        return None;
    }
    let mut i = 16;
    while i + 3 <= hl {
        let ty = p[i];
        let len = be16(&p[i + 1..]) as usize;
        if len < 3 || i + len > hl {
            return None;
        }
        let r = &p[i + 3..i + len];
        let i16_ = |o: usize| be16(&r[o..]) as i32;
        match ty {
            1 if r.len() >= 6 => {
                h.has_image = true;
                h.bpp = r[0] as i32;
                h.columns = i16_(1);
                h.lines = i16_(3);
                h.compression = r[5] as i32;
            }
            2 if r.len() >= 48 => {
                h.has_nav = true;
                h.projection = text(&r[..32]);
                h.cfac = be32(&r[32..]) as i32;
                h.lfac = be32(&r[36..]) as i32;
                h.coff = be32(&r[40..]) as i32;
                h.loff = be32(&r[44..]) as i32;
            }
            4 => h.annotation = text(r),
            5 if r.len() >= 7 => {
                h.has_time = true;
                h.days = i16_(1);
                h.ms_of_day = be32(&r[3..]);
            }
            6 => h.ancillary = text(r),
            7 if gk && r.len() >= 4 => h.key_no = (be32(r) & 0xFFFF) as i32,
            128 if gk => {
                if r.len() >= 4 {
                    h.has_seg = true;
                    h.seg_seq = r[0] as i32;
                    h.max_seg = r[1] as i32;
                    h.start_line = i16_(2);
                }
            }
            129 | 131 if gk => {
                if ty == 131 {
                    h.obs_time = text(r);
                }
            }
            128 if r.len() >= 14 => {
                h.has_seg = true;
                h.image_id = i16_(0);
                h.seg_seq = i16_(2);
                h.start_col = i16_(4);
                h.start_line = i16_(6);
                h.max_seg = i16_(8);
                h.max_col = i16_(10);
                h.max_row = i16_(12);
            }
            129 if r.len() >= 11 => {
                h.has_noaa = true;
                h.product_id = i16_(4);
                h.sub_id = i16_(6);
                h.parameter = i16_(8);
                h.noaa_compression = r[10] as i32;
            }
            130 => h.header_text = text(r),
            131 if r.len() >= 4 => {
                h.has_rice = true;
                h.rice_flags = i16_(0);
                h.rice_ppb = r[2] as i32;
                h.rice_lines = r[3] as i32;
            }
            _ => {}
        }
        i += len;
    }
    Some(h)
}

fn put16(v: &mut Vec<u8>, x: u32) {
    v.extend_from_slice(&(x as u16).to_be_bytes());
}
fn put32(v: &mut Vec<u8>, x: u32) {
    v.extend_from_slice(&x.to_be_bytes());
}

/// The header records of `h`, the primary header's lengths filled in.
pub fn build_headers(h: &Headers, dialect: Dialect) -> Vec<u8> {
    let mut s = Vec::new();
    let rec = |s: &mut Vec<u8>, ty: u8, body: &[u8]| {
        s.push(ty);
        put16(s, body.len() as u32 + 3);
        s.extend_from_slice(body);
    };
    if h.has_image {
        let mut b = vec![h.bpp as u8];
        put16(&mut b, h.columns as u32);
        put16(&mut b, h.lines as u32);
        b.push(h.compression as u8);
        rec(&mut s, 1, &b);
    }
    if h.has_nav {
        let mut b = h.projection.as_bytes().to_vec();
        b.resize(32, b' ');
        for v in [h.cfac, h.lfac, h.coff, h.loff] {
            put32(&mut b, v as u32);
        }
        rec(&mut s, 2, &b);
    }
    if !h.annotation.is_empty() {
        rec(&mut s, 4, h.annotation.as_bytes());
    }
    if h.has_time {
        let mut b = vec![0x40];
        put16(&mut b, h.days as u32);
        put32(&mut b, h.ms_of_day);
        rec(&mut s, 5, &b);
    }
    if !h.ancillary.is_empty() {
        rec(&mut s, 6, h.ancillary.as_bytes());
    }
    if dialect == Dialect::Gk2a {
        if h.has_image || h.key_no != 0 {
            let mut b = Vec::new();
            put32(&mut b, h.key_no as u32);
            rec(&mut s, 7, &b);
        }
        if h.has_seg {
            let mut b = vec![h.seg_seq as u8, h.max_seg as u8];
            put16(&mut b, h.start_line as u32);
            rec(&mut s, 128, &b);
        }
    } else if h.has_seg {
        let mut b = Vec::new();
        for v in [
            h.image_id,
            h.seg_seq,
            h.start_col,
            h.start_line,
            h.max_seg,
            h.max_col,
            h.max_row,
        ] {
            put16(&mut b, v as u32);
        }
        rec(&mut s, 128, &b);
    }
    if h.has_noaa {
        let mut b = b"NOAA".to_vec();
        for v in [h.product_id, h.sub_id, h.parameter] {
            put16(&mut b, v as u32);
        }
        b.push(h.noaa_compression as u8);
        rec(&mut s, 129, &b);
    }
    if !h.header_text.is_empty() {
        rec(&mut s, 130, h.header_text.as_bytes());
    }
    if h.has_rice {
        let mut b = Vec::new();
        put16(&mut b, h.rice_flags as u32);
        b.push(h.rice_ppb as u8);
        b.push(h.rice_lines as u8);
        rec(&mut s, 131, &b);
    }
    let mut out = vec![0];
    put16(&mut out, 16);
    out.push(h.file_type as u8);
    put32(&mut out, 16 + s.len() as u32);
    out.extend_from_slice(&h.data_bits.to_be_bytes());
    out.extend_from_slice(&s);
    out
}

/// A whole file: headers (lengths filled in) and the data field.
pub fn make_file(h: &Headers, data: &[u8], dialect: Dialect) -> Vec<u8> {
    let mut f = build_headers(h, dialect);
    f.extend_from_slice(data);
    f
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    FullDisk,
    Meso,
    Conus,
    Image,
    Emwin,
    Admin,
    Dcs,
    Text,
    Other,
}

impl Kind {
    pub fn name(self) -> &'static str {
        match self {
            Kind::FullDisk => "Full disk",
            Kind::Meso => "Mesoscale",
            Kind::Conus => "CONUS",
            Kind::Image => "Image",
            Kind::Emwin => "EMWIN",
            Kind::Admin => "Admin message",
            Kind::Dcs => "DCS",
            Kind::Text => "Text",
            Kind::Other => "Other",
        }
    }
}

pub fn classify(h: &Headers) -> Kind {
    let a = &h.annotation;
    let has = |t: &str| a.contains(t);
    if h.file_type == 2 {
        return Kind::Admin;
    }
    if h.file_type == 130 {
        return Kind::Dcs;
    }
    if h.file_type == 214
        || (h.has_noaa && h.product_id == 9)
        || has(".ZIS")
        || has(".TXT")
        || has("EMWIN")
    {
        return Kind::Emwin;
    }
    if h.file_type == 0 || h.has_image {
        // GK-2A local area / Korea
        if has("_LA_") || has("_ELA_") || has("_KO_") {
            return Kind::Meso;
        }
        if has("CMIPM") || has("-M1") || has("-M2") || has("_M1_") || has("_M2_") || has("Meso") {
            return Kind::Meso;
        }
        if has("CMIPF") || has("FD") || has("Full") {
            return Kind::FullDisk;
        }
        if has("CMIPC") || has("CONUS") {
            return Kind::Conus;
        }
        return Kind::Image;
    }
    if h.file_type == 1 {
        return Kind::Text;
    }
    Kind::Other
}

pub fn compression_name(h: &Headers) -> &'static str {
    if h.has_noaa {
        return match h.noaa_compression {
            0 => "none",
            1 => "Rice",
            2 => "JPEG",
            5 => "GIF",
            10 => "ZIP",
            _ => "?",
        };
    }
    if h.has_rice || h.compression == 1 {
        "Rice"
    } else if h.compression == 2 {
        "lossy"
    } else {
        "none"
    }
}

/// The first file of a ZIP archive (stored or deflated), with its name.
pub fn unzip_first(z: &[u8]) -> Option<(Vec<u8>, String)> {
    if z.len() < 30 || &z[..4] != b"PK\x03\x04" {
        return None;
    }
    let le16 = |i: usize| z[i] as usize | (z[i + 1] as usize) << 8;
    let le32 = |i: usize| le16(i) | le16(i + 2) << 16;
    let (method, csize, nlen, elen) = (le16(8), le32(18), le16(26), le16(28));
    let start = 30 + nlen + elen;
    if start > z.len() {
        return None;
    }
    let name = String::from_utf8_lossy(&z[30..30 + nlen]).into_owned();
    let avail = z.len() - start;
    let n = if csize > 0 && csize <= avail {
        csize
    } else {
        avail
    };
    let body = &z[start..start + n];
    match method {
        0 => Some((body.to_vec(), name)),
        8 => miniz_oxide::inflate::decompress_to_vec_with_limit(body, 16 << 20)
            .ok()
            .map(|v| (v, name)),
        _ => None,
    }
}

/// GK-2A channel names (the index is the channel number of the file names and of the APIDs).
pub const GK2A_CHANNELS: [&str; 16] = [
    "VI004", "VI005", "VI006", "VI008", "NR013", "NR016", "SW038", "WV063", "WV069", "WV073",
    "IR087", "IR096", "IR105", "IR112", "IR123", "IR133",
];

/// The channel of a GK-2A picture file name ("IMG_FD_..._IR105_..."), if any.
pub fn gk2a_channel_index(a: &str) -> Option<usize> {
    if !a.starts_with("IMG_") {
        return None;
    }
    GK2A_CHANNELS.iter().position(|c| a.contains(c))
}

/// A KMA key file: either text lines `index: 16 hex digits` (index in hex, `:`, `=`, space or tab
/// between), or the binary layout (2-byte count, then per key a 2-byte index and 8 key bytes).
pub fn parse_key_file(d: &[u8]) -> Vec<(u16, [u8; 8])> {
    let mut out = Vec::new();
    let is_text = !d.is_empty()
        && d.iter()
            .all(|&c| (32..=126).contains(&c) || c == b'\n' || c == b'\r' || c == b'\t');
    if is_text {
        let t = String::from_utf8_lossy(d);
        for line in t.lines() {
            let Some(c) = line.find([':', '=', ' ', '\t']) else {
                continue;
            };
            let num = line[..c].trim();
            let hex: String = line[c + 1..]
                .chars()
                .filter(|ch| ch.is_ascii_hexdigit())
                .collect();
            if hex.len() != 16 || num.is_empty() {
                continue;
            }
            let Ok(idx) = u32::from_str_radix(num, 16) else {
                continue;
            };
            if idx == 0 || idx > 0xFFFF {
                continue;
            }
            let mut k = [0u8; 8];
            for (b, kb) in k.iter_mut().enumerate() {
                *kb = u8::from_str_radix(&hex[b * 2..b * 2 + 2], 16).unwrap_or(0);
            }
            out.push((idx as u16, k));
        }
        return out;
    }
    if d.len() < 2 {
        return out;
    }
    let cnt = be16(d) as usize;
    if d.len() < 2 + cnt * 10 {
        return out;
    }
    for i in 0..cnt {
        let e = &d[2 + i * 10..12 + i * 10];
        let mut k = [0u8; 8];
        k.copy_from_slice(&e[2..10]);
        out.push((be16(e) as u16, k));
    }
    out
}

/// A product: a picture being put together, or a text / data file.
#[derive(Clone, Debug)]
pub struct Product {
    pub id: u64,
    pub kind: Kind,
    pub vcid: usize,
    pub apid: u16,
    pub hdr: Headers,
    pub name: String,
    /// Grey picture (8 bit), `w` x `h`; rows not received stay 0.
    pub w: usize,
    pub h: usize,
    pub pix: Vec<u8>,
    pub row_done: Vec<bool>,
    pub rows_done: usize,
    pub segs_done: i32,
    pub segs_total: i32,
    /// Other products: the data field; `text` the text to show (ZIP unpacked).
    pub data: Vec<u8>,
    pub text: String,
    pub inner_name: String,
    pub complete: bool,
    pub errors: bool,
    pub bytes: u64,
    /// GK-2A: the key number, segments waiting for their key, and a note ("encrypted, key not loaded").
    pub key_no: i32,
    pub segs_locked: i32,
    pub note: String,
    /// Segment numbers that arrived (a repeated one starts the next picture).
    pub segs_seen: Vec<i32>,
    /// Changed since last shown.
    pub dirty: bool,
}

#[derive(Default)]
struct FileState {
    active: bool,
    file: Vec<u8>,
    h: Headers,
    headers_done: bool,
    rice: bool,
    raw_image: bool,
    errors: bool,
    raw_stop: bool,
    last_seq: u16,
    line: i32,
    rows_written: usize,
    prod: Option<u64>,
}

/// A GK-2A picture segment waiting for its key.
struct Job {
    prod: u64,
    h: Headers,
    data: Vec<u8>,
}

/// At most this many encrypted segments wait for a key (as in the C++).
const MAX_WAITING: usize = 96;

/// A whole file of the raw mode (FY-4): the file, its virtual channel and APID, whether data were lost.
pub struct RawFile {
    pub file: Vec<u8>,
    pub vcid: usize,
    pub apid: u16,
    pub errors: bool,
}

/// Corrected VCDUs in, products out.
pub struct Assembler {
    zone: usize,
    dialect: Dialect,
    /// Whole files only (FY-4: their headers are read by the caller), no products here.
    raw: bool,
    check_crc: bool,
    demux: Vec<PacketDemux>,
    files: HashMap<(usize, u16), FileState>,
    images: HashMap<(usize, String), u64>,
    products: VecDeque<Product>,
    next_id: u64,
    keys: HashMap<u16, [u8; 8]>,
    waiting: Vec<Job>,
    /// Products finished since the caller last took them (ids).
    pub finished: Vec<u64>,
    /// Raw mode: files finished since the caller last took them.
    pub raw_files: Vec<RawFile>,
    pub vcdus: u64,
    pub fill_vcdus: u64,
    pub vcdu_gaps: u64,
    pub packets: u64,
    pub crc_errors: u64,
    pub files_done: u64,
    pub file_errors: u64,
    pub scid: Option<u32>,
    pub per_vcid: [u64; 64],
}

impl Default for Assembler {
    fn default() -> Self {
        Self::new(ZONE_BYTES, Dialect::Goes)
    }
}

impl Assembler {
    pub fn new(zone: usize, dialect: Dialect) -> Self {
        Assembler {
            zone: zone.clamp(16, 4096),
            dialect,
            raw: false,
            check_crc: true,
            demux: vec![PacketDemux::default(); 64],
            files: HashMap::new(),
            images: HashMap::new(),
            products: VecDeque::new(),
            next_id: 1,
            keys: HashMap::new(),
            waiting: Vec::new(),
            finished: Vec::new(),
            raw_files: Vec::new(),
            vcdus: 0,
            fill_vcdus: 0,
            vcdu_gaps: 0,
            packets: 0,
            crc_errors: 0,
            files_done: 0,
            file_errors: 0,
            scid: None,
            per_vcid: [0; 64],
        }
    }

    /// Whole files out (`raw_files`) instead of products; `check_crc` false: the packets carry no CRC.
    pub fn set_raw(&mut self, raw: bool, check_crc: bool) {
        self.raw = raw;
        self.check_crc = check_crc;
    }

    pub fn zone(&self) -> usize {
        self.zone
    }

    /// Everything partial is dropped; the products stay.
    pub fn reset(&mut self) {
        for d in &mut self.demux {
            d.reset();
        }
        self.files.clear();
        self.images.clear();
    }

    /// Products, counters and waiting segments go; the keys stay.
    pub fn clear(&mut self) {
        let mut n = Assembler::new(self.zone, self.dialect);
        n.raw = self.raw;
        n.check_crc = self.check_crc;
        n.next_id = self.next_id;
        n.keys = std::mem::take(&mut self.keys);
        *self = n;
    }

    pub fn keys_loaded(&self) -> usize {
        self.keys.len()
    }

    pub fn segments_waiting(&self) -> usize {
        self.waiting.len()
    }

    /// GK-2A: the keys (index, DES key). Segments that waited for one of them are decoded now.
    pub fn set_keys(&mut self, keys: &[(u16, [u8; 8])]) {
        self.keys = keys.iter().copied().collect();
        let waiting = std::mem::take(&mut self.waiting);
        for mut j in waiting {
            let Some(k) = self.keys.get(&(j.h.key_no as u16)).copied() else {
                self.waiting.push(j);
                continue;
            };
            Des::new(&k).ecb(&mut j.data, true);
            if let Some(p) = self.product_mut(Some(j.prod)) {
                p.segs_locked = (p.segs_locked - 1).max(0);
                if p.segs_locked == 0 {
                    p.note.clear();
                }
                p.dirty = true;
            }
            self.picture_segment(j.prod, &j.h, &j.data);
        }
    }

    pub fn products(&self) -> impl Iterator<Item = &Product> {
        self.products.iter()
    }
    pub fn products_mut(&mut self) -> impl Iterator<Item = &mut Product> {
        self.products.iter_mut()
    }
    pub fn product(&self, id: u64) -> Option<&Product> {
        self.products.iter().find(|p| p.id == id)
    }
    fn product_mut(&mut self, id: Option<u64>) -> Option<&mut Product> {
        let id = id?;
        self.products.iter_mut().find(|p| p.id == id)
    }

    /// One corrected VCDU (6-byte header, M_PDU header, packet zone).
    pub fn push(&mut self, v: &[u8]) {
        if v.len() < 8 + self.zone {
            return;
        }
        self.vcdus += 1;
        let scid = ((v[0] & 0x3F) as u32) << 2 | (v[1] >> 6) as u32;
        let vcid = (v[1] & 0x3F) as usize;
        self.per_vcid[vcid] += 1;
        if vcid == FILL_VCID {
            self.fill_vcdus += 1;
            return;
        }
        self.scid = Some(scid);
        let counter = (v[2] as u32) << 16 | (v[3] as u32) << 8 | v[4] as u32;
        let fhp = ((v[6] & 7) as usize) << 8 | v[7] as usize;
        let mut pk = Vec::new();
        let dropped = self.demux[vcid].dropped;
        self.demux[vcid].push(counter, 1 << 24, fhp, &v[8..8 + self.zone], &mut pk);
        self.vcdu_gaps += self.demux[vcid].dropped - dropped;
        for p in pk {
            self.packet(vcid, p);
        }
    }

    fn add_product(&mut self, f: &FileState, vcid: usize, apid: u16) -> u64 {
        let h = &f.h;
        let kind = classify(h);
        let id = self.next_id;
        self.next_id += 1;
        let mut p = Product {
            id,
            kind,
            vcid,
            apid,
            hdr: h.clone(),
            name: if h.annotation.is_empty() {
                format!("{} {id}", kind.name())
            } else {
                h.annotation.clone()
            },
            w: 0,
            h: 0,
            pix: Vec::new(),
            row_done: Vec::new(),
            rows_done: 0,
            segs_done: 0,
            segs_total: 0,
            data: Vec::new(),
            text: String::new(),
            inner_name: String::new(),
            complete: false,
            errors: false,
            bytes: 0,
            key_no: h.key_no,
            segs_locked: 0,
            note: String::new(),
            segs_seen: Vec::new(),
            dirty: true,
        };
        let (w, hh, segs) = if self.dialect == Dialect::Gk2a && h.has_image {
            let segs = h.max_seg.max(1);
            (h.columns, h.lines.saturating_mul(segs), segs)
        } else if h.has_image && (f.rice || f.raw_image) {
            let w = if h.has_seg && h.max_col > 0 {
                h.max_col
            } else {
                h.columns
            };
            let hh = if h.has_seg && h.max_row > 0 {
                h.max_row
            } else {
                h.lines
            };
            (w, hh, if h.has_seg { h.max_seg.max(1) } else { 1 })
        } else {
            (0, 0, 0)
        };
        if w > 0 && hh > 0 && (w as usize) * (hh as usize) <= MAX_PIXELS {
            p.w = w as usize;
            p.h = hh as usize;
            p.pix = vec![0; p.w * p.h];
            p.row_done = vec![false; p.h];
        }
        p.segs_total = segs;
        self.products.push_front(p);
        self.products.truncate(MAX_PRODUCTS);
        // the oldest pictures go first when the pictures together get too big
        let mut total: usize = 0;
        let mut cut = self.products.len();
        for (i, q) in self.products.iter().enumerate() {
            total += q.pix.len();
            if total > PIXEL_BUDGET && i > 0 {
                cut = i;
                break;
            }
        }
        self.products.truncate(cut);
        let live: std::collections::HashSet<u64> = self.products.iter().map(|p| p.id).collect();
        self.waiting.retain(|j| live.contains(&j.prod));
        id
    }

    fn product_for(&mut self, f: &FileState, vcid: usize, apid: u16) -> u64 {
        let h = &f.h;
        if h.has_image && h.has_seg && h.max_seg > 1 {
            let name = if self.dialect == Dialect::Gk2a {
                // the file name without its segment number names the picture
                match h.annotation.rfind('_') {
                    Some(u) => h.annotation[..u].to_string(),
                    None => h.annotation.clone(),
                }
            } else {
                h.image_id.to_string()
            };
            let key = (vcid, name);
            let seg = h.seg_seq;
            if let Some(&id) = self.images.get(&key) {
                if let Some(p) = self.product_mut(Some(id)) {
                    // a segment that is already in: the next picture of the series (the C++ kept adding
                    // repeated encrypted segments to the old picture)
                    if !p.complete && p.segs_total == h.max_seg && !p.segs_seen.contains(&seg) {
                        p.segs_seen.push(seg);
                        return id;
                    }
                }
            }
            let id = self.add_product(f, vcid, apid);
            if let Some(p) = self.product_mut(Some(id)) {
                p.segs_seen.push(seg);
            }
            self.images.insert(key, id);
            if self.images.len() > 256 {
                let live: std::collections::HashSet<u64> =
                    self.products.iter().map(|p| p.id).collect();
                self.images.retain(|_, id| live.contains(id));
            }
            return id;
        }
        self.add_product(f, vcid, apid)
    }

    fn write_row(&mut self, f: &FileState, row: i32, s: &[u16]) {
        let (y, x0) = if f.h.has_seg {
            (f.h.start_line + row, f.h.start_col)
        } else {
            (row, 0)
        };
        let shift = (f.h.bpp - 8).max(0) as u32;
        let Some(p) = self.product_mut(f.prod) else {
            return;
        };
        if y < 0 || y as usize >= p.h || x0 < 0 {
            return;
        }
        let (y, x0) = (y as usize, x0 as usize);
        for (i, &v) in s.iter().enumerate() {
            if x0 + i >= p.w {
                break;
            }
            p.pix[y * p.w + x0 + i] = (v >> shift).min(255) as u8;
        }
        if !p.row_done[y] {
            p.row_done[y] = true;
            p.rows_done += 1;
        }
        p.dirty = true;
    }

    fn rice_line(&mut self, f: &mut FileState, d: &[u8]) {
        let h = &f.h;
        let block = if h.rice_ppb > 0 {
            h.rice_ppb as usize
        } else {
            16
        };
        let cols = h.columns.max(0) as usize;
        let rp = RiceParams {
            bits_per_sample: h.bpp.clamp(1, 16) as u32,
            block_size: block,
            rsi_blocks: cols.div_ceil(block).max(1),
            preprocess: !h.has_rice || h.rice_flags & ccsds::SZ_NN != 0,
        };
        let lines = if h.has_rice { h.rice_lines.max(1) } else { 1 } as usize;
        let per = rp.rsi_blocks * rp.block_size;
        if per * lines > 1 << 20 {
            f.errors = true;
            return;
        }
        let s = ccsds::rice_decode(d, &rp, per * lines);
        for l in 0..lines {
            if s.len() < per * (l + 1) {
                f.errors = true;
                break;
            }
            let row = &s[per * l..per * l + cols.min(per)];
            self.write_row(f, f.line + l as i32, row);
        }
        f.line += lines as i32;
    }

    fn raw_rows(&mut self, f: &mut FileState) {
        let h = &f.h;
        let bps = (h.bpp / 8).max(1) as usize;
        let cols = h.columns.max(0) as usize;
        let row_bytes = cols * bps;
        let hl = h.header_length as usize;
        if row_bytes == 0 || f.file.len() < hl {
            return;
        }
        let avail = (f.file.len() - hl) / row_bytes;
        let mut s = vec![0u16; cols];
        while f.rows_written < avail && (f.rows_written as i32) < h.lines {
            let r = &f.file[hl + f.rows_written * row_bytes..hl + (f.rows_written + 1) * row_bytes];
            for (i, v) in s.iter_mut().enumerate() {
                *v = if bps == 2 {
                    be16(&r[2 * i..]) as u16
                } else {
                    r[i] as u16
                };
            }
            let row = f.rows_written as i32;
            self.write_row(f, row, &s);
            f.rows_written += 1;
        }
    }

    /// A GK-2A picture segment (decrypted): JPEG 2000 (or raw 8 / 16 bit) into its picture.
    fn picture_segment(&mut self, id: u64, h: &Headers, data: &[u8]) {
        let im = if crate::j2k::find_codestream(data).is_some() {
            crate::j2k::decode(data)
        } else if h.compression == 0 && (h.bpp == 8 || h.bpp == 16) && h.columns > 0 && h.lines > 0
        {
            let bps = h.bpp as usize / 8;
            let (w, hh) = (h.columns as usize, h.lines as usize);
            let n = w * hh;
            let pix = (0..n)
                .map(|i| match data.get(i * bps..(i + 1) * bps) {
                    Some(b) if bps == 2 => be16(b) as u16,
                    Some(b) => b[0] as u16,
                    None => 0,
                })
                .collect();
            Some(crate::j2k::Picture {
                width: w,
                height: hh,
                precision: h.bpp as u32,
                pix,
            })
        } else {
            None
        };
        let Some(p) = self.product_mut(Some(id)) else {
            return;
        };
        p.segs_done += 1;
        p.dirty = true;
        match im {
            None => {
                p.errors = true;
                p.note = "picture segment not decoded".into();
            }
            Some(im) => {
                let prec = if (8..=16).contains(&h.bpp) && h.bpp as u32 <= im.precision {
                    h.bpp as u32
                } else {
                    im.precision
                };
                let shift = prec.saturating_sub(8);
                let y0 = if h.seg_seq >= 1 {
                    (h.seg_seq - 1) as i64 * h.lines.max(1) as i64
                } else {
                    h.start_line as i64
                };
                for y in 0..im.height {
                    let py = y0 + y as i64;
                    if py < 0 || py as usize >= p.h {
                        continue;
                    }
                    let py = py as usize;
                    for x in 0..im.width.min(p.w) {
                        p.pix[py * p.w + x] = (im.pix[y * im.width + x] >> shift).min(255) as u8;
                    }
                    if !p.row_done[py] {
                        p.row_done[py] = true;
                        p.rows_done += 1;
                    }
                }
            }
        }
        if p.segs_done >= p.segs_total {
            p.complete = true;
            self.finished.push(id);
        }
    }

    /// GK-2A: decrypt the data field with the key of header 7 when it is loaded; pictures are decoded,
    /// encrypted pictures without their key wait, other files are kept.
    fn finish_gk2a(&mut self, f: &FileState, data: Vec<u8>) {
        let h = &f.h;
        let mut data = data;
        let mut locked = false;
        if h.key_no != 0 {
            match self.keys.get(&(h.key_no as u16)) {
                Some(k) => Des::new(k).ecb(&mut data, true),
                None => locked = true,
            }
        }
        let Some(id) = f.prod else {
            return;
        };
        let (errors, size) = (f.errors, f.file.len());
        let Some(p) = self.product_mut(Some(id)) else {
            return;
        };
        p.bytes += size as u64;
        p.errors |= errors;
        p.key_no = h.key_no;
        p.dirty = true;
        if locked {
            p.note = format!("encrypted (KMA key {}), key not loaded", h.key_no);
        }
        if h.has_image {
            if locked {
                p.segs_locked += 1;
                if self.waiting.len() < MAX_WAITING {
                    self.waiting.push(Job {
                        prod: id,
                        h: h.clone(),
                        data,
                    });
                }
            } else {
                self.picture_segment(id, h, &data);
            }
        } else {
            if !locked {
                if matches!(p.kind, Kind::Admin | Kind::Text | Kind::Emwin) {
                    p.text = String::from_utf8_lossy(&data)
                        .trim_end_matches('\0')
                        .to_string();
                }
                p.data = data;
            }
            p.complete = true;
            self.finished.push(id);
        }
    }

    fn finish(&mut self, f: &mut FileState, truncated: bool) {
        f.active = false;
        if truncated {
            f.errors = true;
        }
        self.files_done += 1;
        if f.errors {
            self.file_errors += 1;
        }
        if !f.headers_done {
            return;
        }
        let hl = f.h.header_length as usize;
        let (rice, raw) = (f.rice, f.raw_image);
        let len = f
            .file
            .len()
            .saturating_sub(hl)
            .min(f.h.data_bits.div_ceil(8).min(usize::MAX as u64) as usize);
        let data = if f.file.len() >= hl {
            f.file[hl..hl + len].to_vec()
        } else {
            Vec::new()
        };
        if self.dialect == Dialect::Gk2a {
            self.finish_gk2a(f, data);
            return;
        }
        let (errors, size) = (f.errors, f.file.len());
        let Some(p) = self.product_mut(f.prod) else {
            return;
        };
        p.bytes += size as u64;
        p.errors |= errors;
        p.dirty = true;
        if rice || raw {
            p.segs_done += 1;
            if p.segs_done >= p.segs_total {
                p.complete = true;
            }
        } else {
            let zip = (p.hdr.has_noaa && p.hdr.noaa_compression == 10) || data.starts_with(b"PK");
            if zip {
                if let Some((inner, nm)) = unzip_first(&data) {
                    p.inner_name = nm;
                    p.text = String::from_utf8_lossy(&inner).into_owned();
                }
            } else if matches!(p.kind, Kind::Emwin | Kind::Admin | Kind::Text | Kind::Dcs) {
                p.text = String::from_utf8_lossy(&data)
                    .trim_end_matches('\0')
                    .to_string();
            }
            p.data = data;
            p.complete = true;
        }
        let id = p.id;
        self.finished.push(id);
    }

    fn packet(&mut self, vcid: usize, p: Packet) {
        self.packets += 1;
        let apid = p.apid;
        if apid == IDLE_APID || p.data.len() < 2 {
            return;
        }
        let ulen = p.data.len() - 2;
        let u = &p.data[..ulen];
        let crc_ok = !self.check_crc || ccsds::crc16(u) as u32 == be16(&p.data[ulen..]);
        if !crc_ok {
            self.crc_errors += 1;
        }
        let mut f = self.files.remove(&(vcid, apid)).unwrap_or_default();
        let flags = p.seq_flag;
        if flags == 1 || flags == 3 {
            if f.active {
                if self.raw {
                    self.finish_raw(&mut f, vcid, apid, true);
                } else {
                    self.finish(&mut f, true);
                }
            }
            f = FileState::default();
            if !crc_ok || ulen < TP_HEADER {
                self.files.insert((vcid, apid), f);
                return;
            }
            f.active = true;
            f.last_seq = p.seq;
            f.file = u[TP_HEADER..].to_vec();
        } else {
            if !f.active {
                self.files.insert((vcid, apid), f);
                return;
            }
            let lost = p.seq.wrapping_sub(f.last_seq).wrapping_sub(1) & 0x3FFF;
            if lost != 0 {
                f.errors = true;
                f.raw_stop = true;
                if f.rice {
                    f.line += lost as i32 * f.h.rice_lines.max(1);
                }
            }
            f.last_seq = p.seq;
            if !crc_ok {
                f.errors = true;
                f.raw_stop = true;
                if f.rice {
                    f.line += f.h.rice_lines.max(1);
                }
            } else if f.file.len() + ulen > MAX_FILE {
                f.errors = true;
                f.raw_stop = true;
            } else {
                f.file.extend_from_slice(u);
                if f.headers_done && f.rice {
                    self.rice_line(&mut f, u);
                }
            }
        }
        if self.raw {
            if f.active && (flags == 2 || flags == 3) {
                self.finish_raw(&mut f, vcid, apid, false);
            }
            self.files.insert((vcid, apid), f);
            return;
        }
        if !f.headers_done && f.file.len() >= 16 {
            let hl = be32(&f.file[4..]) as usize;
            if f.file[0] != 0 || !(16..=1 << 20).contains(&hl) {
                f.active = false;
            } else if f.file.len() >= hl {
                match parse_headers(&f.file, self.dialect) {
                    None => f.active = false,
                    Some(h) => {
                        f.headers_done = true;
                        let gk = self.dialect == Dialect::Gk2a;
                        let nc = if h.has_noaa {
                            h.noaa_compression
                        } else if h.has_rice || h.compression == 1 {
                            1
                        } else {
                            0
                        };
                        f.rice = h.has_image && nc == 1 && !gk;
                        f.raw_image = h.has_image
                            && nc == 0
                            && h.compression == 0
                            && (h.bpp == 8 || h.bpp == 16)
                            && !gk;
                        f.h = h;
                        f.line = 0;
                        f.rows_written = 0;
                        f.prod = Some(self.product_for(&f, vcid, apid));
                        if f.rice && f.file.len() > hl {
                            let rest = f.file[hl..].to_vec();
                            self.rice_line(&mut f, &rest);
                        }
                    }
                }
            }
        }
        if f.headers_done && f.raw_image && !f.raw_stop {
            self.raw_rows(&mut f);
        }
        if f.active && (flags == 2 || flags == 3) {
            self.finish(&mut f, false);
        }
        self.files.insert((vcid, apid), f);
        if self.files.len() > 256 {
            self.files.retain(|_, s| s.active);
        }
    }

    fn finish_raw(&mut self, f: &mut FileState, vcid: usize, apid: u16, truncated: bool) {
        f.active = false;
        self.files_done += 1;
        let errors = f.errors || truncated;
        if errors {
            self.file_errors += 1;
        }
        if self.raw_files.len() < 64 {
            self.raw_files.push(RawFile {
                file: std::mem::take(&mut f.file),
                vcid,
                apid,
                errors,
            });
        }
    }
}

/// A file split into packets: the transport header and LRIT headers, then the data chunks.
pub struct FileOut {
    pub apid: u16,
    pub chunks: Vec<Vec<u8>>,
}

/// Builds the packet stream of the virtual channels into VCDUs (the test signal).
pub struct Mux {
    scid: u32,
    zone: usize,
    q: Vec<Vec<u8>>,
    starts: Vec<Vec<usize>>,
    counter: Vec<u32>,
    seq: HashMap<u16, u16>,
    order: VecDeque<usize>,
    fill_counter: u32,
}

impl Mux {
    pub fn new(scid: u32, zone: usize) -> Self {
        Mux {
            scid,
            zone: zone.clamp(16, 4096),
            q: vec![Vec::new(); 64],
            starts: vec![Vec::new(); 64],
            counter: vec![0; 64],
            seq: HashMap::new(),
            order: VecDeque::new(),
            fill_counter: 0,
        }
    }
    pub fn add_file(&mut self, vcid: usize, f: &FileOut) {
        let vc = vcid & 63;
        let n = f.chunks.len();
        for (i, u) in f.chunks.iter().enumerate() {
            let flags = if n == 1 {
                3
            } else if i == 0 {
                1
            } else if i + 1 == n {
                2
            } else {
                0
            };
            let sq = self.seq.entry(f.apid & 2047).or_insert(0);
            let q = &mut self.q[vc];
            self.starts[vc].push(q.len());
            q.push((f.apid >> 8 & 7) as u8);
            q.push(f.apid as u8);
            q.push((flags << 6 | (*sq >> 8 & 0x3F)) as u8);
            q.push(*sq as u8);
            *sq = (*sq + 1) & 0x3FFF;
            put16(q, (u.len() + 2 - 1) as u32);
            q.extend_from_slice(u);
            put16(q, ccsds::crc16(u) as u32);
        }
        let zone = self.zone;
        let q = &mut self.q[vc];
        let mut rem = (zone - q.len() % zone) % zone;
        if rem != 0 {
            if rem < 7 {
                rem += zone;
            }
            self.starts[vc].push(q.len());
            q.push((IDLE_APID >> 8 & 7) as u8);
            q.push(IDLE_APID as u8);
            q.push(0xC0);
            q.push(0);
            put16(q, (rem - 7) as u32);
            q.resize(q.len() + rem - 6, 0x55);
        }
        if !self.order.contains(&vc) {
            self.order.push_back(vc);
        }
    }
    fn header(&self, vcid: usize, counter: u32, fhp: usize) -> Vec<u8> {
        let mut d = vec![0u8; 8 + self.zone];
        d[0] = 0x40 | (self.scid >> 2 & 0x3F) as u8;
        d[1] = ((self.scid & 3) << 6) as u8 | (vcid & 63) as u8;
        d[2] = (counter >> 16) as u8;
        d[3] = (counter >> 8) as u8;
        d[4] = counter as u8;
        d[6] = (fhp >> 8 & 7) as u8;
        d[7] = fhp as u8;
        d
    }
    /// The next VCDU with data, None when nothing waits.
    pub fn next(&mut self) -> Option<Vec<u8>> {
        let zone = self.zone;
        while self.order.front().is_some_and(|&v| self.q[v].is_empty()) {
            self.order.pop_front();
        }
        let id = *self.order.front()?;
        let fhp = self.starts[id]
            .iter()
            .copied()
            .find(|&s| s < zone)
            .unwrap_or(0x7FF);
        let mut d = self.header(id, self.counter[id], fhp);
        self.counter[id] = (self.counter[id] + 1) & 0xFF_FFFF;
        d[8..8 + zone].copy_from_slice(&self.q[id][..zone]);
        self.q[id].drain(..zone);
        self.starts[id] = self.starts[id]
            .iter()
            .filter(|&&s| s >= zone)
            .map(|s| s - zone)
            .collect();
        if self.q[id].is_empty() {
            self.order.pop_front();
        }
        Some(d)
    }
    pub fn fill(&mut self) -> Vec<u8> {
        let d = self.header(FILL_VCID, self.fill_counter, 0x7FF);
        self.fill_counter = (self.fill_counter + 1) & 0xFF_FFFF;
        d
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn headers_round_trip() {
        let h = Headers {
            file_type: 0,
            has_image: true,
            bpp: 8,
            columns: 100,
            lines: 32,
            compression: 1,
            has_nav: true,
            projection: "GEOS(-75.0)".into(),
            cfac: 5,
            lfac: 6,
            coff: 7,
            loff: -8,
            annotation: "OR_ABI-L2-CMIPF-M6C13".into(),
            has_time: true,
            days: 25121,
            ms_of_day: 43200000,
            has_seg: true,
            image_id: 4711,
            seg_seq: 2,
            start_line: 32,
            max_seg: 2,
            max_col: 100,
            max_row: 64,
            has_noaa: true,
            product_id: 16,
            sub_id: 1,
            parameter: 13,
            noaa_compression: 1,
            has_rice: true,
            rice_flags: 49,
            rice_ppb: 16,
            rice_lines: 1,
            data_bits: 800,
            ..Default::default()
        };
        let b = build_headers(&h, Dialect::Goes);
        let mut p = parse_headers(&b, Dialect::Goes).unwrap();
        assert_eq!(p.header_length as usize, b.len());
        p.header_length = 0;
        assert_eq!(p, h);
        assert_eq!(classify(&h), Kind::FullDisk);
        assert!(parse_headers(&b[..20], Dialect::Goes).is_none());
        assert!(parse_headers(&[], Dialect::Goes).is_none());
    }

    #[test]
    fn zip_stored_and_deflated() {
        let body = b"hello hello hello hello";
        let mut z = b"PK\x03\x04".to_vec();
        z.extend_from_slice(&[20, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
        z.extend_from_slice(&(body.len() as u32).to_le_bytes());
        z.extend_from_slice(&(body.len() as u32).to_le_bytes());
        z.extend_from_slice(&[1, 0, 0, 0, b'a']);
        z.extend_from_slice(body);
        assert_eq!(unzip_first(&z).unwrap(), (body.to_vec(), "a".to_string()));
        let c = miniz_oxide::deflate::compress_to_vec(body, 6);
        let mut d = z[..30].to_vec();
        d[8] = 8;
        d[18..22].copy_from_slice(&(c.len() as u32).to_le_bytes());
        d.push(b'a');
        d.extend_from_slice(&c);
        assert_eq!(unzip_first(&d).unwrap().0, body.to_vec());
        assert!(unzip_first(b"PK\x03\x04garbage").is_none());
    }
}
