// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GOES-R HRIT above the frame layer (port of core/src/goes/goes_proto.cpp, the GOES dialect).
//!
//! VCDU (892 bytes): 6-byte primary header, 2-byte M_PDU header (11-bit first header pointer), 884
//! bytes of packet zone; virtual channel 63 is fill. CP_PDUs (space packets, APID 2047 idle) carry user
//! data ending in a CRC-16. A file is the user data of the packets of one APID from a "first" to a
//! "last" segment flag: a 10-byte transport header, then the LRIT / HRIT file (primary header type 0,
//! secondary headers 1 .. 131, data field). Rice images send one scan line a packet after the header
//! packet; the segments of a full disk or mesoscale image (header 128) are put together here.

use crate::ccsds::{self, Packet, PacketDemux, RiceParams};
use std::collections::{HashMap, VecDeque};

pub const VCDU_BYTES: usize = 892;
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
}

/// None when the primary header is missing or the records do not fit.
pub fn parse_headers(p: &[u8]) -> Option<Headers> {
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
pub fn build_headers(h: &Headers) -> Vec<u8> {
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
    if h.has_seg {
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
pub fn make_file(h: &Headers, data: &[u8]) -> Vec<u8> {
    let mut f = build_headers(h);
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

/// Corrected VCDUs in, products out.
pub struct Assembler {
    demux: Vec<PacketDemux>,
    files: HashMap<(usize, u16), FileState>,
    images: HashMap<(usize, i32), u64>,
    products: VecDeque<Product>,
    next_id: u64,
    /// Products finished since the caller last took them (ids).
    pub finished: Vec<u64>,
    pub vcdus: u64,
    pub fill_vcdus: u64,
    pub packets: u64,
    pub crc_errors: u64,
    pub files_done: u64,
    pub file_errors: u64,
    pub scid: Option<u32>,
}

impl Default for Assembler {
    fn default() -> Self {
        Self::new()
    }
}

impl Assembler {
    pub fn new() -> Self {
        Assembler {
            demux: vec![PacketDemux::default(); 64],
            files: HashMap::new(),
            images: HashMap::new(),
            products: VecDeque::new(),
            next_id: 1,
            finished: Vec::new(),
            vcdus: 0,
            fill_vcdus: 0,
            packets: 0,
            crc_errors: 0,
            files_done: 0,
            file_errors: 0,
            scid: None,
        }
    }

    /// Everything partial is dropped; the products stay.
    pub fn reset(&mut self) {
        for d in &mut self.demux {
            d.reset();
        }
        self.files.clear();
        self.images.clear();
    }

    pub fn clear(&mut self) {
        let next = self.next_id;
        *self = Assembler::new();
        self.next_id = next;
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

    pub fn push(&mut self, v: &[u8]) {
        if v.len() < 8 + ZONE_BYTES {
            return;
        }
        self.vcdus += 1;
        let scid = ((v[0] & 0x3F) as u32) << 2 | (v[1] >> 6) as u32;
        let vcid = (v[1] & 0x3F) as usize;
        if vcid == FILL_VCID {
            self.fill_vcdus += 1;
            return;
        }
        self.scid = Some(scid);
        let counter = (v[2] as u32) << 16 | (v[3] as u32) << 8 | v[4] as u32;
        let fhp = ((v[6] & 7) as usize) << 8 | v[7] as usize;
        let mut pk = Vec::new();
        self.demux[vcid].push(counter, 1 << 24, fhp, &v[8..8 + ZONE_BYTES], &mut pk);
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
            dirty: true,
        };
        if h.has_image && (f.rice || f.raw_image) {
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
            if w > 0 && hh > 0 && (w as usize) * (hh as usize) <= MAX_PIXELS {
                p.w = w as usize;
                p.h = hh as usize;
                p.pix = vec![0; p.w * p.h];
                p.row_done = vec![false; p.h];
            }
            p.segs_total = if h.has_seg { h.max_seg.max(1) } else { 1 };
        }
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
        id
    }

    fn product_for(&mut self, f: &FileState, vcid: usize, apid: u16) -> u64 {
        let h = &f.h;
        if h.has_image && h.has_seg && h.max_seg > 1 {
            let key = (vcid, h.image_id);
            if let Some(&id) = self.images.get(&key) {
                if let Some(p) = self.product(id) {
                    if !p.complete && p.segs_total == h.max_seg {
                        return id;
                    }
                }
            }
            let id = self.add_product(f, vcid, apid);
            self.images.insert(key, id);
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
        let crc_ok = ccsds::crc16(u) as u32 == be16(&p.data[ulen..]);
        if !crc_ok {
            self.crc_errors += 1;
        }
        let mut f = self.files.remove(&(vcid, apid)).unwrap_or_default();
        let flags = p.seq_flag;
        if flags == 1 || flags == 3 {
            if f.active {
                self.finish(&mut f, true);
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
        if !f.headers_done && f.file.len() >= 16 {
            let hl = be32(&f.file[4..]) as usize;
            if f.file[0] != 0 || !(16..=1 << 20).contains(&hl) {
                f.active = false;
            } else if f.file.len() >= hl {
                match parse_headers(&f.file) {
                    None => f.active = false,
                    Some(h) => {
                        f.headers_done = true;
                        let nc = if h.has_noaa {
                            h.noaa_compression
                        } else if h.has_rice || h.compression == 1 {
                            1
                        } else {
                            0
                        };
                        f.rice = h.has_image && nc == 1;
                        f.raw_image = h.has_image
                            && nc == 0
                            && h.compression == 0
                            && (h.bpp == 8 || h.bpp == 16);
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
}

/// A file split into packets: the transport header and LRIT headers, then the data chunks.
pub struct FileOut {
    pub apid: u16,
    pub chunks: Vec<Vec<u8>>,
}

/// Builds the packet stream of the virtual channels into VCDUs (the test signal).
pub struct Mux {
    scid: u32,
    q: Vec<Vec<u8>>,
    starts: Vec<Vec<usize>>,
    counter: Vec<u32>,
    seq: HashMap<u16, u16>,
    order: VecDeque<usize>,
    fill_counter: u32,
}

impl Mux {
    pub fn new(scid: u32) -> Self {
        Mux {
            scid,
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
        let q = &mut self.q[vc];
        let mut rem = (ZONE_BYTES - q.len() % ZONE_BYTES) % ZONE_BYTES;
        if rem != 0 {
            if rem < 7 {
                rem += ZONE_BYTES;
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
        let mut d = vec![0u8; VCDU_BYTES];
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
        while self.order.front().is_some_and(|&v| self.q[v].is_empty()) {
            self.order.pop_front();
        }
        let id = *self.order.front()?;
        let fhp = self.starts[id]
            .iter()
            .copied()
            .find(|&s| s < ZONE_BYTES)
            .unwrap_or(0x7FF);
        let mut d = self.header(id, self.counter[id], fhp);
        self.counter[id] = (self.counter[id] + 1) & 0xFF_FFFF;
        d[8..8 + ZONE_BYTES].copy_from_slice(&self.q[id][..ZONE_BYTES]);
        self.q[id].drain(..ZONE_BYTES);
        self.starts[id] = self.starts[id]
            .iter()
            .filter(|&&s| s >= ZONE_BYTES)
            .map(|s| s - ZONE_BYTES)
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
        let b = build_headers(&h);
        let mut p = parse_headers(&b).unwrap();
        assert_eq!(p.header_length as usize, b.len());
        p.header_length = 0;
        assert_eq!(p, h);
        assert_eq!(classify(&h), Kind::FullDisk);
        assert!(parse_headers(&b[..20]).is_none());
        assert!(parse_headers(&[]).is_none());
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
