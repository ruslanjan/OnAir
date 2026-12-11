// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// GOES dialect (Elektro-L uses it too): VCDU (892 bytes): 6-byte primary header, 2-byte M_PDU header (11-bit first header pointer), 884
// bytes of packet zone; virtual channel 63 is fill. CP_PDUs (space packets, APID 2047 idle) carry user
// data ending in a CRC-16. A file is the user data of the packets of one APID from a "first" to a
// "last" segment flag: a 10-byte transport header, then the LRIT / HRIT file (primary header type 0,
// secondary headers 1 .. 131, data field). Rice images send one scan line a packet after the header
// packet; the segments of a full disk or mesoscale image (header 128) are put together here.

use super::*;

pub(super) fn be16(p: &[u8]) -> u32 {
    (p[0] as u32) << 8 | p[1] as u32
}

pub(super) fn be32(p: &[u8]) -> u32 {
    be16(p) << 16 | be16(&p[2..])
}

pub(super) fn text(p: &[u8]) -> String {
    let s = String::from_utf8_lossy(p).into_owned();
    s.trim_end_matches(['\0', ' ']).to_string()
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

pub(super) fn put16(v: &mut Vec<u8>, x: u32) {
    v.extend_from_slice(&(x as u16).to_be_bytes());
}

pub(super) fn put32(v: &mut Vec<u8>, x: u32) {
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

impl Default for Assembler {
    fn default() -> Self {
        Self::new(ZONE_BYTES, Dialect::Goes)
    }
}
