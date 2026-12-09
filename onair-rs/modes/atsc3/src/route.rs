// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ROUTE (A/331 Annex A): LCT packets over UDP carry delivery objects. This reads the LCT header, reassembles
//! objects, reads the service layer signalling that arrives as a MIME package (USBD, S-TSID, MPD) on TSI 0, and
//! routes the objects of each component of a service. After `core/src/atsc3/atsc3_route.cpp`; the per-session
//! receivers are bounded in number too.
use crate::ip::{
    UdpDatagram, attr, child, children, gunzip, ip_from_string, to_bool, to_int, xml_root,
};
use crate::util::{be32, put32};
use std::collections::BTreeMap;

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct LctPacket {
    pub version: u8,
    pub psi: u8,
    pub tsi: u32,
    pub toi: u32,
    pub code_point: u8,
    pub close_session: bool,
    pub close_object: bool,
    pub start_offset: u32,
    pub transfer_length: Option<u64>,
    pub sct: Option<u64>,
    pub payload: Vec<u8>,
}

/// Parses the UDP payload of a ROUTE source packet.
pub fn parse_route_packet(d: &[u8]) -> Option<LctPacket> {
    let n = d.len();
    if n < 4 {
        return None;
    }
    let mut p = LctPacket {
        version: d[0] >> 4,
        psi: d[0] & 3,
        close_session: (d[1] >> 1) & 1 != 0,
        close_object: d[1] & 1 != 0,
        code_point: d[3],
        ..Default::default()
    };
    let c = ((d[0] >> 2) & 3) as usize;
    let (s, o, h) = (
        ((d[1] >> 7) & 1) as usize,
        ((d[1] >> 5) & 3) as usize,
        ((d[1] >> 4) & 1) as usize,
    );
    let hdr = d[2] as usize * 4;
    if p.psi & 2 == 0 || p.version != 1 || hdr < 4 || hdr > n {
        return None;
    }
    let (cci, tsib, toib) = ((c + 1) * 4, s * 4 + h * 2, o * 4 + h * 2);
    if 4 + cci + tsib + toib > hdr {
        return None;
    }
    let mut pos = 4 + cci;
    let mut rd = |bytes: usize| {
        let mut v = 0u64;
        for i in 0..bytes {
            v = (v << 8) | d[pos + i] as u64;
        }
        pos += bytes;
        v as u32
    };
    p.tsi = rd(tsib);
    p.toi = rd(toib);
    while pos < hdr {
        let het = d[pos];
        if het >= 128 {
            if pos + 4 > hdr {
                return None;
            }
            if het == 194 {
                p.transfer_length = Some(
                    ((d[pos + 1] as u64) << 16) | ((d[pos + 2] as u64) << 8) | d[pos + 3] as u64,
                );
            }
            pos += 4;
        } else {
            if pos + 2 > hdr {
                return None;
            }
            let words = d[pos + 1] as usize;
            if words < 1 || pos + words * 4 > hdr {
                return None;
            }
            if het == 67 && words >= 2 {
                let mut v = 0u64;
                for i in 0..6 {
                    v = (v << 8) | d[pos + 2 + i] as u64;
                }
                p.transfer_length = Some(v);
            } else if het == 2 && words >= 3 {
                let flags = ((d[pos + 2] as u32) << 8) | d[pos + 3] as u32;
                if flags & 0xC000 == 0xC000 {
                    p.sct = Some(((be32(d, pos + 4) as u64) << 32) | be32(d, pos + 8) as u64);
                }
            }
            pos += words * 4;
        }
    }
    if n < hdr + 4 {
        return Some(p);
    }
    p.start_offset = be32(d, hdr);
    p.payload = d[hdr + 4..].to_vec();
    Some(p)
}

/// A ROUTE packet: header with TSI, TOI, optional EXT_TOL and EXT_TIME.
pub fn make_route_packet(p: &LctPacket) -> Vec<u8> {
    let mut ext = Vec::new();
    if let Some(l) = p.transfer_length {
        if l < 1 << 24 {
            ext.extend_from_slice(&[194, (l >> 16) as u8, (l >> 8) as u8, l as u8]);
        } else {
            ext.extend_from_slice(&[67, 2]);
            for i in (0..6).rev() {
                ext.push((l >> (8 * i)) as u8);
            }
        }
    }
    if let Some(s) = p.sct {
        ext.extend_from_slice(&[2, 3, 0xC0, 0]);
        put32(&mut ext, (s >> 32) as u32);
        put32(&mut ext, s as u32);
    }
    let hdr = 16 + ext.len();
    let mut v = vec![
        (1 << 4) | 2,
        (1 << 7) | (1 << 5) | if p.close_session { 2 } else { 0 } | p.close_object as u8,
        (hdr / 4) as u8,
        p.code_point,
    ];
    put32(&mut v, 0);
    put32(&mut v, p.tsi);
    put32(&mut v, p.toi);
    v.extend(ext);
    put32(&mut v, p.start_offset);
    v.extend_from_slice(&p.payload);
    v
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RouteObject {
    pub tsi: u32,
    pub toi: u32,
    pub code_point: u8,
    pub data: Vec<u8>,
    pub sct: Option<u64>,
}

/// Whole ISO BMFF boxes from end to end.
fn whole_boxes(d: &[u8]) -> bool {
    let n = d.len();
    if n < 8 {
        return false;
    }
    let mut pos = 0usize;
    while pos < n {
        if pos + 8 > n {
            return false;
        }
        let mut size = be32(d, pos) as u64;
        if size == 1 {
            if pos + 16 > n {
                return false;
            }
            size = ((be32(d, pos + 8) as u64) << 32) | be32(d, pos + 12) as u64;
        } else if size == 0 {
            return true;
        }
        if size < 8 || pos as u64 + size > n as u64 {
            return false;
        }
        pos += size as usize;
    }
    pos == n
}

#[derive(Default)]
struct Open {
    data: Vec<u8>,
    ranges: Vec<(usize, usize)>,
    length: Option<usize>,
    code_point: u8,
    sct: Option<u64>,
    age: u64,
}

/// Reassembles the objects of one LCT channel. An object completes when all bytes up to its length (EXT_TOL, or
/// the packet with the close object flag) arrived; without either, an object of whole MP4 boxes contiguous from 0
/// completes when a newer object of the same TSI begins.
#[derive(Default)]
pub struct RouteReceiver {
    open: BTreeMap<(u32, u32), Open>,
    counter: u64,
    open_bytes: usize,
}

pub const MAX_OBJECT_BYTES: usize = 64 << 20;
pub const MAX_OPEN_BYTES: usize = 128 << 20;

// ---- MIME

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct MimePart {
    /// lower case names
    pub headers: BTreeMap<String, String>,
    pub body: Vec<u8>,
}

fn find(h: &[u8], n: &[u8], from: usize) -> Option<usize> {
    if from > h.len() || n.is_empty() {
        return None;
    }
    h[from..]
        .windows(n.len())
        .position(|w| w == n)
        .map(|p| p + from)
}

fn parse_headers(block: &[u8], h: &mut BTreeMap<String, String>) {
    let s = String::from_utf8_lossy(block);
    let mut cur = String::new();
    for line in s.split('\n') {
        let line = line.strip_suffix('\r').unwrap_or(line);
        if (line.starts_with(' ') || line.starts_with('\t')) && !cur.is_empty() {
            if let Some(v) = h.get_mut(&cur) {
                v.push(' ');
                v.push_str(line.trim());
            }
        } else if let Some(c) = line.find(':') {
            cur = line[..c].trim().to_ascii_lowercase();
            h.insert(cur.clone(), line[c + 1..].trim().to_string());
        }
    }
}

pub fn make_multipart(parts: &[MimePart], boundary: &str) -> Vec<u8> {
    let mut s =
        format!("Content-Type: multipart/related; boundary=\"{boundary}\"\r\n\r\n").into_bytes();
    for p in parts {
        s.extend_from_slice(format!("--{boundary}\r\n").as_bytes());
        for (k, v) in &p.headers {
            s.extend_from_slice(format!("{k}: {v}\r\n").as_bytes());
        }
        s.extend_from_slice(b"\r\n");
        s.extend_from_slice(&p.body);
        s.extend_from_slice(b"\r\n");
    }
    s.extend_from_slice(format!("--{boundary}--\r\n").as_bytes());
    s
}

// ---- S-TSID

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct StsidChannel {
    pub tsi: u32,
    pub real_time: bool,
    pub rep_id: String,
    pub content_type: String,
    pub lang: String,
    pub plp: Option<u8>,
    pub code_points: Vec<u8>,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct StsidSession {
    pub src_ip: u32,
    /// 0: the session that carries the SLS
    pub dst_ip: u32,
    pub dst_port: u16,
    pub plp: Option<u8>,
    pub channels: Vec<StsidChannel>,
}

pub fn parse_stsid(xml: &str) -> Option<Vec<StsidSession>> {
    let doc = xml_root(xml)?;
    let root = doc.root_element();
    if root.tag_name().name() != "S-TSID" {
        return None;
    }
    let plp = |s: &str| (!s.is_empty()).then(|| to_int(s) as u8);
    let mut out = Vec::new();
    for rs in children(root, "RS") {
        let mut s = StsidSession {
            src_ip: ip_from_string(attr(rs, "sIpAddr")).unwrap_or(0),
            dst_ip: ip_from_string(attr(rs, "dIpAddr")).unwrap_or(0),
            dst_port: to_int(attr(rs, "dPort")) as u16,
            plp: plp(attr(rs, "PLPID")),
            channels: Vec::new(),
        };
        for ls in children(rs, "LS") {
            let mut c = StsidChannel {
                tsi: to_int(attr(ls, "tsi")) as u32,
                plp: plp(attr(ls, "PLPID")),
                ..Default::default()
            };
            if let Some(sf) = child(ls, "SrcFlow") {
                c.real_time = to_bool(attr(sf, "rt"));
                if let Some(mi) = child(sf, "ContentInfo").and_then(|ci| child(ci, "MediaInfo")) {
                    c.rep_id = attr(mi, "repId").into();
                    c.content_type = attr(mi, "contentType").into();
                    c.lang = attr(mi, "lang").into();
                }
                c.code_points = children(sf, "Payload")
                    .map(|p| to_int(attr(p, "codePoint")) as u8)
                    .collect();
            }
            s.channels.push(c);
        }
        out.push(s);
    }
    (!out.is_empty()).then_some(out)
}

fn is_gzip(b: &[u8]) -> bool {
    b.len() >= 18 && b[0] == 0x1F && b[1] == 0x8B
}

/// The documents of an SLS delivery object: a multipart/related package (maybe gzip compressed, maybe inside a
/// multipart/signed), parts possibly gzip encoded, or a bare XML document.
pub fn sls_documents(data: &[u8], depth: u32, docs: &mut Vec<String>) {
    if depth > 4 || docs.len() > 32 {
        return;
    }
    let plain;
    let data = if is_gzip(data) {
        let Some(p) = gunzip(data, 16 << 20) else {
            return;
        };
        plain = p;
        &plain[..]
    } else {
        data
    };
    let parts = parse_multipart(data);
    if parts.is_empty() {
        docs.push(String::from_utf8_lossy(data).into_owned());
        return;
    }
    for p in parts {
        let ct = p
            .headers
            .get("content-type")
            .map(|c| c.to_ascii_lowercase())
            .unwrap_or_default();
        let gz = p
            .headers
            .get("content-encoding")
            .is_some_and(|e| e.to_ascii_lowercase().contains("gzip"));
        let body = if gz || is_gzip(&p.body) {
            gunzip(&p.body, 16 << 20).unwrap_or(p.body)
        } else {
            p.body
        };
        if ct.starts_with("multipart/") {
            let mut inner =
                format!("Content-Type: {}\r\n\r\n", p.headers["content-type"]).into_bytes();
            inner.extend_from_slice(&body);
            sls_documents(&inner, depth + 1, docs);
            continue;
        }
        if ct.contains("pkcs7") || ct.contains("signature") {
            continue;
        }
        if is_gzip(&body) || body.first() == Some(&b'-') {
            sls_documents(&body, depth + 1, docs);
            continue;
        }
        docs.push(String::from_utf8_lossy(&body).into_owned());
    }
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RouteComponent {
    pub dst_ip: u32,
    pub dst_port: u16,
    pub tsi: u32,
    pub rep_id: String,
    pub content_type: String,
    pub lang: String,
    pub real_time: bool,
    pub plp: Option<u8>,
}

/// One service: finds its signalling, learns the components and delivers their objects.
pub struct RouteService {
    pub sls_dst: u32,
    pub sls_port: u16,
    pub have_stsid: bool,
    pub components: Vec<RouteComponent>,
    pub mpd: String,
    pub usbd: String,
    pub sls_objects: u64,
    pub sls_tables: u64,
    rx: BTreeMap<(u32, u16, u32), RouteReceiver>,
}

mod route_receiver;
pub use route_receiver::*;

#[cfg(test)]
mod tests;
