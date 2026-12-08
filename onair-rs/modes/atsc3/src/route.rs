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

impl RouteReceiver {
    pub fn clear(&mut self) {
        self.open.clear();
        self.open_bytes = 0;
    }

    pub fn open_bytes(&self) -> usize {
        self.open_bytes
    }

    fn drop_key(&mut self, k: (u32, u32)) -> Option<Open> {
        let o = self.open.remove(&k)?;
        self.open_bytes -= o.data.len();
        Some(o)
    }

    pub fn push(&mut self, p: &LctPacket, done: &mut Vec<RouteObject>) {
        let end = p.start_offset as usize + p.payload.len();
        if end > MAX_OBJECT_BYTES
            || p.transfer_length
                .is_some_and(|l| l > MAX_OBJECT_BYTES as u64)
        {
            return;
        }
        self.counter += 1;
        let key = (p.tsi, p.toi);
        if !self.open.contains_key(&key) && p.start_offset == 0 {
            let ended: Vec<(u32, u32)> = self
                .open
                .iter()
                .filter(|(k, q)| {
                    k.0 == p.tsi
                        && q.length.is_none()
                        && q.ranges.len() == 1
                        && q.ranges[0].0 == 0
                        && whole_boxes(&q.data[..q.ranges[0].1])
                })
                .map(|(k, _)| *k)
                .collect();
            for k in ended {
                if let Some(q) = self.drop_key(k) {
                    let len = q.ranges[0].1;
                    let mut data = q.data;
                    data.truncate(len);
                    done.push(RouteObject {
                        tsi: k.0,
                        toi: k.1,
                        code_point: q.code_point,
                        data,
                        sct: q.sct,
                    });
                }
            }
        }
        while !p.payload.is_empty() && self.open_bytes + end > MAX_OPEN_BYTES {
            let Some(oldest) = self
                .open
                .iter()
                .filter(|(k, _)| **k != key)
                .min_by_key(|(_, o)| o.age)
                .map(|(k, _)| *k)
            else {
                break;
            };
            self.drop_key(oldest);
        }
        let counter = self.counter;
        let o = self.open.entry(key).or_default();
        o.age = counter;
        o.code_point = p.code_point;
        if p.sct.is_some() {
            o.sct = p.sct;
        }
        if let Some(l) = p.transfer_length {
            o.length = Some(l as usize);
        }
        if p.close_object {
            o.length = Some(end);
        }
        if !p.payload.is_empty() {
            let from = p.start_offset as usize;
            if o.data.len() < end {
                self.open_bytes += end - o.data.len();
                o.data.resize(end, 0);
            }
            o.data[from..end].copy_from_slice(&p.payload);
            o.ranges.push((from, end));
            o.ranges.sort_unstable();
            let mut m: Vec<(usize, usize)> = Vec::new();
            for &r in &o.ranges {
                match m.last_mut() {
                    Some(l) if r.0 <= l.1 => l.1 = l.1.max(r.1),
                    _ => m.push(r),
                }
            }
            o.ranges = m;
        }
        if let Some(len) = o.length
            && o.ranges.len() == 1
            && o.ranges[0].0 == 0
            && o.ranges[0].1 >= len
            && let Some(q) = self.drop_key(key)
        {
            let mut data = q.data;
            data.truncate(len);
            done.push(RouteObject {
                tsi: p.tsi,
                toi: p.toi,
                code_point: q.code_point,
                data,
                sct: q.sct,
            });
        }
        if self.open.len() > 256 {
            let old: Vec<(u32, u32)> = self
                .open
                .iter()
                .filter(|(_, o)| counter - o.age > 5000)
                .map(|(k, _)| *k)
                .collect();
            for k in old {
                self.drop_key(k);
            }
            while self.open.len() > 512 {
                let Some(k) = self.open.iter().min_by_key(|(_, o)| o.age).map(|(k, _)| *k) else {
                    break;
                };
                self.drop_key(k);
            }
        }
    }
}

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

/// Splits a multipart document; the first header block carries the boundary (a document that starts with its
/// first delimiter line is split too). Empty when it is not multipart.
pub fn parse_multipart(s: &[u8]) -> Vec<MimePart> {
    let mut parts = Vec::new();
    let (hend, skip) = match find(s, b"\r\n\r\n", 0) {
        Some(h) => (h, 4),
        None => match find(s, b"\n\n", 0) {
            Some(h) => (h, 2),
            None => return parts,
        },
    };
    let (boundary, from) = if s.starts_with(b"--") {
        let Some(le) = find(s, b"\n", 0) else {
            return parts;
        };
        (String::from_utf8_lossy(&s[2..le]).trim().to_string(), 0)
    } else {
        let mut top = BTreeMap::new();
        parse_headers(&s[..hend], &mut top);
        let Some(ct) = top.get("content-type") else {
            return parts;
        };
        let lc = ct.to_ascii_lowercase();
        if !lc.starts_with("multipart/") {
            return parts;
        }
        let Some(bp) = lc.find("boundary=") else {
            return parts;
        };
        let mut b = ct[bp + 9..].trim().to_string();
        if let Some(r) = b.strip_prefix('"') {
            b = r.split('"').next().unwrap_or("").to_string();
        } else if let Some(q) = b.find(';') {
            b = b[..q].trim().to_string();
        }
        (b, hend + skip)
    };
    if boundary.is_empty() {
        return parts;
    }
    let delim = format!("--{boundary}").into_bytes();
    let mut nd = b"\n".to_vec();
    nd.extend_from_slice(&delim);
    let mut pos = find(s, &delim, from);
    while let Some(p) = pos {
        let after = p + delim.len();
        if s.get(after..after + 2) == Some(b"--") {
            break;
        }
        let Some(le) = find(s, b"\n", after) else {
            break;
        };
        let start = le + 1;
        let Some(next) = find(s, &nd, start) else {
            break;
        };
        let mut end = next;
        if end > start && s[end - 1] == b'\r' {
            end -= 1;
        }
        let sec = &s[start..end];
        let mut part = MimePart::default();
        let hdr = if sec.starts_with(b"\r\n") {
            Some((0, 2))
        } else if sec.starts_with(b"\n") {
            Some((0, 1))
        } else {
            find(sec, b"\r\n\r\n", 0)
                .map(|h| (h, 4))
                .or_else(|| find(sec, b"\n\n", 0).map(|h| (h, 2)))
        };
        match hdr {
            None => part.body = sec.to_vec(),
            Some((he, hs)) => {
                parse_headers(&sec[..he], &mut part.headers);
                part.body = sec[he + hs..].to_vec();
            }
        }
        parts.push(part);
        pos = Some(next + 1);
        if parts.len() > 64 {
            break;
        }
    }
    parts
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

impl RouteService {
    pub fn new(sls_dst: u32, sls_port: u16) -> Self {
        Self {
            sls_dst,
            sls_port,
            have_stsid: false,
            components: Vec::new(),
            mpd: String::new(),
            usbd: String::new(),
            sls_objects: 0,
            sls_tables: 0,
            rx: BTreeMap::new(),
        }
    }

    fn handle_sls(&mut self, o: &RouteObject) {
        self.sls_objects += 1;
        let mut docs = Vec::new();
        sls_documents(&o.data, 0, &mut docs);
        for d in docs {
            let Some(doc) = xml_root(&d) else { continue };
            let name = doc.root_element().tag_name().name().to_string();
            drop(doc);
            match name.as_str() {
                "S-TSID" => {
                    let Some(st) = parse_stsid(&d) else { continue };
                    self.sls_tables += 1;
                    self.have_stsid = true;
                    self.components.clear();
                    for s in &st {
                        for c in &s.channels {
                            self.components.push(RouteComponent {
                                dst_ip: if s.dst_ip != 0 {
                                    s.dst_ip
                                } else {
                                    self.sls_dst
                                },
                                dst_port: if s.dst_port != 0 {
                                    s.dst_port
                                } else {
                                    self.sls_port
                                },
                                tsi: c.tsi,
                                rep_id: c.rep_id.clone(),
                                content_type: c.content_type.clone(),
                                lang: c.lang.clone(),
                                real_time: c.real_time,
                                plp: c.plp.or(s.plp),
                            });
                        }
                    }
                    self.components.truncate(64);
                }
                "MPD" => {
                    self.mpd = d;
                    self.sls_tables += 1;
                }
                "UserServiceDescription" | "BundleDescription" | "BundleDescriptionROUTE" => {
                    self.usbd = d;
                    self.sls_tables += 1;
                }
                _ => {}
            }
        }
    }

    /// Feeds a UDP datagram of any session; returns None if it does not belong to this service, else the completed
    /// component objects.
    pub fn push(&mut self, d: &UdpDatagram) -> Option<Vec<(RouteComponent, RouteObject)>> {
        let sls = d.dst_ip == self.sls_dst && d.dst_port == self.sls_port;
        let known = self
            .components
            .iter()
            .any(|c| c.dst_ip == d.dst_ip && c.dst_port == d.dst_port);
        if !sls && !known {
            return None;
        }
        let mut out = Vec::new();
        let Some(p) = parse_route_packet(&d.payload) else {
            return Some(out);
        };
        let key = (d.dst_ip, d.dst_port, p.tsi);
        if !self.rx.contains_key(&key) && self.rx.len() >= 64 {
            return Some(out);
        }
        let mut done = Vec::new();
        self.rx.entry(key).or_default().push(&p, &mut done);
        for o in done {
            if sls && o.tsi == 0 {
                self.handle_sls(&o);
                continue;
            }
            if let Some(c) = self
                .components
                .iter()
                .find(|c| c.dst_ip == d.dst_ip && c.dst_port == d.dst_port && c.tsi == o.tsi)
            {
                out.push((c.clone(), o));
            }
        }
        Some(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn obj(tsi: u32, toi: u32, data: &[u8], chunk: usize, tol: bool) -> Vec<LctPacket> {
        data.chunks(chunk)
            .enumerate()
            .map(|(i, c)| LctPacket {
                version: 1,
                psi: 2,
                tsi,
                toi,
                code_point: 8,
                start_offset: (i * chunk) as u32,
                transfer_length: tol.then_some(data.len() as u64),
                payload: c.to_vec(),
                ..Default::default()
            })
            .collect()
    }

    #[test]
    fn objects_reassemble() {
        let data: Vec<u8> = (0..10000).map(|i| (i * 31 % 251) as u8).collect();
        let mut pk = obj(3, 9, &data, 1400, true);
        pk.swap(1, 4);
        let mut r = RouteReceiver::default();
        let mut done = Vec::new();
        for p in &pk {
            let q = parse_route_packet(&make_route_packet(p)).unwrap();
            assert_eq!(&q, p);
            r.push(&q, &mut done);
        }
        assert_eq!(done.len(), 1);
        assert_eq!(done[0].data, data);
        // whole boxes without a length end when the next object starts
        let mut boxy = vec![0, 0, 0, 16];
        boxy.extend_from_slice(b"moof12345678");
        for p in obj(4, 1, &boxy, 7, false) {
            r.push(&p, &mut done);
        }
        assert_eq!(done.len(), 1);
        r.push(&obj(4, 2, &boxy, 7, false)[0], &mut done);
        assert_eq!(done.len(), 2);
        assert_eq!(done[1].data, boxy);
        assert_eq!(r.open_bytes(), 7);
    }

    #[test]
    fn multipart_and_stsid() {
        let stsid = r#"<S-TSID xmlns="tag:atsc.org,2016:XMLSchemas/ATSC3/Delivery/S-TSID/1.0/"><RS dIpAddr="239.255.10.4" dPort="5000" sIpAddr="172.16.200.1"><LS tsi="100"><SrcFlow rt="true"><ContentInfo><MediaInfo repId="a0" contentType="audio" lang="en"/></ContentInfo><Payload codePoint="8" formatId="1"/></SrcFlow></LS></RS></S-TSID>"#;
        let mut a = MimePart::default();
        a.headers
            .insert("content-type".into(), "application/s-tsid".into());
        a.body = stsid.as_bytes().to_vec();
        let mut b = MimePart::default();
        b.headers
            .insert("content-type".into(), "application/dash+xml".into());
        b.body = b"<MPD/>".to_vec();
        let doc = make_multipart(&[a.clone(), b], "xyz");
        let parts = parse_multipart(&doc);
        assert_eq!(parts.len(), 2);
        assert_eq!(parts[0], a);
        let mut s = RouteService::new(0xEFFF0A04, 5000);
        for p in obj(0, 1, &crate::ip::gzip_stored(&doc), 500, true) {
            let d = UdpDatagram {
                dst_ip: 0xEFFF0A04,
                dst_port: 5000,
                payload: make_route_packet(&p),
                ..Default::default()
            };
            assert!(s.push(&d).unwrap().is_empty());
        }
        assert!(s.have_stsid);
        assert_eq!(s.mpd, "<MPD/>");
        assert_eq!(s.components.len(), 1);
        assert_eq!(
            (s.components[0].tsi, s.components[0].content_type.as_str()),
            (100, "audio")
        );
    }

    #[test]
    fn garbage_does_not_panic() {
        let mut r = RouteReceiver::default();
        let mut done = Vec::new();
        let mut s = 3u32;
        for i in 0..5000 {
            let v: Vec<u8> = (0..(i % 120))
                .map(|_| {
                    s = s.wrapping_mul(1103515245).wrapping_add(12345);
                    (s >> 16) as u8
                })
                .collect();
            let mut w = v.clone();
            if w.len() > 20 {
                w[0] = 0x12;
                w[2] = 4;
                w[1] &= 0xB3;
            }
            if let Some(p) = parse_route_packet(&w) {
                r.push(&p, &mut done);
            }
            let _ = parse_multipart(&v);
            let mut docs = Vec::new();
            sls_documents(&v, 0, &mut docs);
        }
        assert!(r.open_bytes() <= MAX_OPEN_BYTES);
    }
}
