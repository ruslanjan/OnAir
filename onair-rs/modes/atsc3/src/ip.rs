// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! IPv4 and UDP as carried by ALP, gzip, and the ATSC 3.0 low level signalling on top of them: the LLS table header,
//! the Service List Table and the advanced emergency alert table (A/331 section 6). After
//! `core/src/atsc3/atsc3_ip.cpp`; the fragment reassembly is bounded in bytes and in open datagrams.

use crate::util::{be16, be32, crc32_ieee, put16};
use std::collections::HashMap;

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct UdpDatagram {
    pub src_ip: u32,
    pub dst_ip: u32,
    pub src_port: u16,
    pub dst_port: u16,
    pub payload: Vec<u8>,
}

pub fn ip_to_string(ip: u32) -> String {
    format!(
        "{}.{}.{}.{}",
        ip >> 24,
        (ip >> 16) & 255,
        (ip >> 8) & 255,
        ip & 255
    )
}

pub fn ip_from_string(s: &str) -> Option<u32> {
    let mut v = 0u32;
    let mut n = 0;
    for p in s.trim().split('.') {
        let b: u8 = p.parse().ok()?;
        v = (v << 8) | b as u32;
        n += 1;
    }
    (n == 4).then_some(v)
}

fn checksum(d: &[u8]) -> u16 {
    let mut s = 0u32;
    for c in d.chunks(2) {
        s += ((c[0] as u32) << 8) | c.get(1).copied().unwrap_or(0) as u32;
    }
    while s >> 16 != 0 {
        s = (s & 0xFFFF) + (s >> 16);
    }
    !(s as u16)
}

struct Frag {
    data: Vec<u8>,
    got: Vec<(usize, usize)>,
    total: Option<usize>,
    age: u64,
}

/// Reassembles IPv4 fragments and returns UDP datagrams; other protocols and malformed packets are dropped.
#[derive(Default)]
pub struct IpReceiver {
    frags: HashMap<(u32, u32, u16), Frag>,
    counter: u64,
    pub dropped: u64,
}

impl IpReceiver {
    pub fn push(&mut self, p: &[u8]) -> Option<UdpDatagram> {
        self.counter += 1;
        let n = p.len();
        if n < 20 || p[0] >> 4 != 4 {
            self.dropped += 1;
            return None;
        }
        let ihl = (p[0] & 15) as usize * 4;
        let total = be16(p, 2) as usize;
        if ihl < 20 || ihl > n || total < ihl || total > n || p[9] != 17 {
            self.dropped += 1;
            return None;
        }
        let ff = be16(p, 6) as usize;
        let more = ff & 0x2000 != 0;
        let off = (ff & 0x1FFF) * 8;
        let (src, dst) = (be32(p, 12), be32(p, 16));
        let body = &p[ihl..total];
        let whole = if off == 0 && !more {
            body.to_vec()
        } else {
            let key = (src, dst, be16(p, 4) as u16);
            let counter = self.counter;
            self.frags.retain(|_, f| counter - f.age <= 2000);
            if self.frags.len() >= 64 && !self.frags.contains_key(&key) {
                self.dropped += 1;
                return None;
            }
            let f = self.frags.entry(key).or_insert(Frag {
                data: Vec::new(),
                got: Vec::new(),
                total: None,
                age: counter,
            });
            f.age = counter;
            let end = off + body.len();
            if f.data.len() < end {
                f.data.resize(end, 0);
            }
            f.data[off..end].copy_from_slice(body);
            f.got.push((off, end));
            if !more {
                f.total = Some(end);
            }
            let t = f.total?;
            f.got.sort_unstable();
            let mut cover = 0;
            for &(a, b) in &f.got {
                if a > cover {
                    break;
                }
                cover = cover.max(b);
            }
            if cover < t || f.data.len() < t {
                return None;
            }
            let w = f.data[..t].to_vec();
            self.frags.remove(&key);
            w
        };
        if whole.len() < 8 {
            self.dropped += 1;
            return None;
        }
        let ulen = be16(&whole, 4) as usize;
        if ulen < 8 || ulen > whole.len() {
            self.dropped += 1;
            return None;
        }
        Some(UdpDatagram {
            src_ip: src,
            dst_ip: dst,
            src_port: be16(&whole, 0) as u16,
            dst_port: be16(&whole, 2) as u16,
            payload: whole[8..ulen].to_vec(),
        })
    }
}

/// An IPv4/UDP packet; `mtu` > 0 splits it into fragments.
pub fn make_udp_packets(
    src: u32,
    dst: u32,
    sport: u16,
    dport: u16,
    payload: &[u8],
    id: u16,
    mtu: usize,
) -> Vec<Vec<u8>> {
    let mut udp = Vec::with_capacity(payload.len() + 8);
    put16(&mut udp, sport as u32);
    put16(&mut udp, dport as u32);
    put16(&mut udp, (8 + payload.len()) as u32);
    put16(&mut udp, 0);
    udp.extend_from_slice(payload);
    let mut max = if mtu > 28 {
        (mtu - 20) / 8 * 8
    } else {
        udp.len()
    };
    if max == 0 {
        max = udp.len();
    }
    let mut out = Vec::new();
    let mut off = 0;
    while off < udp.len() {
        let n = max.min(udp.len() - off);
        let more = off + n < udp.len();
        let mut h = vec![0u8; 20];
        h[0] = 0x45;
        h[2..4].copy_from_slice(&((20 + n) as u16).to_be_bytes());
        h[4..6].copy_from_slice(&id.to_be_bytes());
        let ff = if more { 0x2000 } else { 0 } | (off / 8) as u16;
        h[6..8].copy_from_slice(&ff.to_be_bytes());
        h[8] = 64;
        h[9] = 17;
        h[12..16].copy_from_slice(&src.to_be_bytes());
        h[16..20].copy_from_slice(&dst.to_be_bytes());
        let c = checksum(&h);
        h[10..12].copy_from_slice(&c.to_be_bytes());
        h.extend_from_slice(&udp[off..off + n]);
        out.push(h);
        off += n;
    }
    out
}

// ---- gzip

/// Decompresses a gzip member (RFC 1952) of at most `limit` bytes.
pub fn gunzip(d: &[u8], limit: usize) -> Option<Vec<u8>> {
    if d.len() < 18 || d[0] != 0x1F || d[1] != 0x8B || d[2] != 8 {
        return None;
    }
    let flg = d[3];
    let mut pos = 10;
    if flg & 4 != 0 {
        let xlen = be16(&[*d.get(pos + 1)?, *d.get(pos)?], 0) as usize;
        pos += 2 + xlen;
    }
    for bit in [8u8, 16] {
        if flg & bit != 0 {
            let z = d.get(pos..)?.iter().position(|&c| c == 0)?;
            pos += z + 1;
        }
    }
    if flg & 2 != 0 {
        pos += 2;
    }
    if pos + 8 > d.len() {
        return None;
    }
    let out =
        miniz_oxide::inflate::decompress_to_vec_with_limit(&d[pos..d.len() - 8], limit).ok()?;
    let t = &d[d.len() - 8..];
    let crc = u32::from_le_bytes([t[0], t[1], t[2], t[3]]);
    // the trailer is where the deflate data end; a member followed by padding is accepted when the CRC matches
    if crc != crc32_ieee(&out) {
        return None;
    }
    Some(out)
}

/// gzip with stored blocks (valid gzip; test data need no compression).
pub fn gzip_stored(data: &[u8]) -> Vec<u8> {
    let mut g = vec![0x1F, 0x8B, 8, 0, 0, 0, 0, 0, 0, 3];
    let mut pos = 0;
    loop {
        let n = 65535.min(data.len() - pos);
        let last = pos + n == data.len();
        g.push(last as u8);
        g.extend_from_slice(&(n as u16).to_le_bytes());
        g.extend_from_slice(&(!(n as u16)).to_le_bytes());
        g.extend_from_slice(&data[pos..pos + n]);
        pos += n;
        if last {
            break;
        }
    }
    g.extend_from_slice(&crc32_ieee(data).to_le_bytes());
    g.extend_from_slice(&(data.len() as u32).to_le_bytes());
    g
}

// ---- XML helpers

pub fn xml_root(xml: &str) -> Option<roxmltree::Document<'_>> {
    roxmltree::Document::parse(xml).ok()
}

pub fn attr<'a>(n: roxmltree::Node<'a, '_>, name: &str) -> &'a str {
    n.attributes()
        .find(|a| a.name() == name)
        .map(|a| a.value())
        .unwrap_or("")
}

pub fn children<'a, 'i>(
    n: roxmltree::Node<'a, 'i>,
    name: &'a str,
) -> impl Iterator<Item = roxmltree::Node<'a, 'i>> + 'a {
    n.children()
        .filter(move |c| c.is_element() && c.tag_name().name() == name)
}

pub fn child<'a, 'i>(n: roxmltree::Node<'a, 'i>, name: &'a str) -> Option<roxmltree::Node<'a, 'i>> {
    children(n, name).next()
}

pub fn to_int(s: &str) -> i64 {
    let s = s.trim();
    if let Some(h) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        i64::from_str_radix(h, 16).unwrap_or(0)
    } else {
        s.parse().unwrap_or(0)
    }
}

pub fn to_bool(s: &str) -> bool {
    s == "true" || s == "1"
}

// ---- LLS

pub const LLS_ADDRESS: u32 = (224 << 24) | (23 << 8) | 60;
pub const LLS_PORT: u16 = 4937;

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SltService {
    pub service_id: u32,
    pub major: u32,
    pub minor: u32,
    /// 1 linear A/V, 2 audio only, 3 app based, 4 ESG, 5 EAS, 6 DRM data
    pub category: u32,
    pub short_name: String,
    pub global_id: String,
    pub hidden: bool,
    pub protected: bool,
    /// 1 ROUTE, 2 MMTP
    pub sls_protocol: u32,
    pub sls_dst_ip: u32,
    pub sls_src_ip: u32,
    pub sls_dst_port: u16,
    pub seq_num: u32,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Slt {
    pub bsid: Vec<u32>,
    pub services: Vec<SltService>,
}

#[derive(Clone, Debug, Default)]
pub struct LlsTable {
    pub table_id: u8,
    pub group_id: u8,
    pub group_count: u32,
    pub version: u8,
    pub xml: String,
    pub slt: Option<Slt>,
}

fn parse_slt(root: roxmltree::Node) -> Slt {
    let mut slt = Slt {
        bsid: attr(root, "bsid")
            .split_whitespace()
            .map(|s| to_int(s) as u32)
            .collect(),
        ..Default::default()
    };
    for sv in children(root, "Service") {
        let mut s = SltService {
            service_id: to_int(attr(sv, "serviceId")) as u32,
            major: to_int(attr(sv, "majorChannelNo")) as u32,
            minor: to_int(attr(sv, "minorChannelNo")) as u32,
            category: to_int(attr(sv, "serviceCategory")) as u32,
            short_name: attr(sv, "shortServiceName").to_string(),
            global_id: attr(sv, "globalServiceID").to_string(),
            hidden: to_bool(attr(sv, "hidden")),
            protected: to_bool(attr(sv, "protected")),
            seq_num: to_int(attr(sv, "sltSvcSeqNum")) as u32,
            ..Default::default()
        };
        if let Some(b) = child(sv, "BroadcastSvcSignaling") {
            s.sls_protocol = to_int(attr(b, "slsProtocol")) as u32;
            s.sls_dst_ip = ip_from_string(attr(b, "slsDestinationIpAddress")).unwrap_or(0);
            s.sls_src_ip = ip_from_string(attr(b, "slsSourceIpAddress")).unwrap_or(0);
            s.sls_dst_port = to_int(attr(b, "slsDestinationUdpPort")) as u16;
        }
        slt.services.push(s);
    }
    slt
}

/// An advanced emergency alert (AEAT, LLS table 4).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct AeatAlert {
    pub id: String,
    pub issuer: String,
    pub audience: String,
    pub kind: String,
    pub priority: String,
    pub effective: String,
    pub expires: String,
    pub event_code: String,
    pub event_desc: String,
    pub location: String,
    pub text: String,
    pub lang: String,
}

pub fn parse_aeat(xml: &str) -> Vec<AeatAlert> {
    let mut out = Vec::new();
    let Some(doc) = xml_root(xml) else { return out };
    let root = doc.root_element();
    if root.tag_name().name() != "AEAT" {
        return out;
    }
    let text = |n: roxmltree::Node| n.text().unwrap_or("").trim().to_string();
    for ev in children(root, "AEA") {
        let mut a = AeatAlert {
            id: attr(ev, "AEAId").into(),
            issuer: attr(ev, "issuer").into(),
            audience: attr(ev, "audience").into(),
            kind: attr(ev, "AEAType").into(),
            priority: attr(ev, "priority").into(),
            ..Default::default()
        };
        if let Some(h) = child(ev, "Header") {
            a.effective = attr(h, "effective").into();
            a.expires = attr(h, "expires").into();
            if let Some(c) = child(h, "EventCode") {
                a.event_code = text(c);
            }
            if let Some(c) = child(h, "EventDesc") {
                a.event_desc = text(c);
            }
            a.location = children(h, "Location")
                .map(text)
                .collect::<Vec<_>>()
                .join("; ");
        }
        if let Some(t) = child(ev, "AEAText") {
            a.text = text(t);
            a.lang = attr(t, "lang").into();
        }
        out.push(a);
    }
    out
}

fn lls_body(t: &mut LlsTable, body: &[u8]) -> bool {
    if !(1..=5).contains(&t.table_id) {
        return false;
    }
    let Some(x) = gunzip(body, 8 << 20) else {
        return false;
    };
    let Ok(s) = String::from_utf8(x) else {
        return false;
    };
    if t.table_id == 1 {
        let Some(doc) = xml_root(&s) else {
            return false;
        };
        let root = doc.root_element();
        if root.tag_name().name() != "SLT" {
            return false;
        }
        t.slt = Some(parse_slt(root));
    }
    t.xml = s;
    true
}

/// Every table of an LLS datagram (a SignedMultiTable carries several; its signature is not checked).
pub fn parse_lls_all(p: &[u8]) -> Vec<LlsTable> {
    let mut all = Vec::new();
    if p.len() < 4 {
        return all;
    }
    let h = LlsTable {
        table_id: p[0],
        group_id: p[1],
        group_count: p[2] as u32 + 1,
        version: p[3],
        ..Default::default()
    };
    if h.table_id != 0xFE {
        let mut t = h;
        if lls_body(&mut t, &p[4..]) {
            all.push(t);
        }
        return all;
    }
    let mut pos = 5;
    let Some(&count) = p.get(4) else { return all };
    for _ in 0..count {
        if pos + 4 > p.len() {
            break;
        }
        let mut t = h.clone();
        t.table_id = p[pos];
        t.version = p[pos + 1];
        let len = be16(p, pos + 2) as usize;
        pos += 4;
        if pos + len > p.len() {
            break;
        }
        if lls_body(&mut t, &p[pos..pos + len]) {
            all.push(t);
        }
        pos += len;
    }
    all
}

pub fn make_lls(id: u8, group: u8, version: u8, xml: &str) -> Vec<u8> {
    let mut v = vec![id, group, 0, version];
    v.extend(gzip_stored(xml.as_bytes()));
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn udp_fragments_reassemble() {
        let payload: Vec<u8> = (0..5000).map(|i| (i * 13) as u8).collect();
        let pk = make_udp_packets(0x0A000001, 0xEF000001, 1234, 5000, &payload, 7, 1500);
        assert!(pk.len() > 3);
        let mut r = IpReceiver::default();
        let mut got = None;
        for p in pk.iter().rev() {
            if let Some(d) = r.push(p) {
                got = Some(d);
            }
        }
        let d = got.unwrap();
        assert_eq!(d.payload, payload);
        assert_eq!((d.dst_ip, d.dst_port, d.src_port), (0xEF000001, 5000, 1234));
        assert_eq!(ip_from_string("224.0.23.60"), Some(LLS_ADDRESS));
        assert_eq!(ip_to_string(LLS_ADDRESS), "224.0.23.60");
    }

    #[test]
    fn slt_round_trip() {
        let xml = r#"<?xml version="1.0"?><SLT xmlns="tag:atsc.org,2016:XMLSchemas/ATSC3/Delivery/SLT/1.0/" bsid="50"><Service serviceId="5004" globalServiceID="urn:x" sltSvcSeqNum="1" majorChannelNo="5" minorChannelNo="4" serviceCategory="1" shortServiceName="TEST"><BroadcastSvcSignaling slsProtocol="1" slsDestinationIpAddress="239.255.10.4" slsDestinationUdpPort="5000" slsSourceIpAddress="172.16.200.1"/></Service></SLT>"#;
        let t = parse_lls_all(&make_lls(1, 0, 3, xml));
        assert_eq!(t.len(), 1);
        let slt = t[0].slt.as_ref().unwrap();
        assert_eq!(slt.bsid, vec![50]);
        let s = &slt.services[0];
        assert_eq!(
            (s.service_id, s.major, s.minor, s.category),
            (5004, 5, 4, 1)
        );
        assert_eq!(s.short_name, "TEST");
        assert_eq!(
            (s.sls_dst_ip, s.sls_dst_port),
            (ip_from_string("239.255.10.4").unwrap(), 5000)
        );
        let big: String = "x".repeat(100_000);
        assert_eq!(
            gunzip(&gzip_stored(big.as_bytes()), 1 << 20).unwrap(),
            big.as_bytes()
        );
        assert!(gunzip(&gzip_stored(big.as_bytes()), 1000).is_none());
        let a = parse_aeat(
            r#"<AEAT><AEA AEAId="1" issuer="x" AEAType="alert" priority="4"><Header effective="t"><EventCode>EAN</EventCode><Location>A</Location><Location>B</Location></Header><AEAText lang="en">Hi</AEAText></AEA></AEAT>"#,
        );
        assert_eq!(a[0].location, "A; B");
        assert_eq!(a[0].text, "Hi");
    }

    #[test]
    fn garbage_does_not_panic() {
        let mut r = IpReceiver::default();
        let mut s = 7u32;
        for i in 0..3000 {
            let mut v: Vec<u8> = (0..(i % 200))
                .map(|_| {
                    s = s.wrapping_mul(1103515245).wrapping_add(12345);
                    (s >> 16) as u8
                })
                .collect();
            if v.len() > 20 {
                v[0] = 0x45;
                v[9] = 17;
            }
            let _ = r.push(&v);
            let _ = parse_lls_all(&v);
            let _ = gunzip(&v, 1000);
        }
    }
}
