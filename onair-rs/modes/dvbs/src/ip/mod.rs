// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! IP over DVB-S/S2: IPv4/IPv6 header checks, IPv4 fragment reassembly, flow statistics, and IP in the transport stream
//! (MPE, EN 301 192, and ULE, RFC 4326). GSE is in [`gse`].
//!
//! Ported from `core/src/dvbs/dvbs_ip.cpp`, which was adapted from DecSAT by Arclamp (CasualArclamp),
//! <https://github.com/CasualArclamp/DecSAT>, GPL-3.0-or-later (crates decsat-gse and decsat-ip); see THIRD_PARTY.md.
//! Nothing encrypted is decoded: payloads are only counted.

pub mod gse;

use std::collections::{BTreeMap, HashMap};

pub const PROTO_ICMP: u8 = 1;
pub const PROTO_TCP: u8 = 6;
pub const PROTO_UDP: u8 = 17;
pub const PROTO_ICMPV6: u8 = 58;

/// What the header of an IP packet says.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct IpInfo {
    pub v6: bool,
    /// IPv4 addresses in the first four bytes.
    pub src: [u8; 16],
    pub dst: [u8; 16],
    pub protocol: u8,
    /// The length of the whole packet, from its header.
    pub len: usize,
    pub ports: Option<(u16, u16)>,
}

impl IpInfo {
    pub fn src_text(&self) -> String {
        addr_string(&self.src, self.v6)
    }
    pub fn dst_text(&self) -> String {
        addr_string(&self.dst, self.v6)
    }
}

/// RFC 1071 checksum: 0 over a header that carries a correct one.
pub fn inet_checksum(p: &[u8]) -> u16 {
    let mut sum = 0u32;
    for c in p.chunks(2) {
        sum += (c[0] as u32) << 8 | c.get(1).copied().unwrap_or(0) as u32;
    }
    while sum >> 16 != 0 {
        sum = (sum & 0xFFFF) + (sum >> 16);
    }
    !(sum as u16)
}

fn ports_of(proto: u8, l4: &[u8]) -> Option<(u16, u16)> {
    if (proto != PROTO_TCP && proto != PROTO_UDP) || l4.len() < 4 {
        return None;
    }
    Some((
        u16::from_be_bytes([l4[0], l4[1]]),
        u16::from_be_bytes([l4[2], l4[3]]),
    ))
}

fn parse_v4(d: &[u8]) -> Option<IpInfo> {
    if d.len() < 20 {
        return None;
    }
    let ihl = (d[0] & 15) as usize * 4;
    let len = u16::from_be_bytes([d[2], d[3]]) as usize;
    if ihl < 20 || len < ihl || len > d.len() || inet_checksum(&d[..ihl]) != 0 {
        return None;
    }
    let mut o = IpInfo::default();
    o.src[..4].copy_from_slice(&d[12..16]);
    o.dst[..4].copy_from_slice(&d[16..20]);
    o.protocol = d[9];
    o.len = len;
    // ports only in the first fragment
    if u16::from_be_bytes([d[6], d[7]]) & 0x1FFF == 0 {
        o.ports = ports_of(d[9], &d[ihl..len]);
    }
    Some(o)
}

fn parse_v6(d: &[u8]) -> Option<IpInfo> {
    if d.len() < 40 {
        return None;
    }
    let len = 40 + u16::from_be_bytes([d[4], d[5]]) as usize;
    if len > d.len() {
        return None;
    }
    let mut o = IpInfo {
        v6: true,
        protocol: d[6],
        len,
        ..Default::default()
    };
    o.src.copy_from_slice(&d[8..24]);
    o.dst.copy_from_slice(&d[24..40]);
    o.ports = ports_of(d[6], &d[40..len]);
    Some(o)
}

/// Strict: the version, the lengths and (IPv4) the header checksum must agree.
pub fn parse_ip(d: &[u8]) -> Option<IpInfo> {
    match d.first()? >> 4 {
        4 => parse_v4(d),
        6 => parse_v6(d),
        _ => None,
    }
}

/// RFC 768 check of an IPv4 UDP datagram: `Some(true)` holds, `Some(false)` fails, `None` when there is nothing to check.
pub fn udp_checksum_ok(ip: &[u8], info: &IpInfo) -> Option<bool> {
    if info.protocol != PROTO_UDP || info.v6 || ip.len() < info.len || info.len < 20 {
        return None;
    }
    let ihl = (ip[0] & 15) as usize * 4;
    if u16::from_be_bytes([ip[6], ip[7]]) & 0x3FFF != 0 || info.len < ihl + 8 {
        return None;
    }
    let udp = &ip[ihl..info.len];
    if udp[6] == 0 && udp[7] == 0 {
        return None;
    }
    let ulen = u16::from_be_bytes([udp[4], udp[5]]) as usize;
    if ulen < 8 || ulen > udp.len() {
        return None;
    }
    let mut s = Vec::with_capacity(12 + ulen);
    s.extend_from_slice(&ip[12..20]);
    s.extend_from_slice(&[0, PROTO_UDP, (ulen >> 8) as u8, ulen as u8]);
    s.extend_from_slice(&udp[..ulen]);
    Some(inet_checksum(&s) == 0)
}

/// Every IPv4 packet that validates at some byte offset: the fallback when the encapsulation is unknown.
pub fn blind_ipv4_search(d: &[u8]) -> Vec<(usize, IpInfo)> {
    let mut out = Vec::new();
    let mut i = 0;
    while i + 20 <= d.len() {
        if d[i] >> 4 == 4
            && d[i] & 15 >= 5
            && let Some(info) = parse_v4(&d[i..])
        {
            out.push((i, info));
            i += info.len.max(20);
            continue;
        }
        i += 1;
    }
    out
}

pub fn addr_string(a: &[u8; 16], v6: bool) -> String {
    if !v6 {
        return format!("{}.{}.{}.{}", a[0], a[1], a[2], a[3]);
    }
    (0..8)
        .map(|i| format!("{:x}", (a[2 * i] as u16) << 8 | a[2 * i + 1] as u16))
        .collect::<Vec<_>>()
        .join(":")
}

pub fn protocol_name(p: u8) -> &'static str {
    match p {
        PROTO_TCP => "TCP",
        PROTO_UDP => "UDP",
        PROTO_ICMP => "ICMP",
        PROTO_ICMPV6 => "ICMPv6",
        2 => "IGMP",
        47 => "GRE",
        50 => "ESP",
        51 => "AH",
        89 => "OSPF",
        132 => "SCTP",
        _ => "other",
    }
}

/// An IPv4 packet cut into fragments of at most `mtu` bytes.
pub fn fragment_ipv4(d: &[u8], mtu: usize) -> Vec<Vec<u8>> {
    let mut out = Vec::new();
    if d.len() < 20 || mtu < 28 {
        return out;
    }
    let body = d.len() - 20;
    let step = (mtu - 20) / 8 * 8;
    let mut off = 0;
    while off < body {
        let take = step.min(body - off);
        let more = off + take < body;
        let mut h = d[..20].to_vec();
        let fo = (off / 8) as u16 | if more { 0x2000 } else { 0 };
        h[2..4].copy_from_slice(&((20 + take) as u16).to_be_bytes());
        h[6..8].copy_from_slice(&fo.to_be_bytes());
        h[10] = 0;
        h[11] = 0;
        let c = inet_checksum(&h);
        h[10..12].copy_from_slice(&c.to_be_bytes());
        h.extend_from_slice(&d[20 + off..20 + off + take]);
        out.push(h);
        off += take;
    }
    out
}

static CRC32_TABLE: std::sync::LazyLock<[u32; 256]> = std::sync::LazyLock::new(|| {
    let mut a = [0u32; 256];
    for (v, e) in a.iter_mut().enumerate() {
        let mut c = (v as u32) << 24;
        for _ in 0..8 {
            c = if c & 0x8000_0000 != 0 {
                (c << 1) ^ 0x04C1_1DB7
            } else {
                c << 1
            };
        }
        *e = c;
    }
    a
});

/// CRC-32, polynomial 04C11DB7, MSB first, no final XOR.
pub fn crc32_msb(p: &[u8], init: u32) -> u32 {
    let t = &*CRC32_TABLE;
    let mut c = init;
    for &b in p {
        c = (c << 8) ^ t[((c >> 24) as u8 ^ b) as usize];
    }
    c
}

/// The CRC-32 of MPEG-2 sections, GSE and ULE.
pub fn crc32_mpeg2(p: &[u8]) -> u32 {
    crc32_msb(p, 0xFFFF_FFFF)
}

// ------------------------------------------------------------------ fragments
const MAX_AGE: u64 = 4096;
const MAX_PENDING: usize = 64;

struct Pending {
    src: [u8; 4],
    dst: [u8; 4],
    proto: u8,
    id: u16,
    header: Vec<u8>,
    pieces: Vec<(usize, Vec<u8>)>,
    bytes: usize,
    end: Option<usize>,
    touched: u64,
}

/// IPv4 fragments back to whole datagrams (any order, bounded memory).
#[derive(Default)]
pub struct Reassembler {
    pending: Vec<Pending>,
    packets: u64,
    pub fragments: u64,
    pub reassembled: u64,
    pub dropped: u64,
}

// ------------------------------------------------------------------ statistics
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct FlowKey {
    pub v6: bool,
    pub src: [u8; 16],
    pub dst: [u8; 16],
    pub protocol: u8,
    pub sport: u16,
    pub dport: u16,
}

#[derive(Clone, Debug, Default)]
pub struct Flow {
    pub packets: u64,
    pub bytes: u64,
    pub udp_checked: u64,
    pub udp_bad: u64,
}

impl Flow {
    /// Headers good but the UDP checksum fails: changed in transit (encrypted).
    pub fn encrypted(&self) -> bool {
        self.udp_checked >= 8 && self.udp_bad as f64 >= 0.95 * self.udp_checked as f64
    }
}

const MAX_FLOWS: usize = 4096;

/// Counts of IP packets by protocol, port and flow (never their payload).
#[derive(Default)]
pub struct IpStats {
    pub packets: u64,
    pub bytes: u64,
    pub ipv4: u64,
    pub ipv6: u64,
    pub protocols: BTreeMap<u8, u64>,
    pub udp_ports: BTreeMap<u16, u64>,
    pub tcp_ports: BTreeMap<u16, u64>,
    flows: HashMap<FlowKey, Flow>,
}

// ------------------------------------------------------------------ BB frames to IP
/// The whole path from DVB-S2 generic-stream BB frames to whole IP packets: GSE (any variant) or GSE-HEM, IPv4
/// reassembly and the statistics. Transport stream frames (TS/GS = 3) are ignored here.
#[derive(Default)]
pub struct BbIp {
    pub gse: gse::GseIp,
    pub hem: gse::HemDeframer,
    pub frag: Reassembler,
    pub stats: IpStats,
    pub frames: u64,
    found: Vec<gse::IpPacket>,
    hem_buf: Vec<u8>,
}

// ------------------------------------------------------------------ sections, MPE, ULE
const MAX_SECTION: usize = 4096 + 3;

fn section_length(s: &[u8]) -> usize {
    ((s[1] as usize & 15) << 8) | s[2] as usize
}

/// PSI/private sections back together from TS payloads, per PID.
#[derive(Default)]
pub struct SectionAssembler {
    partial: HashMap<u16, Vec<u8>>,
}

/// The payload of a TS packet worth looking at: (pid, pusi, payload). Errored, scrambled, SI and null packets give `None`.
fn ts_payload(p: &[u8; 188]) -> Option<(u16, bool, &[u8])> {
    let pid = ((p[1] as u16 & 0x1F) << 8) | p[2] as u16;
    if p[0] != 0x47 || p[1] & 0x80 != 0 || pid < 0x20 || pid == 0x1FFF {
        return None;
    }
    let afc = (p[3] >> 4) & 3;
    if p[3] >> 6 != 0 || afc & 1 == 0 {
        return None;
    }
    let at = 4 + if afc & 2 != 0 { 1 + p[4] as usize } else { 0 };
    if at >= 188 {
        return None;
    }
    Some((pid, p[1] & 0x40 != 0, &p[at..]))
}

#[derive(Clone, Debug, Default)]
pub struct MpeStats {
    pub pids: BTreeMap<u16, u64>,
    pub datagrams: u64,
    pub bad_sections: u64,
    pub skipped: u64,
}

/// Multiprotocol Encapsulation (EN 301 192): sections with table_id 0x3E, found on any PID that carries one (a PES start
/// rules a PID out); the IP datagram of each (also behind LLC/SNAP). Sections with a bad CRC are dropped; scrambled
/// payloads are skipped, never decoded. Used by HimawariCast and GeoNetCast-style services.
#[derive(Default)]
pub struct MpeExtractor {
    sections: SectionAssembler,
    not_mpe: HashMap<u16, ()>,
    pub stats: MpeStats,
}

/// An MPE section carrying one datagram for `mac`.
pub fn build_mpe_section(mac: [u8; 6], dg: &[u8]) -> Vec<u8> {
    let len = 9 + dg.len() + 4;
    let mut s = vec![
        0x3E,
        0xB0 | ((len >> 8) & 15) as u8,
        len as u8,
        mac[5],
        mac[4],
        0xC1,
        0,
        0,
        mac[3],
        mac[2],
        mac[1],
        mac[0],
    ];
    s.extend_from_slice(dg);
    let c = crc32_mpeg2(&s);
    s.extend_from_slice(&c.to_be_bytes());
    s
}

/// A section as 188-byte TS packets (pointer field 0, 0xFF stuffing).
pub fn packetize_section(pid: u16, cc: &mut u8, sec: &[u8]) -> Vec<[u8; 188]> {
    let mut data = vec![0u8];
    data.extend_from_slice(sec);
    let mut out = Vec::new();
    for (k, chunk) in data.chunks(184).enumerate() {
        let mut p = [0xFFu8; 188];
        p[0] = 0x47;
        p[1] = if k == 0 { 0x40 } else { 0 } | ((pid >> 8) & 0x1F) as u8;
        p[2] = pid as u8;
        p[3] = 0x10 | (*cc & 15);
        *cc = (*cc + 1) & 15;
        p[4..4 + chunk.len()].copy_from_slice(chunk);
        out.push(p);
    }
    out
}

#[derive(Clone, Debug, Default)]
pub struct UleStats {
    pub pids: BTreeMap<u16, u64>,
    pub sndus: u64,
    pub bad_crc: u64,
    pub other: u64,
    pub ip_datagrams: u64,
}

#[derive(Default)]
struct UlePid {
    buf: Vec<u8>,
    synced: bool,
    good: u32,
    accepted: bool,
    miss: u32,
    cc: Option<u8>,
    blocked: bool,
    tries: u32,
}

/// Unidirectional Lightweight Encapsulation (RFC 4326): SNDUs in TS payloads, CRC-32 checked. A PID is taken up after
/// three good SNDUs that carry IP.
#[derive(Default)]
pub struct UleExtractor {
    pids: HashMap<u16, UlePid>,
    pub stats: UleStats,
}

/// A ULE SNDU; `npa` `None`: D = 1, no destination address.
pub fn build_ule_sndu(ty: u16, pdu: &[u8], npa: Option<[u8; 6]>) -> Vec<u8> {
    let len = 2 + if npa.is_some() { 6 } else { 0 } + pdu.len() + 4;
    let mut s = vec![
        if npa.is_none() { 0x80 } else { 0 } | ((len >> 8) & 0x7F) as u8,
        len as u8,
        (ty >> 8) as u8,
        ty as u8,
    ];
    if let Some(n) = npa {
        s.extend_from_slice(&n);
    }
    s.extend_from_slice(pdu);
    let c = crc32_mpeg2(&s);
    s.extend_from_slice(&c.to_be_bytes());
    s
}

mod reassembler;
mod ule_extractor;
pub use reassembler::*;
pub use ule_extractor::*;

#[cfg(test)]
mod tests;
