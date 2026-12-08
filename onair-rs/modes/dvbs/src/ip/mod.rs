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

/// The UDP payload of a whole (unfragmented) UDP datagram: (source port, destination port, payload).
pub fn udp_payload<'a>(ip: &'a [u8], info: &IpInfo) -> Option<(u16, u16, &'a [u8])> {
    if info.protocol != PROTO_UDP || ip.len() < info.len {
        return None;
    }
    let hdr = if info.v6 {
        40
    } else {
        if u16::from_be_bytes([ip[6], ip[7]]) & 0x3FFF != 0 {
            return None;
        }
        (ip[0] & 15) as usize * 4
    };
    let udp = ip.get(hdr..info.len)?;
    if udp.len() < 8 {
        return None;
    }
    let ulen = u16::from_be_bytes([udp[4], udp[5]]) as usize;
    if ulen < 8 || ulen > udp.len() {
        return None;
    }
    Some((
        u16::from_be_bytes([udp[0], udp[1]]),
        u16::from_be_bytes([udp[2], udp[3]]),
        &udp[8..ulen],
    ))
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

/// An IPv4 UDP datagram (for test signals).
pub fn build_udp_v4(
    src: [u8; 4],
    dst: [u8; 4],
    sport: u16,
    dport: u16,
    payload: &[u8],
    with_checksum: bool,
) -> Vec<u8> {
    let len = 28 + payload.len();
    let mut p = vec![0u8; len];
    p[0] = 0x45;
    p[2..4].copy_from_slice(&(len as u16).to_be_bytes());
    p[8] = 64;
    p[9] = PROTO_UDP;
    p[12..16].copy_from_slice(&src);
    p[16..20].copy_from_slice(&dst);
    let c = inet_checksum(&p[..20]);
    p[10..12].copy_from_slice(&c.to_be_bytes());
    p[20..22].copy_from_slice(&sport.to_be_bytes());
    p[22..24].copy_from_slice(&dport.to_be_bytes());
    let ulen = 8 + payload.len();
    p[24..26].copy_from_slice(&(ulen as u16).to_be_bytes());
    p[28..].copy_from_slice(payload);
    if with_checksum {
        let mut s = Vec::with_capacity(12 + ulen);
        s.extend_from_slice(&p[12..20]);
        s.extend_from_slice(&[0, PROTO_UDP, (ulen >> 8) as u8, ulen as u8]);
        s.extend_from_slice(&p[20..]);
        let mut u = inet_checksum(&s);
        if u == 0 {
            u = 0xFFFF;
        }
        p[26..28].copy_from_slice(&u.to_be_bytes());
    }
    p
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

impl Reassembler {
    /// The packet to use (the same bytes, or a reassembled datagram); `None` while a datagram is incomplete.
    pub fn push(&mut self, ip: &[u8], info: &IpInfo) -> Option<Vec<u8>> {
        self.packets += 1;
        let ip = ip.get(..info.len)?;
        if ip.len() < 20 || ip[0] >> 4 != 4 {
            return Some(ip.to_vec());
        }
        let fo = u16::from_be_bytes([ip[6], ip[7]]);
        let more = fo & 0x2000 != 0;
        let offset = (fo & 0x1FFF) as usize * 8;
        if !more && offset == 0 {
            return Some(ip.to_vec());
        }
        self.fragments += 1;
        let ihl = (ip[0] & 15) as usize * 4;
        if ip.len() < ihl {
            return None;
        }
        let data = &ip[ihl..];
        let (s, d) = (
            [ip[12], ip[13], ip[14], ip[15]],
            [ip[16], ip[17], ip[18], ip[19]],
        );
        let id = u16::from_be_bytes([ip[4], ip[5]]);
        let now = self.packets;
        let before = self.pending.len();
        self.pending.retain(|p| now - p.touched <= MAX_AGE);
        self.dropped += (before - self.pending.len()) as u64;
        if offset + data.len() > 65535 {
            return None;
        }
        let i = match self
            .pending
            .iter()
            .position(|p| p.src == s && p.dst == d && p.proto == ip[9] && p.id == id)
        {
            Some(i) => i,
            None => {
                if self.pending.len() >= MAX_PENDING
                    && let Some(o) =
                        (0..self.pending.len()).min_by_key(|&k| self.pending[k].touched)
                {
                    self.pending.remove(o);
                    self.dropped += 1;
                }
                self.pending.push(Pending {
                    src: s,
                    dst: d,
                    proto: ip[9],
                    id,
                    header: Vec::new(),
                    pieces: Vec::new(),
                    bytes: 0,
                    end: None,
                    touched: now,
                });
                self.pending.len() - 1
            }
        };
        let p = &mut self.pending[i];
        p.touched = now;
        if p.bytes + data.len() > 2 * 65535 {
            // repeated fragments: give the datagram up
            self.pending.remove(i);
            self.dropped += 1;
            return None;
        }
        if offset == 0 {
            p.header = ip[..ihl].to_vec();
        }
        if !more {
            p.end = Some(offset + data.len());
        }
        p.bytes += data.len();
        p.pieces.push((offset, data.to_vec()));
        let payload = Self::complete(p)?;
        let mut h = std::mem::take(&mut p.header);
        self.pending.remove(i);
        let total = h.len() + payload.len();
        if total > 65535 {
            self.dropped += 1;
            return None;
        }
        h[2..4].copy_from_slice(&(total as u16).to_be_bytes());
        h[6] = 0;
        h[7] = 0;
        h[10] = 0;
        h[11] = 0;
        let c = inet_checksum(&h);
        h[10..12].copy_from_slice(&c.to_be_bytes());
        h.extend_from_slice(&payload);
        self.reassembled += 1;
        Some(h)
    }

    fn complete(p: &mut Pending) -> Option<Vec<u8>> {
        let end = p.end?;
        if p.header.is_empty() {
            return None;
        }
        p.pieces.sort_by_key(|a| a.0);
        let mut have = 0;
        for (o, d) in &p.pieces {
            if *o > have {
                return None;
            }
            have = have.max(o + d.len());
        }
        if have < end {
            return None;
        }
        let mut payload = vec![0u8; end];
        for (o, d) in &p.pieces {
            if *o < end {
                let n = d.len().min(end - o);
                payload[*o..o + n].copy_from_slice(&d[..n]);
            }
        }
        Some(payload)
    }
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

impl IpStats {
    /// Count one packet (a whole IP packet starting at `ip[0]`).
    pub fn push(&mut self, ip: &[u8]) {
        if let Some(info) = parse_ip(ip) {
            self.add(&info, udp_checksum_ok(ip, &info));
        }
    }

    pub fn add(&mut self, p: &IpInfo, udp_ok: Option<bool>) {
        self.packets += 1;
        self.bytes += p.len as u64;
        if p.v6 {
            self.ipv6 += 1;
        } else {
            self.ipv4 += 1;
        }
        if self.protocols.len() < 256 {
            *self.protocols.entry(p.protocol).or_default() += 1;
        }
        let (sport, dport) = p.ports.unwrap_or((0, 0));
        if p.ports.is_some() {
            let m = if p.protocol == PROTO_UDP {
                &mut self.udp_ports
            } else {
                &mut self.tcp_ports
            };
            if m.len() < 4096 || m.contains_key(&dport) {
                *m.entry(dport).or_default() += 1;
            }
        }
        let k = FlowKey {
            v6: p.v6,
            src: p.src,
            dst: p.dst,
            protocol: p.protocol,
            sport,
            dport,
        };
        if self.flows.len() >= MAX_FLOWS && !self.flows.contains_key(&k) {
            // make room: drop the smallest quarter
            let mut v: Vec<(u64, FlowKey)> =
                self.flows.iter().map(|(k, f)| (f.bytes, *k)).collect();
            v.sort();
            for (_, k) in v.iter().take(MAX_FLOWS / 4) {
                self.flows.remove(k);
            }
        }
        let f = self.flows.entry(k).or_default();
        f.packets += 1;
        f.bytes += p.len as u64;
        if let Some(ok) = udp_ok {
            f.udp_checked += 1;
            if !ok {
                f.udp_bad += 1;
            }
        }
    }

    /// The largest flows, by bytes.
    pub fn top_flows(&self, n: usize) -> Vec<(FlowKey, Flow)> {
        let mut v: Vec<(FlowKey, Flow)> = self.flows.iter().map(|(k, f)| (*k, f.clone())).collect();
        v.sort_by(|a, b| b.1.bytes.cmp(&a.1.bytes).then(a.0.cmp(&b.0)));
        v.truncate(n);
        v
    }

    pub fn flow_count(&self) -> usize {
        self.flows.len()
    }

    pub fn encrypted_flows(&self) -> usize {
        self.flows.values().filter(|f| f.encrypted()).count()
    }

    /// "1234 (IPv4 1200, IPv6 34), 12 flows".
    pub fn summary(&self) -> String {
        let mut s = format!(
            "{} (IPv4 {}, IPv6 {}), {} flows",
            self.packets,
            self.ipv4,
            self.ipv6,
            self.flows.len()
        );
        let e = self.encrypted_flows();
        if e > 0 {
            s += &format!(", {e} encrypted");
        }
        s
    }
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

impl BbIp {
    pub fn new() -> Self {
        Self::default()
    }

    /// One good BB frame; whole IP packets go to `out`.
    pub fn frame(&mut self, f: &crate::demod::BbFrame, out: &mut Vec<Vec<u8>>) {
        let h = &f.header;
        if h.ts_gs == 3 {
            return;
        }
        self.frames += 1;
        self.found.clear();
        if h.ts_gs == 2 || h.hem {
            self.hem_buf.clear();
            self.hem
                .data_field(f.data_field(), h.syncd, &mut self.hem_buf);
            let b = std::mem::take(&mut self.hem_buf);
            self.gse.data_field(&b, &mut self.found);
            self.hem_buf = b;
        } else {
            let end = (10 + h.dfl as usize / 8).min(f.bytes.len());
            self.gse.bbframe(&f.bytes[..end], &mut self.found);
        }
        for p in std::mem::take(&mut self.found) {
            if let Some(d) = self.frag.push(&p.data, &p.info) {
                self.stats.push(&d);
                out.push(d);
            }
        }
    }

    /// Frames were lost.
    pub fn discontinuity(&mut self) {
        self.gse.discontinuity();
        self.hem.discontinuity();
    }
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

impl SectionAssembler {
    pub fn feed(&mut self, pid: u16, pusi: bool, payload: &[u8], out: &mut Vec<Vec<u8>>) {
        let whole = |s: &[u8]| s.len() >= 3 && s.len() >= 3 + section_length(s);
        if pusi {
            let Some(&ptr) = payload.first() else { return };
            let ptr = ptr as usize;
            if 1 + ptr > payload.len() {
                self.partial.remove(&pid);
                return;
            }
            if let Some(mut s) = self.partial.remove(&pid) {
                s.extend_from_slice(&payload[1..1 + ptr]);
                if whole(&s) {
                    let l = 3 + section_length(&s);
                    s.truncate(l);
                    out.push(s);
                }
            }
            let mut rest = &payload[1 + ptr..];
            while !rest.is_empty() && rest[0] != 0xFF {
                if rest.len() < 3 {
                    self.partial.insert(pid, rest.to_vec());
                    return;
                }
                let len = 3 + section_length(rest);
                if rest.len() >= len {
                    out.push(rest[..len].to_vec());
                    rest = &rest[len..];
                } else {
                    self.partial.insert(pid, rest.to_vec());
                    return;
                }
            }
        } else {
            let Some(mut s) = self.partial.remove(&pid) else {
                return;
            };
            s.extend_from_slice(payload);
            if whole(&s) {
                let l = 3 + section_length(&s);
                s.truncate(l);
                out.push(s);
            } else if s.len() < MAX_SECTION && self.partial.len() < 512 {
                self.partial.insert(pid, s);
            }
        }
    }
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

impl MpeExtractor {
    pub fn new() -> Self {
        Self::default()
    }

    /// One TS packet; IP datagrams it completes go to `out`.
    pub fn packet(&mut self, p: &[u8; 188], out: &mut Vec<Vec<u8>>) {
        let Some((pid, pusi, payload)) = ts_payload(p) else {
            return;
        };
        if self.not_mpe.contains_key(&pid) {
            return;
        }
        if !self.stats.pids.contains_key(&pid) {
            if !pusi {
                return;
            }
            if payload.len() >= 3 && payload[..3] == [0, 0, 1] {
                if self.not_mpe.len() < 8192 {
                    self.not_mpe.insert(pid, ());
                }
                return;
            }
            let ptr = payload[0] as usize;
            if 1 + ptr >= payload.len() || payload[1 + ptr] != 0x3E {
                return;
            }
            self.stats.pids.insert(pid, 0);
        }
        let mut done = Vec::new();
        self.sections.feed(pid, pusi, payload, &mut done);
        for s in done {
            self.section(pid, &s, out);
        }
    }

    fn section(&mut self, pid: u16, s: &[u8], out: &mut Vec<Vec<u8>>) {
        if s.len() < 16 || s[0] != 0x3E {
            return;
        }
        let syntax = s[1] & 0x80 != 0;
        if syntax && crc32_mpeg2(s) != 0 {
            self.stats.bad_sections += 1;
            return;
        }
        let scrambled = (s[5] >> 4) & 3 != 0;
        let llc_snap = s[5] & 2 != 0;
        if scrambled || s[6] != 0 || s[7] != 0 {
            self.stats.skipped += 1;
            return;
        }
        let mut d = &s[12..s.len() - 4];
        if llc_snap {
            if d.len() < 8 || d[0] != 0xAA || d[1] != 0xAA || d[2] != 3 {
                return;
            }
            let et = u16::from_be_bytes([d[6], d[7]]);
            if et != 0x0800 && et != 0x86DD {
                return;
            }
            d = &d[8..];
        }
        if let Some(info) = parse_ip(d) {
            self.stats.datagrams += 1;
            *self.stats.pids.entry(pid).or_default() += 1;
            out.push(d[..info.len].to_vec());
        }
    }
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

impl UleExtractor {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn packet(&mut self, p: &[u8; 188], out: &mut Vec<Vec<u8>>) {
        let Some((pid, pusi, payload)) = ts_payload(p) else {
            return;
        };
        if self.pids.len() > 64 && !self.pids.contains_key(&pid) {
            return;
        }
        let st = self.pids.entry(pid).or_default();
        if st.blocked {
            return;
        }
        if !st.accepted && pusi && payload.len() >= 4 && payload[1..4] == [0, 0, 1] {
            st.blocked = true;
            return;
        }
        if !st.accepted && st.miss + st.tries > 40 {
            st.blocked = true;
            return;
        }
        let cc = p[3] & 15;
        if let Some(last) = st.cc
            && cc != (last + 1) & 15
            && cc != last
        {
            st.buf.clear();
            st.synced = false;
        }
        st.cc = Some(cc);
        Self::parse(&mut self.stats, pid, st, pusi, payload, out);
    }

    fn extract(stats: &mut UleStats, pid: u16, st: &mut UlePid, out: &mut Vec<Vec<u8>>) {
        let mut at = 0;
        while st.buf.len() - at >= 2 {
            let b = &st.buf[at..];
            if b[0] == 0xFF && b[1] == 0xFF {
                st.buf.clear();
                return;
            }
            let d = b[0] & 0x80 != 0;
            let len = ((b[0] as usize & 0x7F) << 8) | b[1] as usize;
            if len < 6 {
                st.buf.clear();
                st.synced = false;
                st.miss += 1;
                return;
            }
            if b.len() < 2 + len {
                break;
            }
            if !st.accepted {
                st.tries += 1;
            }
            let ty = u16::from_be_bytes([b[2], b[3]]);
            let hdr = 4 + if d { 0 } else { 6 };
            stats.sndus += 1;
            if crc32_mpeg2(&b[..2 + len]) != 0 {
                stats.bad_crc += 1;
                st.buf.clear();
                st.synced = false;
                return;
            }
            if 2 + len >= hdr + 4 {
                let mut pdu = &b[hdr..2 + len - 4];
                let mut info = None;
                if ty == 0x0800 || ty == 0x86DD {
                    info = parse_ip(pdu);
                } else if ty == 0x0001 && pdu.len() > 14 {
                    let et = u16::from_be_bytes([pdu[12], pdu[13]]);
                    if et == 0x0800 || et == 0x86DD {
                        info = parse_ip(&pdu[14..]);
                        if info.is_some() {
                            pdu = &pdu[14..];
                        }
                    }
                }
                if let Some(info) = info {
                    st.good += 1;
                    if !st.accepted && st.good >= 3 {
                        st.accepted = true;
                        stats.pids.insert(pid, 0);
                    }
                    if st.accepted {
                        *stats.pids.entry(pid).or_default() += 1;
                        stats.ip_datagrams += 1;
                        out.push(pdu[..info.len].to_vec());
                    }
                } else {
                    stats.other += 1;
                }
            }
            at += 2 + len;
        }
        st.buf.drain(..at);
        if st.buf.len() > 40000 {
            st.buf.clear();
            st.synced = false;
        }
    }

    fn parse(
        stats: &mut UleStats,
        pid: u16,
        st: &mut UlePid,
        pusi: bool,
        payload: &[u8],
        out: &mut Vec<Vec<u8>>,
    ) {
        if pusi {
            let Some(&pp) = payload.first() else { return };
            let pp = pp as usize;
            if 1 + pp > payload.len() {
                st.buf.clear();
                st.synced = false;
                return;
            }
            if st.synced && pp > 0 {
                st.buf.extend_from_slice(&payload[1..1 + pp]);
                Self::extract(stats, pid, st, out);
            }
            st.buf.clear();
            st.buf.extend_from_slice(&payload[1 + pp..]);
            st.synced = true;
            Self::extract(stats, pid, st, out);
        } else if st.synced {
            st.buf.extend_from_slice(payload);
            Self::extract(stats, pid, st, out);
        }
    }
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

/// SNDUs packed back to back into TS packets, the payload pointer at the first start in each packet.
pub fn packetize_ule(pid: u16, cc: &mut u8, sndus: &[Vec<u8>]) -> Vec<[u8; 188]> {
    let mut stream = Vec::new();
    let mut starts = Vec::new();
    for s in sndus {
        starts.push(stream.len());
        stream.extend_from_slice(s);
    }
    let mut out = Vec::new();
    let (mut si, mut off) = (0, 0);
    while off < stream.len() {
        let mut p = [0xFFu8; 188];
        while si < starts.len() && starts[si] < off {
            si += 1;
        }
        let start = si < starts.len() && starts[si] < off + 183;
        let cap = if start { 183 } else { 184 };
        let take = cap.min(stream.len() - off);
        p[0] = 0x47;
        p[1] = if start { 0x40 } else { 0 } | ((pid >> 8) & 0x1F) as u8;
        p[2] = pid as u8;
        p[3] = 0x10 | (*cc & 15);
        *cc = (*cc + 1) & 15;
        if start {
            p[4] = (starts[si] - off) as u8;
            p[5..5 + take].copy_from_slice(&stream[off..off + take]);
        } else {
            p[4..4 + take].copy_from_slice(&stream[off..off + take]);
        }
        off += take;
        out.push(p);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dg(n: usize, seed: u8) -> Vec<u8> {
        let payload: Vec<u8> = (0..n)
            .map(|i| (i as u8).wrapping_mul(31).wrapping_add(seed))
            .collect();
        build_udp_v4([10, 0, 0, 1], [239, 1, 2, 3], 5000, 6000, &payload, true)
    }

    #[test]
    fn udp_and_fragments() {
        let d = dg(3000, 7);
        let i = parse_ip(&d).unwrap();
        assert_eq!(udp_checksum_ok(&d, &i), Some(true));
        assert_eq!(udp_payload(&d, &i).unwrap().2.len(), 3000);
        let mut fr = fragment_ipv4(&d, 1000);
        fr.reverse();
        let mut r = Reassembler::default();
        let mut got = None;
        for f in &fr {
            let fi = parse_ip(f).unwrap();
            if let Some(x) = r.push(f, &fi) {
                got = Some(x);
            }
        }
        assert_eq!(got.unwrap(), d);
    }

    #[test]
    fn mpe_and_ule_round_trip() {
        let dgs: Vec<Vec<u8>> = (0..20).map(|k| dg(50 + 97 * k, k as u8)).collect();
        let mut cc = 0;
        let mut ts = Vec::new();
        for d in &dgs {
            ts.extend(packetize_section(
                0x123,
                &mut cc,
                &build_mpe_section([1, 2, 3, 4, 5, 6], d),
            ));
        }
        let mut m = MpeExtractor::new();
        let mut out = Vec::new();
        for p in &ts {
            m.packet(p, &mut out);
        }
        assert_eq!(out, dgs);
        let sndus: Vec<Vec<u8>> = dgs
            .iter()
            .map(|d| build_ule_sndu(0x0800, d, None))
            .collect();
        let mut cc = 0;
        let ts = packetize_ule(0x200, &mut cc, &sndus);
        let mut u = UleExtractor::new();
        let mut out = Vec::new();
        for p in &ts {
            u.packet(p, &mut out);
        }
        assert_eq!(out, dgs[2..].to_vec());
    }
}
