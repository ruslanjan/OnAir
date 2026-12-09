// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Ported from `core/src/dvbs/dvbs_ip.cpp`, which was adapted from DecSAT by Arclamp (CasualArclamp),
// <https://github.com/CasualArclamp/DecSAT>, GPL-3.0-or-later (crates decsat-gse and decsat-ip); see THIRD_PARTY.md.

use super::*;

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

    pub(super) fn complete(p: &mut Pending) -> Option<Vec<u8>> {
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

    pub(super) fn section(&mut self, pid: u16, s: &[u8], out: &mut Vec<Vec<u8>>) {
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
