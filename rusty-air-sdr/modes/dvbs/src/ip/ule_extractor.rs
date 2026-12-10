// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Ported from `core/src/dvbs/dvbs_ip.cpp`, which was adapted from DecSAT by Arclamp (CasualArclamp),
// <https://github.com/CasualArclamp/DecSAT>, GPL-3.0-or-later (crates decsat-gse and decsat-ip); see THIRD_PARTY.md.

use super::*;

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

    pub(super) fn extract(stats: &mut UleStats, pid: u16, st: &mut UlePid, out: &mut Vec<Vec<u8>>) {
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

    pub(super) fn parse(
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
