// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The tracker: DNP3 link frames.

use super::*;

impl Tracker {
    pub(super) fn add_dnp(&mut self, f: &Frame, m: &mut Message) {
        let b = &f.bytes;
        let t = f.time_sec;
        let (len, ctrl, dst, src) = (b[2] as usize, b[3] as i32, le16(&b[4..]), le16(&b[6..]));
        let from_master = ctrl & 0x80 != 0;
        let prm = ctrl & 0x40 != 0;
        let lfc = ctrl & 0x0F;
        m.from = format!(
            "{} {src}",
            if from_master { "master" } else { "outstation" }
        );
        m.to = if dnp_broadcast(dst) {
            "all (broadcast)".into()
        } else {
            format!(
                "{} {dst}",
                if from_master { "outstation" } else { "master" }
            )
        };
        if !dnp_broadcast(dst) {
            let dd = self.device(
                Proto::Dnp3,
                dst,
                if from_master { "outstation" } else { "master" },
                t,
            );
            if !dd.peers.contains(&src) && dd.peers.len() < 64 {
                dd.peers.push(src);
            }
        }
        let ds = self.device(
            Proto::Dnp3,
            src,
            if from_master { "master" } else { "outstation" },
            t,
        );
        if !ds.peers.contains(&dst) && ds.peers.len() < 64 {
            ds.peers.push(dst);
        }
        m.dir = if from_master { 1 } else { 2 };
        if !f.crc_ok {
            ds.crc_bad += 1;
            m.func = dnp_link_function_name(prm, lfc).into();
            m.summary = format!("CRC failed in data block {}: not decoded", f.bad_block);
            self.dnp_transport.remove(&(src, dst));
            return;
        }
        // the link layer: requests that want a link reply, and the replies
        if prm && matches!(lfc, 0 | 2 | 3 | 9) && self.dnp_link.len() < MAX_PENDING {
            self.dnp_link.insert(
                (src, dst),
                PendingDnp {
                    id: self.next_id,
                    t,
                },
            );
        }
        if !prm
            && let Some(p) = self.dnp_link.get(&(dst, src)).copied()
            && t - p.t < 5.0
        {
            m.pair = p.id;
            m.rtt_ms = (t - p.t) * 1000.0;
            self.dnp_link.remove(&(dst, src));
        }
        let user_data = prm && (lfc == 3 || lfc == 4) && len > 5;
        if !user_data {
            m.func = dnp_link_function_name(prm, lfc).into();
            m.summary = format!(
                "link layer{}{}",
                if prm && ctrl & 0x10 != 0 {
                    if ctrl & 0x20 != 0 {
                        ", FCB 1"
                    } else {
                        ", FCB 0"
                    }
                } else {
                    ""
                },
                if !prm && ctrl & 0x10 != 0 {
                    ", data flow control"
                } else {
                    ""
                }
            );
            return;
        }
        let mut ud = Vec::new();
        let (mut q, mut left) = (10, len - 5);
        while left > 0 && q < b.len() {
            let k = left.min(16).min(b.len() - q);
            ud.extend_from_slice(&b[q..q + k]);
            q += k + 2;
            left -= left.min(16);
        }
        if ud.is_empty() {
            m.func = "transport segment".into();
            m.summary = "empty".into();
            return;
        }
        let th = ud[0] as i32;
        let seq = th & 0x3F;
        let (fin, fir) = (th & 0x80 != 0, th & 0x40 != 0);
        let key = (src, dst);
        if fir {
            if self.dnp_transport.len() < MAX_PENDING || self.dnp_transport.contains_key(&key) {
                self.dnp_transport.insert(key, ud[1..].to_vec());
                self.dnp_tseq.insert(key, seq);
            }
        } else if self.dnp_transport.contains_key(&key)
            && ((self.dnp_tseq.get(&key).copied().unwrap_or(-9) + 1) & 0x3F) == seq
        {
            let v = self.dnp_transport.get_mut(&key).expect("checked");
            v.extend_from_slice(&ud[1..]);
            self.dnp_tseq.insert(key, seq);
            if v.len() > 4096 {
                self.dnp_transport.remove(&key);
                m.func = "transport segment".into();
                m.summary = "application fragment over 4096 bytes: dropped".into();
                return;
            }
        } else {
            self.dnp_transport.remove(&key);
            m.func = "transport segment".into();
            m.summary = format!("segment {seq} without its first segment: the fragment is dropped");
            return;
        }
        if !fin {
            m.func = "transport segment".into();
            m.summary = format!(
                "segment {seq}{}, {} bytes of the application fragment so far",
                if fir { " (first)" } else { "" },
                self.dnp_transport.get(&key).map_or(0, |v| v.len())
            );
            return;
        }
        let app = self.dnp_transport.remove(&key).unwrap_or_default();
        self.dnp_app(&app, src, dst, from_master, m);
    }
}
