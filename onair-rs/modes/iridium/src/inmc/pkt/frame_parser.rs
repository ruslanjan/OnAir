// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Inmarsat-C TDM packets (port of inmc_pkt.cpp and inmc_egc.cpp): a decoded 640-byte frame -> bulletin board, signalling
// channel and EGC (SafetyNET / FleetNET) messages assembled across packets and frames, with the NAVAREA / METAREA, subject and
// warning number read from the text; and the builders of the test signal. The EGC address bytes are shown as hex, not decoded
// (their layout is not in a public specification).

use super::*;

pub fn build_bulletin_board(b: &BulletinBoard) -> Vec<u8> {
    let mut p = vec![0u8; 14];
    p[0] = 0x7d;
    p[1] = b.network_version;
    p[2..4].copy_from_slice(&b.frame_no.to_be_bytes());
    p[4] = b.signalling_channel << 2;
    p[5] = ((b.count / 2) & 15) << 4;
    p[6] = (b.channel_type << 5) | ((b.local & 7) << 2);
    p[7] = (b.sat << 6) | (b.les & 63);
    p[8] = b.status;
    p[9..11].copy_from_slice(&b.services.to_be_bytes());
    p[11] = b.random_interval;
    packet_check_set(&mut p);
    p
}

pub fn build_signalling(sv: u8, uplink_mhz: f64, slots: &[u8; 28]) -> Vec<u8> {
    let mut p = vec![0u8; 13];
    p[0] = 0x6c;
    p[1] = sv;
    let ch = ((uplink_mhz - 1626.5) / 0.0025).round() as i32 + 6000;
    p[2] = (ch >> 8) as u8;
    p[3] = ch as u8;
    for (i, &s) in slots.iter().enumerate() {
        p[4 + i / 4] |= (s & 3) << (6 - 2 * (i % 4));
    }
    packet_check_set(&mut p);
    p
}

pub fn build_egc(e: &EgcPacket) -> Vec<u8> {
    let al = address_length(e.service);
    let len = 8 + al + e.payload.len() + 2;
    let mut p = vec![0u8; len];
    p[0] = e.desc;
    p[1] = (len - 2) as u8;
    p[2] = e.service;
    p[3] = if e.continuation { 0x80 } else { 0 } | ((e.priority & 3) << 5) | (e.repetition & 31);
    p[4..6].copy_from_slice(&e.msg_id.to_be_bytes());
    p[6] = e.packet_no;
    p[7] = e.presentation;
    let na = al.min(e.address.len());
    p[8..8 + na].copy_from_slice(&e.address[..na]);
    p[8 + al..8 + al + e.payload.len()].copy_from_slice(&e.payload);
    packet_check_set(&mut p);
    p
}

pub(super) fn packet_length(f: &[u8], pos: usize, end: usize) -> Option<usize> {
    let d = f[pos];
    if d >> 7 == 0 {
        Some((d & 0x0f) as usize + 1)
    } else if d >> 6 == 2 && pos + 1 < end {
        Some(f[pos + 1] as usize + 2)
    } else {
        None
    }
}

impl FrameParser {
    pub fn reset(&mut self) {
        *self = FrameParser::default();
    }

    /// Parses one decoded frame; messages that became complete come back (one per broadcast). True in .0 when the frame starts
    /// with a good bulletin board.
    pub fn parse_frame(&mut self, f: &[u8]) -> (bool, Vec<Message>) {
        let mut done = Vec::new();
        let mut bb_first = false;
        let end = (FRAME_BYTES - 1).min(f.len());
        let mut pos = 0;
        while pos < end {
            let d = f[pos];
            if d == 0 {
                break;
            }
            let Some(len) = packet_length(f, pos, end).filter(|&l| l >= 3 && pos + l <= end) else {
                self.packets_bad += 1;
                *self.pkt_bad.entry(d).or_insert(0) += 1;
                break;
            };
            let p = &f[pos..pos + len];
            if !packet_check_ok(p) {
                self.packets_bad += 1;
                *self.pkt_bad.entry(d).or_insert(0) += 1;
                pos += len;
                continue;
            }
            self.packets_ok += 1;
            *self.pkt_ok.entry(d).or_insert(0) += 1;
            match d {
                0x7d if len >= 14 => {
                    if pos == 0 {
                        bb_first = true;
                    }
                    let n = &mut self.ncs;
                    n.valid = true;
                    n.network_version = p[1];
                    n.frame_no = u16::from_be_bytes([p[2], p[3]]) as u32;
                    n.signalling_channel = p[4] >> 2;
                    n.channel_type = p[6] >> 5;
                    n.channel_type_name = [
                        "Reserved",
                        "NCS",
                        "LES TDM",
                        "Joint NCS and TDM",
                        "Stand-by NCS",
                    ]
                    .get(n.channel_type as usize)
                    .copied()
                    .unwrap_or("Reserved");
                    n.sat = (p[7] >> 6) as i32;
                    n.les_id = (p[7] & 63) as i32;
                    let sn = [
                        "600 baud",
                        "operational",
                        "in service",
                        "clear",
                        "links open",
                    ];
                    n.status_text = (0..5)
                        .filter(|i| p[8] & (0x80 >> i) != 0)
                        .map(|i| sn[i])
                        .collect::<Vec<_>>()
                        .join(", ");
                    n.services = u16::from_be_bytes([p[9], p[10]]);
                    self.cur_frame = n.frame_no;
                }
                0x6c if len >= 13 => {
                    self.ncs.signalling_uplink_mhz =
                        (u16::from_be_bytes([p[2], p[3]]) as f64 - 6000.0) * 0.0025 + 1626.5;
                }
                0xb1 | 0xb2 if len >= 10 => {
                    if let Some(m) = self.egc(p) {
                        done.push(m);
                    }
                }
                0xbd if len >= 6 => {
                    let inner = p[2];
                    let il = if inner >> 7 == 0 {
                        (inner & 15) as usize + 1
                    } else if inner >> 6 == 2 {
                        p[3] as usize + 2
                    } else {
                        0
                    };
                    self.mfp = p[2..len - 2].to_vec();
                    self.mfp_total = il;
                }
                0xbe if len >= 4 && self.mfp_total > 0 => {
                    self.mfp.extend_from_slice(&p[2..len - 2]);
                    if self.mfp.len() > 4096 {
                        self.mfp.clear();
                        self.mfp_total = 0;
                    } else if self.mfp.len() + 2 >= self.mfp_total {
                        let mut m = std::mem::take(&mut self.mfp);
                        m.resize(self.mfp_total, 0);
                        self.mfp_total = 0;
                        // the assembled packet ends in its own two check bytes (its length counts them); they are not tested
                        if (m[0] == 0xb1 || m[0] == 0xb2)
                            && m.len() >= 10
                            && let Some(x) = self.egc(&m)
                        {
                            done.push(x);
                        }
                    }
                }
                _ => {}
            }
            pos += len;
        }
        (bb_first, done)
    }

    pub(super) fn egc(&mut self, p: &[u8]) -> Option<Message> {
        let len = p.len();
        let svc = p[2];
        let al = address_length(svc);
        let hdr = 8 + al;
        if hdr > len - 2 {
            return None;
        }
        let cont = p[3] & 0x80 != 0;
        let prio = (p[3] >> 5) & 3;
        let rep = p[3] & 31;
        let id = u16::from_be_bytes([p[4], p[5]]);
        let pno = p[6] as u32;
        let pres = p[7];
        let key = pno * 2 + (p[0] == 0xb2) as u32;
        let body = p[hdr..len - 2].to_vec();
        let si = match self
            .slots
            .iter()
            .position(|s| s.msg.id == id && s.msg.service == svc)
        {
            Some(i) => i,
            None => {
                if self.slots.len() >= MAX_SLOTS
                    && let Some((o, _)) = self.slots.iter().enumerate().min_by_key(|(_, s)| s.order)
                {
                    self.slots.remove(o);
                }
                self.message_count += 1;
                self.slots.push(Slot {
                    msg: Message {
                        id,
                        service: svc,
                        frame_no: self.cur_frame,
                        ..Default::default()
                    },
                    parts: BTreeMap::new(),
                    last_key: None,
                    pass_keys: Vec::new(),
                    counted: false,
                    order: 0,
                    reported: false,
                });
                self.slots.len() - 1
            }
        };
        self.order += 1;
        let order = self.order;
        let cur = self.cur_frame;
        let s = &mut self.slots[si];
        if pno == 1 && p[0] == 0xb1 {
            let differs = s.parts.get(&key).is_some_and(|q| *q != body);
            if differs {
                s.parts.clear();
                s.last_key = None;
                s.msg.complete = false;
                s.msg.seen = 0;
                s.msg.text.clear();
                s.pass_keys.clear();
                s.counted = false;
                s.reported = false;
                s.msg.frame_no = cur;
            } else if s.msg.complete {
                s.pass_keys.clear();
                s.counted = false;
                s.msg.frame_no = cur;
            }
        }
        s.order = order;
        s.msg.priority = prio;
        s.msg.repetition = rep;
        s.msg.presentation = pres;
        s.msg.area_hex = p[9..8 + al]
            .iter()
            .map(|b| format!("{b:02X}"))
            .collect::<Vec<_>>()
            .join(" ");
        s.msg.sat = (p[8] >> 6) as i32;
        s.msg.les_id = (p[8] & 63) as i32;
        if s.parts.len() < 256 || s.parts.contains_key(&key) {
            s.parts.insert(key, body);
        }
        if !cont {
            s.last_key = Some(s.last_key.map_or(key, |k| k.max(key)));
        }
        if !s.pass_keys.contains(&key) {
            s.pass_keys.push(key);
        }
        s.msg.packets = s.parts.len();
        let all: Vec<u8> = s.parts.values().flatten().copied().collect();
        s.msg.text = decode_text(pres, &all);
        s.msg.info = classify_egc(svc, prio, &s.msg.text);
        let done = s
            .last_key
            .is_some_and(|lk| (1..=lk / 2).all(|n| s.parts.keys().any(|q| q / 2 == n)));
        s.msg.complete = done;
        let mut out = None;
        if done && !s.counted && s.parts.keys().all(|q| s.pass_keys.contains(q)) {
            s.msg.seen += 1;
            s.counted = true;
        }
        if done && !s.reported {
            s.reported = true;
            out = Some(s.msg.clone());
        }
        out
    }

    /// newest first
    pub fn messages(&self) -> Vec<&Message> {
        let mut v: Vec<&Slot> = self.slots.iter().collect();
        v.sort_by_key(|s| std::cmp::Reverse(s.order));
        v.into_iter().map(|s| &s.msg).collect()
    }
}
