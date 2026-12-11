// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl RouteReceiver {
    pub fn clear(&mut self) {
        self.open.clear();
        self.open_bytes = 0;
    }

    pub fn open_bytes(&self) -> usize {
        self.open_bytes
    }

    pub(super) fn drop_key(&mut self, k: (u32, u32)) -> Option<Open> {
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

    pub(super) fn handle_sls(&mut self, o: &RouteObject) {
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
