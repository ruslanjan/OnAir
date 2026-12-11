// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The decoding logic is adapted from nrsc5 (GPL-3.0, Theori, Clayton Smith and contributors, https://github.com/theori-io/nrsc5): the
// transfer frame and PDU parsing from src/frame.c, the SIS messages from src/pids.c, the ID3, SIG and LOT handling from src/output.c.
// Port of `core/src/hdr/hdr_l2.cpp`, `hdr_l2_aas.cpp` and the decoder half of `hdr_l2_enc.cpp`.

use super::*;

impl L2Decoder {
    pub(super) fn id3(&mut self, program: i32, buf: &[u8]) {
        if buf.len() < 10 || &buf[..5] != b"ID3\x03\x00" || buf[5] != 0 {
            return;
        }
        let total = (((buf[6] & 0x7F) as usize) << 21
            | ((buf[7] & 0x7F) as usize) << 14
            | ((buf[8] & 0x7F) as usize) << 7
            | (buf[9] & 0x7F) as usize)
            + 10;
        if total > buf.len() {
            return;
        }
        let before = self.prog(program).p.clone();
        let h = &mut self.prog(program).p;
        let mut off = 10;
        let text = |d: &[u8]| {
            if d.is_empty() {
                String::new()
            } else {
                text_enc(d[0] as i32, &d[1..])
            }
        };
        while off + 10 <= total {
            let tag = &buf[off..off + 4];
            let fl = (buf[off + 4] as usize) << 24
                | (buf[off + 5] as usize) << 16
                | (buf[off + 6] as usize) << 8
                | buf[off + 7] as usize;
            if fl > total - off - 10 {
                break;
            }
            let d = &buf[off + 10..off + 10 + fl];
            match tag {
                b"TIT2" => h.title = text(d),
                b"TPE1" => h.artist = text(d),
                b"TALB" => h.album = text(d),
                b"TCON" => h.genre = text(d),
                b"UFID" => {
                    if let Some(z) = d.iter().position(|&c| c == 0) {
                        h.ufid = latin1(&d[z + 1..]);
                    }
                }
                b"COMM" if fl >= 5 => {
                    let enc = d[0] as i32;
                    let mut z = 4;
                    if enc == 1 {
                        while z + 1 < fl && (d[z] != 0 || d[z + 1] != 0) {
                            z += 2;
                        }
                        z += 2;
                    } else {
                        while z < fl && d[z] != 0 {
                            z += 1;
                        }
                        z += 1;
                    }
                    if z <= fl {
                        h.comment = text_enc(enc, &d[z..]);
                    }
                }
                b"COMR" if fl >= 1 => {
                    // price, valid until (8 digits), contact URL, received as, seller, description
                    let enc = d[0] as i32;
                    let mut q = 1usize;
                    let field = |q: &mut usize, en: i32| -> String {
                        let s = *q;
                        if en == 1 {
                            while *q + 1 < fl && (d[*q] != 0 || d[*q + 1] != 0) {
                                *q += 2;
                            }
                            let r = ucs2(&d[s..*q]);
                            *q = (*q + 2).min(fl);
                            return r;
                        }
                        while *q < fl && d[*q] != 0 {
                            *q += 1;
                        }
                        let r = latin1(&d[s..*q]);
                        *q = (*q + 1).min(fl);
                        r
                    };
                    h.com_price = field(&mut q, 0);
                    if q + 8 <= fl {
                        let v = &d[q..q + 8];
                        h.com_valid = format!(
                            "{}-{}-{}",
                            latin1(&v[..4]),
                            latin1(&v[4..6]),
                            latin1(&v[6..8])
                        );
                        q += 8;
                    }
                    h.com_url = field(&mut q, 0);
                    if q < fl {
                        q += 1; // received as
                    }
                    h.com_seller = field(&mut q, enc);
                    h.com_desc = field(&mut q, enc);
                }
                b"XHDR" if fl >= 6 => {
                    h.xhdr_mime = u32::from_le_bytes([d[0], d[1], d[2], d[3]]);
                    let (param, ext) = (d[4], d[5] as usize);
                    if 6 + ext == fl {
                        if param == 0 && ext == 2 {
                            h.xhdr_lot = d[6] as i32 | (d[7] as i32) << 8;
                        } else if param == 1 && ext == 0 {
                            h.xhdr_lot = -1;
                        }
                    }
                }
                _ => {}
            }
            off += 10 + fl;
        }
        let first = h.psd_count == 0;
        h.psd_count += 1;
        let changed = h.title != before.title
            || h.artist != before.artist
            || h.album != before.album
            || h.genre != before.genre
            || h.xhdr_lot != before.xhdr_lot;
        let line = format!(
            "HD Radio: HD{} now playing: {}{}",
            program + 1,
            h.title,
            if h.artist.is_empty() {
                String::new()
            } else {
                format!(" / {}", h.artist)
            }
        );
        self.last_psd = self.now;
        if first {
            self.say(line);
        }
        if changed {
            self.event(L2Event::Psd(program));
        }
    }

    /// nrsc5 output.c parse_sig(): the station information guide.
    pub(super) fn sig(&mut self, buf: &[u8]) {
        self.last_data = self.now;
        if buf == self.sig_raw.as_slice() {
            return;
        }
        self.sig_raw = buf.to_vec();
        let mut svc: Vec<SigService> = Vec::new();
        let mut p = 0usize;
        let e = buf.len();
        while p < e {
            let t = buf[p];
            p += 1;
            if t & 0xF0 == 0x40 {
                if p + 3 > e {
                    break;
                }
                svc.push(SigService {
                    audio: t == 0x40,
                    number: buf[p] as i32 | (buf[p + 1] as i32) << 8,
                    name: String::new(),
                    comps: Vec::new(),
                });
                p += 3;
            } else if t & 0xF0 == 0x60 {
                if p >= e {
                    break;
                }
                let l = buf[p] as usize;
                p += 1;
                let Some(cur) = svc.last_mut() else { break };
                if l < 1 || p + (l - 1) > e {
                    break;
                }
                let q = &buf[p..p + l - 1];
                let u32at = |i: usize| u32::from_le_bytes([q[i], q[i + 1], q[i + 2], q[i + 3]]);
                if t == 0x69 && l >= 2 {
                    cur.name = latin1(&q[1..]);
                } else if t == 0x67 && l > 12 {
                    cur.comps.push(SigComp {
                        audio: false,
                        id: q[0] as i32,
                        port: q[1] as i32 | (q[2] as i32) << 8,
                        ctype: q[5] as i32,
                        mime: u32at(8),
                        sd_type: q[3] as i32 | (q[4] as i32) << 8,
                    });
                } else if t == 0x66 && l > 11 {
                    cur.comps.push(SigComp {
                        audio: true,
                        id: q[0] as i32,
                        port: q[1] as i32,
                        ctype: q[2] as i32,
                        mime: u32at(7),
                        sd_type: -1,
                    });
                }
                p += l - 1;
            } else {
                break;
            }
        }
        if svc.len() > 64 {
            svc.truncate(64);
        }
        for s in &svc {
            if !s.audio {
                continue;
            }
            for c in &s.comps {
                if !c.audio || !(0..=7).contains(&c.port) {
                    continue;
                }
                let logo = s
                    .comps
                    .iter()
                    .find(|d| !d.audio && d.mime == MIME_STATION_LOGO)
                    .map(|d| d.port);
                let art = s
                    .comps
                    .iter()
                    .find(|d| !d.audio && d.mime == MIME_PRIMARY_IMAGE)
                    .map(|d| d.port);
                let pr = &mut self.prog(c.port).p;
                pr.in_sig = true;
                if !s.name.is_empty() {
                    pr.name = s.name.clone();
                }
                if let Some(l) = logo {
                    pr.logo_port = l;
                }
                if let Some(a) = art {
                    pr.art_port = a;
                }
            }
        }
        let n = svc.len();
        self.sig_services = svc;
        self.say(format!(
            "HD Radio: station information guide with {n} services"
        ));
        self.event(L2Event::Sig);
    }

    /// nrsc5 output.c process_port(), the LOT case.
    pub(super) fn lot(&mut self, port: i32, buf: &[u8]) {
        if buf.len() < 8 {
            return;
        }
        let hdrlen = buf[0] as usize;
        let lot_id = buf[2] as i32 | (buf[3] as i32) << 8;
        let seq = u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]) as usize;
        if hdrlen < 8 || hdrlen > buf.len() || seq >= LOT_MAX_FRAGS {
            return;
        }
        let mut buf = &buf[8..];
        let hdrlen = hdrlen - 8;
        let key = (port, lot_id);
        if !self.lots.contains_key(&key) {
            if self.lots.len() >= MAX_LOTS {
                // forget the oldest
                if let Some(old) = self
                    .lots
                    .iter()
                    .min_by(|a, b| a.1.info.time_sec.total_cmp(&b.1.info.time_sec))
                    .map(|(k, _)| *k)
                {
                    self.lots.remove(&old);
                }
            }
            self.lots.insert(
                key,
                Lot {
                    info: HdrLotInfo {
                        port,
                        lot: lot_id,
                        ..Default::default()
                    },
                    frags: vec![Vec::new(); LOT_MAX_FRAGS],
                    stored: 0,
                    bytes: Vec::new(),
                },
            );
        }
        let now = self.now;
        let Some(l) = self.lots.get_mut(&key) else {
            return;
        };
        l.info.time_sec = now;
        let mut fresh = false;
        if hdrlen > 0 {
            if hdrlen < 16 {
                return;
            }
            let year = (buf[7] as i32) << 4 | (buf[6] >> 4) as i32;
            let mon = buf[6] & 0xF;
            let mday = buf[5] >> 3;
            let hour = (buf[5] & 7) << 2 | buf[4] >> 6;
            let min = buf[4] & 0x3F;
            let size = u32::from_le_bytes([buf[8], buf[9], buf[10], buf[11]]);
            let mime = u32::from_le_bytes([buf[12], buf[13], buf[14], buf[15]]);
            let name = latin1(&buf[16..hdrlen]);
            let ex = format!("{year:04}-{mon:02}-{mday:02} {hour:02}:{min:02}");
            let size = size.min(LOT_MAX_BYTES);
            if l.info.size != 0
                && (name != l.info.name
                    || size != l.info.size
                    || mime != l.info.mime
                    || ex != l.info.expires)
            {
                // a new file under the same id
                l.frags.iter_mut().for_each(Vec::clear);
                l.stored = 0;
                l.info.have = 0;
                l.info.complete = false;
                fresh = true;
            }
            l.info.name = name;
            l.info.size = size;
            l.info.mime = mime;
            l.info.expires = ex;
            buf = &buf[hdrlen..];
        }
        if buf.len() > 4096 {
            return;
        }
        // bounded memory (a fix: the C++ kept up to 2048 fragments of 4 kB per file)
        if l.frags[seq].is_empty()
            && !buf.is_empty()
            && l.stored + buf.len() <= LOT_MAX_BYTES as usize + 4096
        {
            l.frags[seq] = buf.to_vec();
            l.stored += buf.len();
            l.info.have += buf.len() as u32;
            fresh = true;
        }
        let mut done = None;
        if fresh && l.info.size != 0 && !l.info.complete {
            // complete when fragments 0..k are all there and together hold the announced size
            let mut sum = 0usize;
            let mut nf = 0usize;
            while nf < l.frags.len() && !l.frags[nf].is_empty() && sum < l.info.size as usize {
                sum += l.frags[nf].len();
                nf += 1;
            }
            if sum >= l.info.size as usize {
                l.bytes.clear();
                for f in &l.frags[..nf] {
                    l.bytes.extend_from_slice(f);
                }
                l.bytes.truncate(l.info.size as usize);
                l.info.complete = true;
                self.lot_version += 1;
                l.info.version = self.lot_version;
                done = Some(format!(
                    "HD Radio: received {} ({} bytes, {}) on port {:04X}",
                    l.info.name,
                    l.info.size,
                    mime_name(l.info.mime),
                    port
                ));
            }
        }
        if let Some(d) = done {
            self.say(d);
            self.event(L2Event::LotDone(port, lot_id));
        }
    }

    /// The bytes of a complete large object.
    pub fn lot_bytes(&self, port: i32, lot: i32) -> Option<&[u8]> {
        self.lots
            .get(&(port, lot))
            .filter(|l| l.info.complete)
            .map(|l| l.bytes.as_slice())
    }

    pub fn lot_info(&self, port: i32, lot: i32) -> Option<&HdrLotInfo> {
        self.lots.get(&(port, lot)).map(|l| &l.info)
    }

    pub fn program(&self, n: i32) -> Option<&HdrProgram> {
        self.progs.get(&n).map(|p| &p.p)
    }
}
