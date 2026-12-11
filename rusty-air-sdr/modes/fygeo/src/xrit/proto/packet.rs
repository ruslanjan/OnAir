// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// GOES dialect (Elektro-L uses it too): VCDU (892 bytes): 6-byte primary header, 2-byte M_PDU header (11-bit first header pointer), 884
// bytes of packet zone; virtual channel 63 is fill. CP_PDUs (space packets, APID 2047 idle) carry user
// data ending in a CRC-16. A file is the user data of the packets of one APID from a "first" to a
// "last" segment flag: a 10-byte transport header, then the LRIT / HRIT file (primary header type 0,
// secondary headers 1 .. 131, data field). Rice images send one scan line a packet after the header
// packet; the segments of a full disk or mesoscale image (header 128) are put together here.

use super::*;

impl Assembler {
    pub(super) fn finish(&mut self, f: &mut FileState, truncated: bool) {
        f.active = false;
        if truncated {
            f.errors = true;
        }
        self.files_done += 1;
        if f.errors {
            self.file_errors += 1;
        }
        if !f.headers_done {
            return;
        }
        let hl = f.h.header_length as usize;
        let (rice, raw) = (f.rice, f.raw_image);
        let len = f
            .file
            .len()
            .saturating_sub(hl)
            .min(f.h.data_bits.div_ceil(8).min(usize::MAX as u64) as usize);
        let data = if f.file.len() >= hl {
            f.file[hl..hl + len].to_vec()
        } else {
            Vec::new()
        };
        if self.dialect == Dialect::Gk2a {
            self.finish_gk2a(f, data);
            return;
        }
        let (errors, size) = (f.errors, f.file.len());
        let Some(p) = self.product_mut(f.prod) else {
            return;
        };
        p.bytes += size as u64;
        p.errors |= errors;
        p.dirty = true;
        if rice || raw {
            p.segs_done += 1;
            if p.segs_done >= p.segs_total {
                p.complete = true;
            }
        } else {
            let zip = (p.hdr.has_noaa && p.hdr.noaa_compression == 10) || data.starts_with(b"PK");
            if zip {
                if let Some((inner, nm)) = unzip_first(&data) {
                    p.inner_name = nm;
                    p.text = String::from_utf8_lossy(&inner).into_owned();
                }
            } else if matches!(p.kind, Kind::Emwin | Kind::Admin | Kind::Text | Kind::Dcs) {
                p.text = String::from_utf8_lossy(&data)
                    .trim_end_matches('\0')
                    .to_string();
            }
            p.data = data;
            p.complete = true;
        }
        let id = p.id;
        self.finished.push(id);
    }

    pub(super) fn packet(&mut self, vcid: usize, p: Packet) {
        self.packets += 1;
        let apid = p.apid;
        if apid == IDLE_APID || p.data.len() < 2 {
            return;
        }
        let ulen = p.data.len() - 2;
        let u = &p.data[..ulen];
        let crc_ok = !self.check_crc || ccsds::crc16(u) as u32 == be16(&p.data[ulen..]);
        if !crc_ok {
            self.crc_errors += 1;
        }
        let mut f = self.files.remove(&(vcid, apid)).unwrap_or_default();
        let flags = p.seq_flag;
        if flags == 1 || flags == 3 {
            if f.active {
                if self.raw {
                    self.finish_raw(&mut f, vcid, apid, true);
                } else {
                    self.finish(&mut f, true);
                }
            }
            f = FileState::default();
            if !crc_ok || ulen < TP_HEADER {
                self.files.insert((vcid, apid), f);
                return;
            }
            f.active = true;
            f.last_seq = p.seq;
            f.file = u[TP_HEADER..].to_vec();
        } else {
            if !f.active {
                self.files.insert((vcid, apid), f);
                return;
            }
            let lost = p.seq.wrapping_sub(f.last_seq).wrapping_sub(1) & 0x3FFF;
            if lost != 0 {
                f.errors = true;
                f.raw_stop = true;
                if f.rice {
                    f.line += lost as i32 * f.h.rice_lines.max(1);
                }
            }
            f.last_seq = p.seq;
            if !crc_ok {
                f.errors = true;
                f.raw_stop = true;
                if f.rice {
                    f.line += f.h.rice_lines.max(1);
                }
            } else if f.file.len() + ulen > MAX_FILE {
                f.errors = true;
                f.raw_stop = true;
            } else {
                f.file.extend_from_slice(u);
                if f.headers_done && f.rice {
                    self.rice_line(&mut f, u);
                }
            }
        }
        if self.raw {
            if f.active && (flags == 2 || flags == 3) {
                self.finish_raw(&mut f, vcid, apid, false);
            }
            self.files.insert((vcid, apid), f);
            return;
        }
        if !f.headers_done && f.file.len() >= 16 {
            let hl = be32(&f.file[4..]) as usize;
            if f.file[0] != 0 || !(16..=1 << 20).contains(&hl) {
                f.active = false;
            } else if f.file.len() >= hl {
                match parse_headers(&f.file, self.dialect) {
                    None => f.active = false,
                    Some(h) => {
                        f.headers_done = true;
                        let gk = self.dialect == Dialect::Gk2a;
                        let nc = if h.has_noaa {
                            h.noaa_compression
                        } else if h.has_rice || h.compression == 1 {
                            1
                        } else {
                            0
                        };
                        f.rice = h.has_image && nc == 1 && !gk;
                        f.raw_image = h.has_image
                            && nc == 0
                            && h.compression == 0
                            && (h.bpp == 8 || h.bpp == 16)
                            && !gk;
                        f.h = h;
                        f.line = 0;
                        f.rows_written = 0;
                        f.prod = Some(self.product_for(&f, vcid, apid));
                        if f.rice && f.file.len() > hl {
                            let rest = f.file[hl..].to_vec();
                            self.rice_line(&mut f, &rest);
                        }
                    }
                }
            }
        }
        if f.headers_done && f.raw_image && !f.raw_stop {
            self.raw_rows(&mut f);
        }
        if f.active && (flags == 2 || flags == 3) {
            self.finish(&mut f, false);
        }
        self.files.insert((vcid, apid), f);
        if self.files.len() > 256 {
            self.files.retain(|_, s| s.active);
        }
    }

    pub(super) fn finish_raw(
        &mut self,
        f: &mut FileState,
        vcid: usize,
        apid: u16,
        truncated: bool,
    ) {
        f.active = false;
        self.files_done += 1;
        let errors = f.errors || truncated;
        if errors {
            self.file_errors += 1;
        }
        if self.raw_files.len() < 64 {
            self.raw_files.push(RawFile {
                file: std::mem::take(&mut f.file),
                vcid,
                apid,
                errors,
            });
        }
    }
}

impl Mux {
    pub fn new(scid: u32, zone: usize) -> Self {
        Mux {
            scid,
            zone: zone.clamp(16, 4096),
            q: vec![Vec::new(); 64],
            starts: vec![Vec::new(); 64],
            counter: vec![0; 64],
            seq: HashMap::new(),
            order: VecDeque::new(),
            fill_counter: 0,
        }
    }
    pub fn add_file(&mut self, vcid: usize, f: &FileOut) {
        let vc = vcid & 63;
        let n = f.chunks.len();
        for (i, u) in f.chunks.iter().enumerate() {
            let flags = if n == 1 {
                3
            } else if i == 0 {
                1
            } else if i + 1 == n {
                2
            } else {
                0
            };
            let sq = self.seq.entry(f.apid & 2047).or_insert(0);
            let q = &mut self.q[vc];
            self.starts[vc].push(q.len());
            q.push((f.apid >> 8 & 7) as u8);
            q.push(f.apid as u8);
            q.push((flags << 6 | (*sq >> 8 & 0x3F)) as u8);
            q.push(*sq as u8);
            *sq = (*sq + 1) & 0x3FFF;
            put16(q, (u.len() + 2 - 1) as u32);
            q.extend_from_slice(u);
            put16(q, ccsds::crc16(u) as u32);
        }
        let zone = self.zone;
        let q = &mut self.q[vc];
        let mut rem = (zone - q.len() % zone) % zone;
        if rem != 0 {
            if rem < 7 {
                rem += zone;
            }
            self.starts[vc].push(q.len());
            q.push((IDLE_APID >> 8 & 7) as u8);
            q.push(IDLE_APID as u8);
            q.push(0xC0);
            q.push(0);
            put16(q, (rem - 7) as u32);
            q.resize(q.len() + rem - 6, 0x55);
        }
        if !self.order.contains(&vc) {
            self.order.push_back(vc);
        }
    }
    pub(super) fn header(&self, vcid: usize, counter: u32, fhp: usize) -> Vec<u8> {
        let mut d = vec![0u8; 8 + self.zone];
        d[0] = 0x40 | (self.scid >> 2 & 0x3F) as u8;
        d[1] = ((self.scid & 3) << 6) as u8 | (vcid & 63) as u8;
        d[2] = (counter >> 16) as u8;
        d[3] = (counter >> 8) as u8;
        d[4] = counter as u8;
        d[6] = (fhp >> 8 & 7) as u8;
        d[7] = fhp as u8;
        d
    }
    /// The next VCDU with data, None when nothing waits.
    pub fn next(&mut self) -> Option<Vec<u8>> {
        let zone = self.zone;
        while self.order.front().is_some_and(|&v| self.q[v].is_empty()) {
            self.order.pop_front();
        }
        let id = *self.order.front()?;
        let fhp = self.starts[id]
            .iter()
            .copied()
            .find(|&s| s < zone)
            .unwrap_or(0x7FF);
        let mut d = self.header(id, self.counter[id], fhp);
        self.counter[id] = (self.counter[id] + 1) & 0xFF_FFFF;
        d[8..8 + zone].copy_from_slice(&self.q[id][..zone]);
        self.q[id].drain(..zone);
        self.starts[id] = self.starts[id]
            .iter()
            .filter(|&&s| s >= zone)
            .map(|s| s - zone)
            .collect();
        if self.q[id].is_empty() {
            self.order.pop_front();
        }
        Some(d)
    }
    pub fn fill(&mut self) -> Vec<u8> {
        let d = self.header(FILL_VCID, self.fill_counter, 0x7FF);
        self.fill_counter = (self.fill_counter + 1) & 0xFF_FFFF;
        d
    }
}
