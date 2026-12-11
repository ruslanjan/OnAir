// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// VCDU (892 bytes): 6-byte primary header, 2-byte M_PDU header (11-bit first header pointer), 884
// bytes of packet zone; virtual channel 63 is fill. CP_PDUs (space packets, APID 2047 idle) carry user
// data ending in a CRC-16. A file is the user data of the packets of one APID from a "first" to a
// "last" segment flag: a 10-byte transport header, then the LRIT / HRIT file (primary header type 0,
// secondary headers 1 .. 131, data field). Rice images send one scan line a packet after the header
// packet; the segments of a full disk or mesoscale image (header 128) are put together here.

use super::*;

impl Assembler {
    pub fn new() -> Self {
        Assembler {
            demux: vec![PacketDemux::default(); 64],
            files: HashMap::new(),
            images: HashMap::new(),
            products: VecDeque::new(),
            next_id: 1,
            finished: Vec::new(),
            vcdus: 0,
            fill_vcdus: 0,
            packets: 0,
            crc_errors: 0,
            files_done: 0,
            file_errors: 0,
            scid: None,
        }
    }

    /// Everything partial is dropped; the products stay.
    pub fn reset(&mut self) {
        for d in &mut self.demux {
            d.reset();
        }
        self.files.clear();
        self.images.clear();
    }

    pub fn clear(&mut self) {
        let next = self.next_id;
        *self = Assembler::new();
        self.next_id = next;
    }

    pub fn products(&self) -> impl Iterator<Item = &Product> {
        self.products.iter()
    }
    pub fn products_mut(&mut self) -> impl Iterator<Item = &mut Product> {
        self.products.iter_mut()
    }
    pub fn product(&self, id: u64) -> Option<&Product> {
        self.products.iter().find(|p| p.id == id)
    }
    pub(super) fn product_mut(&mut self, id: Option<u64>) -> Option<&mut Product> {
        let id = id?;
        self.products.iter_mut().find(|p| p.id == id)
    }

    pub fn push(&mut self, v: &[u8]) {
        if v.len() < 8 + ZONE_BYTES {
            return;
        }
        self.vcdus += 1;
        let scid = ((v[0] & 0x3F) as u32) << 2 | (v[1] >> 6) as u32;
        let vcid = (v[1] & 0x3F) as usize;
        if vcid == FILL_VCID {
            self.fill_vcdus += 1;
            return;
        }
        self.scid = Some(scid);
        let counter = (v[2] as u32) << 16 | (v[3] as u32) << 8 | v[4] as u32;
        let fhp = ((v[6] & 7) as usize) << 8 | v[7] as usize;
        let mut pk = Vec::new();
        self.demux[vcid].push(counter, 1 << 24, fhp, &v[8..8 + ZONE_BYTES], &mut pk);
        for p in pk {
            self.packet(vcid, p);
        }
    }

    pub(super) fn add_product(&mut self, f: &FileState, vcid: usize, apid: u16) -> u64 {
        let h = &f.h;
        let kind = classify(h);
        let id = self.next_id;
        self.next_id += 1;
        let mut p = Product {
            id,
            kind,
            vcid,
            apid,
            hdr: h.clone(),
            name: if h.annotation.is_empty() {
                format!("{} {id}", kind.name())
            } else {
                h.annotation.clone()
            },
            w: 0,
            h: 0,
            pix: Vec::new(),
            row_done: Vec::new(),
            rows_done: 0,
            segs_done: 0,
            segs_total: 0,
            data: Vec::new(),
            text: String::new(),
            inner_name: String::new(),
            complete: false,
            errors: false,
            bytes: 0,
            dirty: true,
        };
        if h.has_image && (f.rice || f.raw_image) {
            let w = if h.has_seg && h.max_col > 0 {
                h.max_col
            } else {
                h.columns
            };
            let hh = if h.has_seg && h.max_row > 0 {
                h.max_row
            } else {
                h.lines
            };
            if w > 0 && hh > 0 && (w as usize) * (hh as usize) <= MAX_PIXELS {
                p.w = w as usize;
                p.h = hh as usize;
                p.pix = vec![0; p.w * p.h];
                p.row_done = vec![false; p.h];
            }
            p.segs_total = if h.has_seg { h.max_seg.max(1) } else { 1 };
        }
        self.products.push_front(p);
        self.products.truncate(MAX_PRODUCTS);
        // the oldest pictures go first when the pictures together get too big
        let mut total: usize = 0;
        let mut cut = self.products.len();
        for (i, q) in self.products.iter().enumerate() {
            total += q.pix.len();
            if total > PIXEL_BUDGET && i > 0 {
                cut = i;
                break;
            }
        }
        self.products.truncate(cut);
        id
    }

    pub(super) fn product_for(&mut self, f: &FileState, vcid: usize, apid: u16) -> u64 {
        let h = &f.h;
        if h.has_image && h.has_seg && h.max_seg > 1 {
            let key = (vcid, h.image_id);
            if let Some(&id) = self.images.get(&key) {
                if let Some(p) = self.product(id) {
                    if !p.complete && p.segs_total == h.max_seg {
                        return id;
                    }
                }
            }
            let id = self.add_product(f, vcid, apid);
            self.images.insert(key, id);
            return id;
        }
        self.add_product(f, vcid, apid)
    }

    pub(super) fn write_row(&mut self, f: &FileState, row: i32, s: &[u16]) {
        let (y, x0) = if f.h.has_seg {
            (f.h.start_line + row, f.h.start_col)
        } else {
            (row, 0)
        };
        let shift = (f.h.bpp - 8).max(0) as u32;
        let Some(p) = self.product_mut(f.prod) else {
            return;
        };
        if y < 0 || y as usize >= p.h || x0 < 0 {
            return;
        }
        let (y, x0) = (y as usize, x0 as usize);
        for (i, &v) in s.iter().enumerate() {
            if x0 + i >= p.w {
                break;
            }
            p.pix[y * p.w + x0 + i] = (v >> shift).min(255) as u8;
        }
        if !p.row_done[y] {
            p.row_done[y] = true;
            p.rows_done += 1;
        }
        p.dirty = true;
    }

    pub(super) fn rice_line(&mut self, f: &mut FileState, d: &[u8]) {
        let h = &f.h;
        let block = if h.rice_ppb > 0 {
            h.rice_ppb as usize
        } else {
            16
        };
        let cols = h.columns.max(0) as usize;
        let rp = RiceParams {
            bits_per_sample: h.bpp.clamp(1, 16) as u32,
            block_size: block,
            rsi_blocks: cols.div_ceil(block).max(1),
            preprocess: !h.has_rice || h.rice_flags & ccsds::SZ_NN != 0,
            byte_align_rsi: true,
        };
        let lines = if h.has_rice { h.rice_lines.max(1) } else { 1 } as usize;
        let per = rp.rsi_blocks * rp.block_size;
        if per * lines > 1 << 20 {
            f.errors = true;
            return;
        }
        let s = ccsds::rice_decode(d, &rp, per * lines);
        for l in 0..lines {
            if s.len() < per * (l + 1) {
                f.errors = true;
                break;
            }
            let row = &s[per * l..per * l + cols.min(per)];
            self.write_row(f, f.line + l as i32, row);
        }
        f.line += lines as i32;
    }

    pub(super) fn raw_rows(&mut self, f: &mut FileState) {
        let h = &f.h;
        let bps = (h.bpp / 8).max(1) as usize;
        let cols = h.columns.max(0) as usize;
        let row_bytes = cols * bps;
        let hl = h.header_length as usize;
        if row_bytes == 0 || f.file.len() < hl {
            return;
        }
        let avail = (f.file.len() - hl) / row_bytes;
        let mut s = vec![0u16; cols];
        while f.rows_written < avail && (f.rows_written as i32) < h.lines {
            let r = &f.file[hl + f.rows_written * row_bytes..hl + (f.rows_written + 1) * row_bytes];
            for (i, v) in s.iter_mut().enumerate() {
                *v = if bps == 2 {
                    be16(&r[2 * i..]) as u16
                } else {
                    r[i] as u16
                };
            }
            let row = f.rows_written as i32;
            self.write_row(f, row, &s);
            f.rows_written += 1;
        }
    }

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
        let crc_ok = ccsds::crc16(u) as u32 == be16(&p.data[ulen..]);
        if !crc_ok {
            self.crc_errors += 1;
        }
        let mut f = self.files.remove(&(vcid, apid)).unwrap_or_default();
        let flags = p.seq_flag;
        if flags == 1 || flags == 3 {
            if f.active {
                self.finish(&mut f, true);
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
        if !f.headers_done && f.file.len() >= 16 {
            let hl = be32(&f.file[4..]) as usize;
            if f.file[0] != 0 || !(16..=1 << 20).contains(&hl) {
                f.active = false;
            } else if f.file.len() >= hl {
                match parse_headers(&f.file) {
                    None => f.active = false,
                    Some(h) => {
                        f.headers_done = true;
                        let nc = if h.has_noaa {
                            h.noaa_compression
                        } else if h.has_rice || h.compression == 1 {
                            1
                        } else {
                            0
                        };
                        f.rice = h.has_image && nc == 1;
                        f.raw_image = h.has_image
                            && nc == 0
                            && h.compression == 0
                            && (h.bpp == 8 || h.bpp == 16);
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
}
