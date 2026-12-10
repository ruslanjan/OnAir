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
    pub fn new(zone: usize, dialect: Dialect) -> Self {
        Assembler {
            zone: zone.clamp(16, 4096),
            dialect,
            raw: false,
            check_crc: true,
            demux: vec![PacketDemux::default(); 64],
            files: HashMap::new(),
            images: HashMap::new(),
            products: VecDeque::new(),
            next_id: 1,
            keys: HashMap::new(),
            waiting: Vec::new(),
            finished: Vec::new(),
            raw_files: Vec::new(),
            vcdus: 0,
            fill_vcdus: 0,
            vcdu_gaps: 0,
            packets: 0,
            crc_errors: 0,
            files_done: 0,
            file_errors: 0,
            scid: None,
            per_vcid: [0; 64],
        }
    }

    /// Whole files out (`raw_files`) instead of products; `check_crc` false: the packets carry no CRC.
    pub fn set_raw(&mut self, raw: bool, check_crc: bool) {
        self.raw = raw;
        self.check_crc = check_crc;
    }

    pub fn zone(&self) -> usize {
        self.zone
    }

    /// Everything partial is dropped; the products stay.
    pub fn reset(&mut self) {
        for d in &mut self.demux {
            d.reset();
        }
        self.files.clear();
        self.images.clear();
    }

    /// Products, counters and waiting segments go; the keys stay.
    pub fn clear(&mut self) {
        let mut n = Assembler::new(self.zone, self.dialect);
        n.raw = self.raw;
        n.check_crc = self.check_crc;
        n.next_id = self.next_id;
        n.keys = std::mem::take(&mut self.keys);
        *self = n;
    }

    pub fn keys_loaded(&self) -> usize {
        self.keys.len()
    }

    pub fn segments_waiting(&self) -> usize {
        self.waiting.len()
    }

    /// GK-2A: the keys (index, DES key). Segments that waited for one of them are decoded now.
    pub fn set_keys(&mut self, keys: &[(u16, [u8; 8])]) {
        self.keys = keys.iter().copied().collect();
        let waiting = std::mem::take(&mut self.waiting);
        for mut j in waiting {
            let Some(k) = self.keys.get(&(j.h.key_no as u16)).copied() else {
                self.waiting.push(j);
                continue;
            };
            Des::new(&k).ecb(&mut j.data, true);
            if let Some(p) = self.product_mut(Some(j.prod)) {
                p.segs_locked = (p.segs_locked - 1).max(0);
                if p.segs_locked == 0 {
                    p.note.clear();
                }
                p.dirty = true;
            }
            self.picture_segment(j.prod, &j.h, &j.data);
        }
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

    /// One corrected VCDU (6-byte header, M_PDU header, packet zone).
    pub fn push(&mut self, v: &[u8]) {
        if v.len() < 8 + self.zone {
            return;
        }
        self.vcdus += 1;
        let scid = ((v[0] & 0x3F) as u32) << 2 | (v[1] >> 6) as u32;
        let vcid = (v[1] & 0x3F) as usize;
        self.per_vcid[vcid] += 1;
        if vcid == FILL_VCID {
            self.fill_vcdus += 1;
            return;
        }
        self.scid = Some(scid);
        let counter = (v[2] as u32) << 16 | (v[3] as u32) << 8 | v[4] as u32;
        let fhp = ((v[6] & 7) as usize) << 8 | v[7] as usize;
        let mut pk = Vec::new();
        let dropped = self.demux[vcid].dropped;
        self.demux[vcid].push(counter, 1 << 24, fhp, &v[8..8 + self.zone], &mut pk);
        self.vcdu_gaps += self.demux[vcid].dropped - dropped;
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
            key_no: h.key_no,
            segs_locked: 0,
            note: String::new(),
            segs_seen: Vec::new(),
            dirty: true,
        };
        let (w, hh, segs) = if self.dialect == Dialect::Gk2a && h.has_image {
            let segs = h.max_seg.max(1);
            (h.columns, h.lines.saturating_mul(segs), segs)
        } else if h.has_image && (f.rice || f.raw_image) {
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
            (w, hh, if h.has_seg { h.max_seg.max(1) } else { 1 })
        } else {
            (0, 0, 0)
        };
        if w > 0 && hh > 0 && (w as usize) * (hh as usize) <= MAX_PIXELS {
            p.w = w as usize;
            p.h = hh as usize;
            p.pix = vec![0; p.w * p.h];
            p.row_done = vec![false; p.h];
        }
        p.segs_total = segs;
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
        let live: std::collections::HashSet<u64> = self.products.iter().map(|p| p.id).collect();
        self.waiting.retain(|j| live.contains(&j.prod));
        id
    }

    pub(super) fn product_for(&mut self, f: &FileState, vcid: usize, apid: u16) -> u64 {
        let h = &f.h;
        if h.has_image && h.has_seg && h.max_seg > 1 {
            let name = if self.dialect == Dialect::Gk2a {
                // the file name without its segment number names the picture
                match h.annotation.rfind('_') {
                    Some(u) => h.annotation[..u].to_string(),
                    None => h.annotation.clone(),
                }
            } else {
                h.image_id.to_string()
            };
            let key = (vcid, name);
            let seg = h.seg_seq;
            if let Some(&id) = self.images.get(&key) {
                if let Some(p) = self.product_mut(Some(id)) {
                    // a segment that is already in: the next picture of the series (the C++ kept adding
                    // repeated encrypted segments to the old picture)
                    if !p.complete && p.segs_total == h.max_seg && !p.segs_seen.contains(&seg) {
                        p.segs_seen.push(seg);
                        return id;
                    }
                }
            }
            let id = self.add_product(f, vcid, apid);
            if let Some(p) = self.product_mut(Some(id)) {
                p.segs_seen.push(seg);
            }
            self.images.insert(key, id);
            if self.images.len() > 256 {
                let live: std::collections::HashSet<u64> =
                    self.products.iter().map(|p| p.id).collect();
                self.images.retain(|_, id| live.contains(id));
            }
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

    /// A GK-2A picture segment (decrypted): JPEG 2000 (or raw 8 / 16 bit) into its picture.
    pub(super) fn picture_segment(&mut self, id: u64, h: &Headers, data: &[u8]) {
        let im = if crate::j2k::find_codestream(data).is_some() {
            crate::j2k::decode(data)
        } else if h.compression == 0 && (h.bpp == 8 || h.bpp == 16) && h.columns > 0 && h.lines > 0
        {
            let bps = h.bpp as usize / 8;
            let (w, hh) = (h.columns as usize, h.lines as usize);
            let n = w * hh;
            let pix = (0..n)
                .map(|i| match data.get(i * bps..(i + 1) * bps) {
                    Some(b) if bps == 2 => be16(b) as u16,
                    Some(b) => b[0] as u16,
                    None => 0,
                })
                .collect();
            Some(crate::j2k::Picture {
                width: w,
                height: hh,
                precision: h.bpp as u32,
                pix,
            })
        } else {
            None
        };
        let Some(p) = self.product_mut(Some(id)) else {
            return;
        };
        p.segs_done += 1;
        p.dirty = true;
        match im {
            None => {
                p.errors = true;
                p.note = "picture segment not decoded".into();
            }
            Some(im) => {
                let prec = if (8..=16).contains(&h.bpp) && h.bpp as u32 <= im.precision {
                    h.bpp as u32
                } else {
                    im.precision
                };
                let shift = prec.saturating_sub(8);
                let y0 = if h.seg_seq >= 1 {
                    (h.seg_seq - 1) as i64 * h.lines.max(1) as i64
                } else {
                    h.start_line as i64
                };
                for y in 0..im.height {
                    let py = y0 + y as i64;
                    if py < 0 || py as usize >= p.h {
                        continue;
                    }
                    let py = py as usize;
                    for x in 0..im.width.min(p.w) {
                        p.pix[py * p.w + x] = (im.pix[y * im.width + x] >> shift).min(255) as u8;
                    }
                    if !p.row_done[py] {
                        p.row_done[py] = true;
                        p.rows_done += 1;
                    }
                }
            }
        }
        if p.segs_done >= p.segs_total {
            p.complete = true;
            self.finished.push(id);
        }
    }

    /// GK-2A: decrypt the data field with the key of header 7 when it is loaded; pictures are decoded,
    /// encrypted pictures without their key wait, other files are kept.
    pub(super) fn finish_gk2a(&mut self, f: &FileState, data: Vec<u8>) {
        let h = &f.h;
        let mut data = data;
        let mut locked = false;
        if h.key_no != 0 {
            match self.keys.get(&(h.key_no as u16)) {
                Some(k) => Des::new(k).ecb(&mut data, true),
                None => locked = true,
            }
        }
        let Some(id) = f.prod else {
            return;
        };
        let (errors, size) = (f.errors, f.file.len());
        let Some(p) = self.product_mut(Some(id)) else {
            return;
        };
        p.bytes += size as u64;
        p.errors |= errors;
        p.key_no = h.key_no;
        p.dirty = true;
        if locked {
            p.note = format!("encrypted (KMA key {}), key not loaded", h.key_no);
        }
        if h.has_image {
            if locked {
                p.segs_locked += 1;
                if self.waiting.len() < MAX_WAITING {
                    self.waiting.push(Job {
                        prod: id,
                        h: h.clone(),
                        data,
                    });
                }
            } else {
                self.picture_segment(id, h, &data);
            }
        } else {
            if !locked {
                if matches!(p.kind, Kind::Admin | Kind::Text | Kind::Emwin) {
                    p.text = String::from_utf8_lossy(&data)
                        .trim_end_matches('\0')
                        .to_string();
                }
                p.data = data;
            }
            p.complete = true;
            self.finished.push(id);
        }
    }
}
