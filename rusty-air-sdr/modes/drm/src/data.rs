// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DRM data services (ES 201 980 clauses 6.4.3.6 and 6.6): the packet mode demultiplexer (packets -> data units = MSC data groups), MOT object
//! reassembly (EN 301 234, header mode and directory mode; the group and header parsing is `rusty_air_sdr_dab::mot`), the slide show pictures (TS 101 499,
//! PNG and JPEG decoded to RGBA) and the TPEG frame count. Nothing received is run or opened: web pages and text are only shown as text.

use rusty_air_sdr_dab::mot;
use std::collections::{BTreeMap, HashMap, VecDeque};

/// The DRM packet mode demultiplexer of one Packet Id.
#[derive(Default, Clone)]
pub struct PacketDemux {
    len: usize,
    id: i32,
    asm: Vec<u8>,
    on: bool,
    last_ci: Option<i32>,
    pub packets: u64,
    pub bad_packets: u64,
    pub lost_packets: u64,
    pub units_ok: u64,
    pub units_dropped: u64,
}

/// Longest data unit kept.
const MAX_UNIT: usize = 8215;

impl PacketDemux {
    pub fn configure(&mut self, data_len: usize, packet_id: i32) {
        if data_len != self.len || packet_id != self.id {
            *self = PacketDemux {
                len: data_len,
                id: packet_id,
                ..Default::default()
            };
        }
    }

    /// A whole logical frame of the stream; the data units that complete go to `units`.
    pub fn feed(&mut self, d: &[u8], units: &mut Vec<Vec<u8>>) {
        if self.len == 0 {
            return;
        }
        for p in d.chunks_exact(self.len + 3) {
            self.packet(p, units);
        }
    }

    fn packet(&mut self, p: &[u8], units: &mut Vec<Vec<u8>>) {
        let k = rusty_air_sdr_dab::jl::drm_packet(p);
        if k.crc_ok == 0 {
            self.bad_packets += 1;
            if self.on {
                self.units_dropped += 1;
            }
            self.on = false;
            self.asm.clear();
            return;
        }
        if k.id != self.id {
            return;
        }
        if k.len_bad != 0 {
            self.bad_packets += 1;
            return;
        }
        self.packets += 1;
        if let Some(l) = self.last_ci {
            let gap = (k.ci - l - 1) & 7;
            if gap > 0 {
                self.lost_packets += gap as u64;
                if self.on {
                    self.units_dropped += 1;
                    self.on = false;
                    self.asm.clear();
                }
            }
        }
        self.last_ci = Some(k.ci);
        let (n, at) = (k.n as usize, k.at as usize);
        if n == 0 && k.first != 0 && k.last != 0 {
            return;
        }
        if k.first != 0 {
            if self.on {
                self.units_dropped += 1;
            }
            self.asm.clear();
            self.on = true;
        } else if !self.on {
            return;
        }
        self.asm.extend_from_slice(&p[at..at + n]);
        if self.asm.len() > MAX_UNIT {
            self.on = false;
            self.asm.clear();
            self.units_dropped += 1;
            return;
        }
        if k.last != 0 {
            units.push(std::mem::take(&mut self.asm));
            self.on = false;
            self.units_ok += 1;
        }
    }
}

/// A complete MOT object.
#[derive(Clone, Debug, Default)]
pub struct MotObject {
    pub tid: u16,
    pub content_type: i32,
    pub subtype: i32,
    pub name: String,
    pub caption: String,
    pub category_id: i32,
    pub slide_id: i32,
    pub body: Vec<u8>,
}

/// Parse a header; `None` when it is too short.
pub fn parse_mot_header(h: &[u8]) -> Option<MotObject> {
    let mut params = [mot::MotParam::default(); 32];
    let mut cap = vec![0u8; h.len() * 3 + 4];
    let m = mot::parse_header(h, &mut params, &mut cap)?;
    let range = |r: mot::Range| -> String {
        let (o, l) = (r.off as usize, r.len as usize);
        h.get(o..o + l)
            .map(|b| String::from_utf8_lossy(b).into_owned())
            .unwrap_or_default()
    };
    if m.header_size < 7 {
        return None;
    }
    Some(MotObject {
        tid: 0,
        content_type: m.content_type,
        subtype: m.subtype,
        name: if m.has_name != 0 {
            range(m.name).chars().filter(|c| !c.is_control()).collect()
        } else {
            String::new()
        },
        caption: String::from_utf8_lossy(&cap[..(m.caption_len as usize).min(cap.len())])
            .into_owned(),
        category_id: if m.has_slide != 0 { m.category_id } else { -1 },
        slide_id: if m.has_slide != 0 { m.slide_id } else { -1 },
        body: Vec::new(),
    })
}

#[derive(Default)]
struct Obj {
    head: BTreeMap<i32, Vec<u8>>,
    body: BTreeMap<i32, Vec<u8>>,
    head_last: Option<i32>,
    body_last: Option<i32>,
    done: bool,
    dir_raw: Option<Vec<u8>>,
}

/// MOT statistics.
#[derive(Default, Clone, Copy, Debug)]
pub struct MotStats {
    pub groups: u64,
    pub groups_bad: u64,
    pub objects: u64,
    pub directories: u64,
}

/// MOT object reassembly (header mode and directory mode).
#[derive(Default)]
pub struct MotDecoder {
    objs: HashMap<u16, Obj>,
    order: VecDeque<u16>,
    dir_parts: BTreeMap<i32, Vec<u8>>,
    dir_last: Option<i32>,
    dir_tid: Option<u16>,
    dir_have: bool,
    dir_entries: HashMap<u16, Vec<u8>>,
    pub stats: MotStats,
}

const MAX_OBJECTS: usize = 24;
const MAX_BODY: usize = 1 << 20;

impl MotDecoder {
    /// One MSC data group; complete objects go to `out`.
    pub fn data_group(&mut self, d: &[u8], out: &mut Vec<MotObject>) {
        let g = mot::parse_group(d);
        if g.status == mot::GROUP_IGNORED {
            return;
        }
        self.stats.groups += 1;
        if g.status != mot::GROUP_SEGMENT {
            self.stats.groups_bad += (g.status == mot::GROUP_BAD) as u64;
            return;
        }
        let (o, l) = (g.off as usize, g.len as usize);
        let Some(seg) = d.get(o..o + l) else { return };
        self.segment(g.tid as u16, g.typ, g.seg_no, g.last != 0, seg, out);
    }

    fn segment(
        &mut self,
        tid: u16,
        typ: i32,
        seg_no: i32,
        last: bool,
        d: &[u8],
        out: &mut Vec<MotObject>,
    ) {
        if !(0..=4095).contains(&seg_no) {
            return;
        }
        if typ == 6 {
            let changed = self.dir_tid != Some(tid)
                || (self.dir_have && seg_no == 0 && self.dir_parts.get(&0).is_some_and(|p| p != d));
            if changed {
                self.dir_parts.clear();
                self.dir_last = None;
                self.dir_have = false;
            }
            if self.dir_have {
                return;
            }
            self.dir_tid = Some(tid);
            self.dir_parts.insert(seg_no, d.to_vec());
            if last {
                self.dir_last = Some(seg_no);
            }
            let Some(dl) = self.dir_last else { return };
            if self.dir_parts.keys().next_back().is_some_and(|&k| k > dl) {
                self.dir_parts.clear();
                self.dir_last = None;
                return;
            }
            if self.dir_parts.len() as i32 != dl + 1 {
                return;
            }
            let all: Vec<u8> = self.dir_parts.values().flatten().copied().collect();
            if all.len() > 4 << 20 {
                self.dir_parts.clear();
                return;
            }
            self.dir_have = true;
            self.directory(&all, out);
            return;
        }
        if typ != 3 && typ != 4 {
            return;
        }
        if !self.objs.contains_key(&tid) {
            if self.order.len() >= MAX_OBJECTS
                && let Some(old) = self.order.pop_front()
            {
                self.objs.remove(&old);
            }
            self.objs.insert(tid, Obj::default());
            self.order.push_back(tid);
        }
        let dir_entry = self.dir_entries.get(&tid).cloned();
        let Some(o) = self.objs.get_mut(&tid) else {
            return;
        };
        if typ == 3 && seg_no == 0 && o.head.get(&0).is_some_and(|h| h != d) {
            *o = Obj::default();
        }
        if typ == 4 && o.dir_raw.is_none() {
            o.dir_raw = dir_entry;
        }
        if o.done {
            return;
        }
        let (parts, last_no) = if typ == 3 {
            (&mut o.head, &mut o.head_last)
        } else {
            (&mut o.body, &mut o.body_last)
        };
        parts.insert(seg_no, d.to_vec());
        if last {
            *last_no = Some(seg_no);
        }
        if let Some(ln) = *last_no
            && parts.keys().next_back().is_some_and(|&k| k > ln)
        {
            parts.clear();
            *last_no = None;
            return;
        }
        if parts.values().map(|p| p.len()).sum::<usize>() > MAX_BODY + 65536 {
            parts.clear();
            *last_no = None;
            return;
        }
        Self::try_complete(&mut self.stats, o, tid, out);
    }

    fn try_complete(stats: &mut MotStats, o: &mut Obj, tid: u16, out: &mut Vec<MotObject>) {
        let Some(bl) = o.body_last else { return };
        if o.body.len() as i32 != bl + 1 {
            return;
        }
        let h: Vec<u8> = if let Some(r) = &o.dir_raw {
            r.clone()
        } else {
            let Some(hl) = o.head_last else { return };
            if o.head.len() as i32 != hl + 1 {
                return;
            }
            o.head.values().flatten().copied().collect()
        };
        let b: Vec<u8> = o.body.values().flatten().copied().collect();
        if h.len() < 7 || b.len() > MAX_BODY {
            return;
        }
        o.done = true;
        o.body.clear();
        let Some(mut m) = parse_mot_header(&h) else {
            return;
        };
        let body_size = ((h[0] as usize) << 20)
            | ((h[1] as usize) << 12)
            | ((h[2] as usize) << 4)
            | (h[3] >> 4) as usize;
        if body_size != 0 && body_size != b.len() {
            return;
        }
        m.tid = tid;
        m.body = b;
        stats.objects += 1;
        out.push(m);
    }

    fn directory(&mut self, dir: &[u8], out: &mut Vec<MotObject>) {
        self.stats.directories += 1;
        let mut ents = vec![mot::DirEntry::default(); 512];
        let Some(n) = mot::parse_directory(dir, &mut ents) else {
            return;
        };
        let mut entries = HashMap::new();
        for e in &ents[..n.min(ents.len())] {
            let (o, s) = (e.off as usize, e.size as usize);
            if let Some(raw) = dir.get(o..o + s) {
                entries.insert(e.tid as u16, raw.to_vec());
            }
        }
        for (tid, o) in self.objs.iter_mut() {
            if let Some(raw) = entries.get(tid) {
                if o.dir_raw.as_ref().is_some_and(|r| r != raw) || (o.dir_raw.is_none() && o.done) {
                    *o = Obj::default();
                }
                o.dir_raw = Some(raw.clone());
            }
        }
        self.dir_entries = entries;
        let tids: Vec<u16> = self.objs.keys().copied().collect();
        for tid in tids {
            if let Some(o) = self.objs.get_mut(&tid) {
                Self::try_complete(&mut self.stats, o, tid, out);
            }
        }
    }
}

/// Decode a slide show picture (PNG or JPEG) to (width, height, RGBA). Pictures larger than 4096 x 4096 are refused.
pub fn decode_image(b: &[u8]) -> Option<(u32, u32, Vec<u8>)> {
    if b.starts_with(&[0x89, b'P', b'N', b'G']) {
        let mut dec = png::Decoder::new(std::io::Cursor::new(b));
        dec.set_transformations(png::Transformations::EXPAND | png::Transformations::STRIP_16);
        let mut r = dec.read_info().ok()?;
        let (w, h) = (r.info().width, r.info().height);
        if w == 0 || h == 0 || w > 4096 || h > 4096 {
            return None;
        }
        let mut buf = vec![0u8; r.output_buffer_size()?];
        let fi = r.next_frame(&mut buf).ok()?;
        let px = &buf[..fi.buffer_size()];
        let mut rgba = Vec::with_capacity((w * h * 4) as usize);
        match fi.color_type {
            png::ColorType::Rgb => px
                .chunks_exact(3)
                .for_each(|c| rgba.extend_from_slice(&[c[0], c[1], c[2], 255])),
            png::ColorType::Rgba => rgba.extend_from_slice(px),
            png::ColorType::Grayscale => px
                .iter()
                .for_each(|&g| rgba.extend_from_slice(&[g, g, g, 255])),
            png::ColorType::GrayscaleAlpha => px
                .chunks_exact(2)
                .for_each(|c| rgba.extend_from_slice(&[c[0], c[0], c[0], c[1]])),
            png::ColorType::Indexed => return None,
        }
        return (rgba.len() == (w * h * 4) as usize).then_some((w, h, rgba));
    }
    if b.starts_with(&[0xFF, 0xD8]) {
        let mut d = jpeg_decoder::Decoder::new(std::io::Cursor::new(b));
        d.read_info().ok()?;
        let info = d.info()?;
        let (w, h) = (info.width as u32, info.height as u32);
        if w == 0 || h == 0 || w > 4096 || h > 4096 {
            return None;
        }
        let px = d.decode().ok()?;
        let mut rgba = Vec::with_capacity((w * h * 4) as usize);
        match info.pixel_format {
            jpeg_decoder::PixelFormat::RGB24 => px
                .chunks_exact(3)
                .for_each(|c| rgba.extend_from_slice(&[c[0], c[1], c[2], 255])),
            jpeg_decoder::PixelFormat::L8 => px
                .iter()
                .for_each(|&g| rgba.extend_from_slice(&[g, g, g, 255])),
            _ => return None,
        }
        return (rgba.len() == (w * h * 4) as usize).then_some((w, h, rgba));
    }
    None
}
