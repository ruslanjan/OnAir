// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB subtitles (ETSI EN 300 743): the decoder state of `DvbSubDecoder` (`core/src/tv/dvbsub.cpp`) over the
//! segment parsers and pixel decoder of `onair_dvbsi`. Display sets come out as RGBA pictures with their PTS.

use crate::ts::{PesAssembler, TS_PACKET};
use onair_dvbsi::{subpix, subs};
use std::collections::{BTreeMap, VecDeque};
use std::sync::Arc;

/// One region of a display set.
#[derive(Clone, Debug, PartialEq)]
pub struct SubRegion {
    pub x: i32,
    pub y: i32,
    pub w: i32,
    pub h: i32,
    /// w * h pixels, straight alpha.
    pub rgba: Vec<u8>,
}

/// One display set.
#[derive(Clone, Debug, PartialEq)]
pub struct SubDisplay {
    /// Seconds (PES PTS); None: show at once.
    pub pts: Option<f64>,
    /// page_time_out in seconds.
    pub timeout: f64,
    pub disp_w: i32,
    pub disp_h: i32,
    pub seq: u64,
    /// None = an empty page (clears the screen).
    pub regions: Vec<SubRegion>,
}

impl SubDisplay {
    /// All regions blended into one `disp_w` x `disp_h` RGBA picture.
    pub fn composite(&self) -> Vec<u8> {
        let (w, h) = (self.disp_w.clamp(1, 4096), self.disp_h.clamp(1, 4096));
        let mut out = vec![0u8; w as usize * h as usize * 4];
        for r in &self.regions {
            subpix::blend_region(&mut out, w, h, r.x, r.y, r.w, r.h, &r.rgba);
        }
        out
    }
}

#[derive(Clone)]
struct Clut {
    e2: [u32; 4],
    e4: [u32; 16],
    e8: [u32; 256],
}

impl Default for Clut {
    fn default() -> Self {
        let mut c = Clut {
            e2: [0; 4],
            e4: [0; 16],
            e8: [0; 256],
        };
        subpix::default_clut(&mut c.e2, &mut c.e4, &mut c.e8);
        c
    }
}

#[derive(Clone, Default)]
struct Region {
    w: i32,
    h: i32,
    depth: i32,
    clut: i32,
    version: i32,
    pix: Vec<u8>,
    objs: Vec<subs::RegionObject>,
}

#[derive(Clone, Default)]
struct ObjData {
    top: Vec<u8>,
    bottom: Vec<u8>,
}

/// Seconds a page stays up at least once shown (the picture clock does not tick evenly).
pub const MIN_SHOW_SEC: f64 = 1.5;

/// Decodes one subtitle service (composition and ancillary page) of one PID.
pub struct DvbSubDecoder {
    pes: PesAssembler,
    comp: u16,
    anc: u16,
    timeout: i32,
    have_page: bool,
    page_regs: Vec<subs::PageRegion>,
    regions: BTreeMap<i32, Region>,
    cluts: BTreeMap<i32, Clut>,
    objects: BTreeMap<i32, ObjData>,
    disp_w: i32,
    disp_h: i32,
    queue: VecDeque<Arc<SubDisplay>>,
    seq: u64,
    shown: Option<(Arc<SubDisplay>, f64)>,
}

impl DvbSubDecoder {
    pub fn new(pid: u16, composition_page: u16, ancillary_page: u16) -> Self {
        DvbSubDecoder {
            pes: PesAssembler::new(pid, 256 * 1024),
            comp: composition_page,
            anc: ancillary_page,
            timeout: 0,
            have_page: false,
            page_regs: Vec::new(),
            regions: BTreeMap::new(),
            cluts: BTreeMap::new(),
            objects: BTreeMap::new(),
            disp_w: 720,
            disp_h: 576,
            queue: VecDeque::new(),
            seq: 0,
            shown: None,
        }
    }

    pub fn pid(&self) -> u16 {
        self.pes.pid()
    }

    pub fn composition_page(&self) -> u16 {
        self.comp
    }

    /// Display sets decoded so far.
    pub fn displays(&self) -> u64 {
        self.seq
    }

    pub fn loss(&mut self) {
        self.pes.loss();
    }

    pub fn push(&mut self, p: &[u8; TS_PACKET]) {
        let mut done = Vec::new();
        self.pes.push(p, |pes| done.push(pes.to_vec()));
        for pes in done {
            self.feed_pes(&pes);
        }
    }

    pub fn feed_pes(&mut self, pes: &[u8]) {
        let Some(info) = subs::pes_info(pes) else {
            return;
        };
        let off = (info.payload_off as usize).min(pes.len());
        self.feed_segments(&pes[off..], (info.has_pts != 0).then_some(info.pts));
    }

    /// The segments of a PES data field, presented at `pts`.
    pub fn feed_segments(&mut self, d: &[u8], pts: Option<f64>) {
        let mut segs = vec![subs::Segment::default(); d.len() / 6 + 1];
        let n = subs::segments(d, &mut segs).min(segs.len());
        for s in &segs[..n] {
            let page = s.page as u16;
            if page != self.comp && page != self.anc {
                continue;
            }
            let a = (s.off as usize).min(d.len());
            let b = (a + s.len as usize).min(d.len());
            let body = &d[a..b];
            match s.typ {
                0x10 => self.page_composition(body),
                0x11 => self.region_composition(body),
                0x12 => self.clut_definition(body),
                0x13 => self.object_data(body),
                0x14 => {
                    if let Some((w, h)) = subs::display_definition(body) {
                        self.disp_w = w;
                        self.disp_h = h;
                    }
                }
                0x80 => self.end_of_display_set(pts),
                _ => {}
            }
        }
    }

    fn page_composition(&mut self, d: &[u8]) {
        let mut regs = vec![subs::PageRegion::default(); d.len() / 6 + 1];
        let Some(pi) = subs::page_composition(d, &mut regs) else {
            return;
        };
        self.timeout = pi.timeout;
        if pi.state == 1 || pi.state == 2 {
            self.regions.clear();
            self.cluts.clear();
            self.objects.clear();
        }
        let n = (pi.n_regions as usize).min(regs.len());
        self.page_regs = regs[..n].to_vec();
        self.have_page = true;
    }

    fn region_composition(&mut self, d: &[u8]) {
        let mut objs = vec![subs::RegionObject::default(); d.len() / 6 + 1];
        let Some(ri) = subs::region_composition(d, &mut objs) else {
            return;
        };
        let (w, h) = (ri.w, ri.h);
        let fresh = match self.regions.get(&ri.id) {
            Some(r) => r.version != ri.version || r.w != w || r.h != h || r.pix.is_empty(),
            None => true,
        };
        if !fresh {
            return;
        }
        if w <= 0
            || h <= 0
            || w > 4096
            || h > 4096
            || (self.regions.len() >= 64 && !self.regions.contains_key(&ri.id))
        {
            self.regions.remove(&ri.id);
            return;
        }
        let bg = match ri.depth {
            2 => ri.pix2,
            4 => ri.pix4,
            _ => ri.pix8,
        };
        let n = (ri.n_objs as usize).min(objs.len());
        let mut r = Region {
            w,
            h,
            depth: ri.depth,
            clut: ri.clut,
            version: ri.version,
            pix: vec![if ri.fill != 0 { bg as u8 } else { 0 }; w as usize * h as usize],
            objs: objs[..n].to_vec(),
        };
        for o in r.objs.clone() {
            if let Some(od) = self.objects.get(&o.id) {
                draw(&mut r, &o, od);
            }
        }
        self.regions.insert(ri.id, r);
    }

    fn clut_definition(&mut self, d: &[u8]) {
        let mut e = vec![subs::ClutEntry::default(); d.len() / 4 + 1];
        let Some((id, n)) = subs::clut_definition(d, &mut e) else {
            return;
        };
        if self.cluts.len() >= 256 && !self.cluts.contains_key(&id) {
            return;
        }
        let c = self.cluts.entry(id).or_default();
        for x in &e[..n.min(e.len())] {
            let i = x.id as usize;
            if x.flags & 0x80 != 0 && i < 4 {
                c.e2[i] = x.rgba;
            }
            if x.flags & 0x40 != 0 && i < 16 {
                c.e4[i] = x.rgba;
            }
            if x.flags & 0x20 != 0 && i < 256 {
                c.e8[i] = x.rgba;
            }
        }
    }

    fn object_data(&mut self, d: &[u8]) {
        let Some(oi) = subs::object_data(d) else {
            return;
        };
        let get = |o: u32, l: u32| {
            d.get(o as usize..(o + l) as usize)
                .map(|s| s.to_vec())
                .unwrap_or_default()
        };
        let od = ObjData {
            top: get(oi.top_off, oi.top_len),
            bottom: get(oi.bot_off, oi.bot_len),
        };
        for r in self.regions.values_mut() {
            for o in r.objs.clone() {
                if o.id == oi.id {
                    draw(r, &o, &od);
                }
            }
        }
        if self.objects.len() < 1024 || self.objects.contains_key(&oi.id) {
            self.objects.insert(oi.id, od);
        }
    }

    fn end_of_display_set(&mut self, pts: Option<f64>) {
        if !self.have_page {
            return;
        }
        let dflt = Clut::default();
        let mut regions = Vec::new();
        for pr in &self.page_regs {
            let Some(r) = self.regions.get(&pr.id) else {
                continue;
            };
            let c = self.cluts.get(&r.clut).unwrap_or(&dflt);
            let mut rgba = vec![0u8; r.pix.len() * 4];
            subpix::region_rgba(&r.pix, r.depth, &c.e2, &c.e4, &c.e8, &mut rgba);
            regions.push(SubRegion {
                x: pr.x,
                y: pr.y,
                w: r.w,
                h: r.h,
                rgba,
            });
        }
        self.seq += 1;
        self.queue.push_back(Arc::new(SubDisplay {
            pts,
            timeout: self.timeout as f64,
            disp_w: self.disp_w,
            disp_h: self.disp_h,
            seq: self.seq,
            regions,
        }));
        while self.queue.len() > 24 {
            self.queue.pop_front();
        }
    }

    /// What should be on screen when the picture (or sound) being presented has presentation time `clock`.
    pub fn display_at(&mut self, clock: f64) -> Option<Arc<SubDisplay>> {
        let mut best: Option<Arc<SubDisplay>> = None;
        for d in &self.queue {
            if d.pts.is_none_or(|p| subpix::pts_delta(p, clock) <= 0.0) {
                best = Some(d.clone());
            }
        }
        if let Some(b) = &best {
            let expired = b
                .pts
                .is_some_and(|p| b.timeout > 0.0 && subpix::pts_delta(clock, p) > b.timeout);
            if b.regions.is_empty() || expired {
                best = None;
            }
        }
        if let Some(b) = best {
            if self.shown.as_ref().is_none_or(|(s, _)| !Arc::ptr_eq(s, &b)) {
                self.shown = Some((b.clone(), clock));
            }
            return Some(b);
        }
        if let Some((s, at)) = &self.shown {
            let up = subpix::pts_delta(clock, *at);
            if (0.0..MIN_SHOW_SEC).contains(&up) {
                return Some(s.clone());
            }
            self.shown = None;
        }
        None
    }
}

fn draw(r: &mut Region, o: &subs::RegionObject, od: &ObjData) {
    if o.typ != 0 {
        return; // character coded objects are not used by broadcasters
    }
    let dbl = od.bottom.is_empty();
    subpix::decode_field(&od.top, o.x, o.y, 2, dbl, r.w, r.h, r.depth, &mut r.pix);
    if !dbl {
        subpix::decode_field(
            &od.bottom,
            o.x,
            o.y + 1,
            2,
            false,
            r.w,
            r.h,
            r.depth,
            &mut r.pix,
        );
    }
}

/// One field of an 8-bit pixel object (lines of palette indices), coded with the 8-bit run-length strings.
pub fn encode_field_8bit(lines: &[Vec<u8>]) -> Vec<u8> {
    let mut f = Vec::new();
    for line in lines {
        f.push(0x12);
        let mut i = 0;
        while i < line.len() {
            let v = line[i];
            let mut run = 1;
            while i + run < line.len() && line[i + run] == v && run < 127 {
                run += 1;
            }
            if v == 0 {
                f.extend_from_slice(&[0, run as u8]);
            } else if run < 3 {
                for _ in 0..run {
                    f.push(v);
                }
            } else {
                f.extend_from_slice(&[0, 0x80 | run as u8, v]);
            }
            i += run;
        }
        f.extend_from_slice(&[0, 0]);
        f.push(0xF0);
    }
    f
}

fn segment(typ: u8, page: u16, body: &[u8], out: &mut Vec<u8>) {
    out.extend_from_slice(&[
        0x0F,
        typ,
        (page >> 8) as u8,
        page as u8,
        (body.len() >> 8) as u8,
        body.len() as u8,
    ]);
    out.extend_from_slice(body);
}

/// A complete display set PES (page, one 8-bit region at (x, y) with one object, a CLUT with entry 1 = opaque
/// white, the bitmap) for test signals. `bitmap`: rows of palette indices (0 transparent, 1 white).
pub fn display_set_pes(
    page: u16,
    version: u8,
    pts: f64,
    x: u16,
    y: u16,
    bitmap: &[Vec<u8>],
) -> Vec<u8> {
    let h = bitmap.len() as u16;
    let w = bitmap.iter().map(|r| r.len()).max().unwrap_or(0) as u16;
    let mut d = vec![0x20, 0x00];
    // page composition: timeout 10 s, version, state 1 (acquisition point), region 0 at (x, y)
    segment(
        0x10,
        page,
        &[
            10,
            (version << 4) | (1 << 2),
            0,
            0xFF,
            (x >> 8) as u8,
            x as u8,
            (y >> 8) as u8,
            y as u8,
        ],
        &mut d,
    );
    if w > 0 && h > 0 {
        // region 0: version, fill, w x h, level 8 bit, depth 8 bit (3), CLUT 0, bg 0, one object 1 at (0, 0)
        let rc = [
            0,
            (version << 4) | 0x08 | 0x07,
            (w >> 8) as u8,
            w as u8,
            (h >> 8) as u8,
            h as u8,
            (3 << 5) | (3 << 2) | 3,
            0,
            0,
            0,
            0,
            1,
            0,
            0,
            0,
            0,
        ];
        segment(0x11, page, &rc, &mut d);
        // CLUT 0: entry 1 of the 8-bit table = white (Y 235, Cr 128, Cb 128, T 0), full range
        segment(
            0x12,
            page,
            &[0, version << 4, 1, 0x21, 235, 128, 128, 0],
            &mut d,
        );
        let top: Vec<Vec<u8>> = bitmap.iter().step_by(2).cloned().collect();
        let bot: Vec<Vec<u8>> = bitmap.iter().skip(1).step_by(2).cloned().collect();
        let (t, b) = (encode_field_8bit(&top), encode_field_8bit(&bot));
        let mut od = vec![
            0,
            1,
            version << 4,
            (t.len() >> 8) as u8,
            t.len() as u8,
            (b.len() >> 8) as u8,
            b.len() as u8,
        ];
        od.extend_from_slice(&t);
        od.extend_from_slice(&b);
        segment(0x13, page, &od, &mut d);
    } else {
        // an empty page: no regions
    }
    segment(0x80, page, &[], &mut d);
    d.push(0xFF);
    crate::ts::make_pes(0xBD, Some(pts), &d, false)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn display_roundtrip() {
        let bmp: Vec<Vec<u8>> = (0..10)
            .map(|y| (0..40).map(|x| ((x + y) % 7 == 0) as u8).collect())
            .collect();
        let pes = display_set_pes(1, 0, 5.0, 100, 400, &bmp);
        let mut d = DvbSubDecoder::new(0x300, 1, 1);
        d.feed_pes(&pes);
        assert_eq!(d.displays(), 1);
        assert!(d.display_at(4.0).is_none());
        let s = d.display_at(5.5).unwrap();
        assert_eq!(s.regions.len(), 1);
        let r = &s.regions[0];
        assert_eq!((r.x, r.y, r.w, r.h), (100, 400, 40, 10));
        for (y, row) in bmp.iter().enumerate() {
            for (x, &v) in row.iter().enumerate() {
                let a = r.rgba[(y * 40 + x) * 4 + 3];
                assert_eq!(a > 128, v == 1, "pixel {x},{y}");
            }
        }
        assert_eq!(s.composite().len(), 720 * 576 * 4);
        // an empty page clears (after the minimum show time)
        let mut clear = DvbSubDecoder::new(0x300, 1, 1);
        clear.feed_pes(&pes);
        clear.feed_pes(&display_set_pes(1, 1, 6.0, 0, 0, &[]));
        assert!(clear.display_at(5.1).is_some());
        assert!(clear.display_at(6.2).is_some()); // still within 1.5 s of first being shown
        assert!(clear.display_at(7.0).is_none());
    }
}
