// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Programme associated data (EN 300 401 clause 7.4, port of `DabPadDecoder` in `core/src/dab/dab_pad.cpp` and `MotDecoder` in `dab_mot.cpp`):
//! the X-PAD subfields of DAB+ access units and MP2 frames, the dynamic label (DLS) segments, the MSC data groups in the PAD and the MOT object
//! reassembly in header mode (EN 301 234) for the slide show (TS 101 499): PNG and JPEG pictures to RGBA. The framing parsers are `rusty_air_sdr_dab::pad`
//! and `rusty_air_sdr_dab::mot`.

use crate::fic::dab_text;
use rusty_air_sdr_dab::mot;
use rusty_air_sdr_dab::pad as ppad;
use std::collections::{BTreeMap, VecDeque};

/// A slide show picture.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Slide {
    pub name: String,
    pub width: u32,
    pub height: u32,
    pub rgba: Vec<u8>,
}

const MAX_OBJECTS: usize = 8;
const MAX_BODY: usize = 1 << 20;
const MAX_PICTURE: u32 = 2048;

#[derive(Default)]
struct Obj {
    head: BTreeMap<i32, Vec<u8>>,
    head_last: i32,
    body: BTreeMap<i32, Vec<u8>>,
    body_last: i32,
    bytes: usize,
    done: bool,
}

/// MOT object reassembly (header mode).
#[derive(Default)]
struct MotDecoder {
    objs: BTreeMap<u16, Obj>,
    order: VecDeque<u16>,
}

/// A complete MOT object.
pub struct MotObject {
    pub content_type: i32,
    pub subtype: i32,
    pub name: String,
    pub body: Vec<u8>,
}

impl MotDecoder {
    fn data_group(&mut self, d: &[u8]) -> Option<MotObject> {
        let g = mot::parse_group(d);
        if g.status != mot::GROUP_SEGMENT || (g.typ != 3 && g.typ != 4) || g.seg_no > 4095 {
            return None;
        }
        let tid = g.tid as u16;
        let seg = d.get(g.off as usize..(g.off + g.len) as usize)?;
        if !self.objs.contains_key(&tid) {
            if self.order.len() >= MAX_OBJECTS
                && let Some(old) = self.order.pop_front()
            {
                self.objs.remove(&old);
            }
            self.objs.insert(
                tid,
                Obj {
                    head_last: -1,
                    body_last: -1,
                    ..Default::default()
                },
            );
            self.order.push_back(tid);
        }
        let o = self.objs.get_mut(&tid)?;
        if g.typ == 3 && g.seg_no == 0 && o.head.get(&0).is_some_and(|h| h.as_slice() != seg) {
            // a different header under the same transport id: a new object
            *o = Obj {
                head_last: -1,
                body_last: -1,
                ..Default::default()
            };
        }
        if o.done {
            return None;
        }
        o.bytes += seg.len();
        if o.bytes > 2 * MAX_BODY {
            *o = Obj {
                head_last: -1,
                body_last: -1,
                ..Default::default()
            };
            return None;
        }
        let (parts, last) = if g.typ == 3 {
            (&mut o.head, &mut o.head_last)
        } else {
            (&mut o.body, &mut o.body_last)
        };
        parts.insert(g.seg_no, seg.to_vec());
        if g.last != 0 {
            *last = g.seg_no;
        }
        if *last >= 0 && parts.keys().next_back().is_some_and(|&k| k > *last) {
            parts.clear();
            *last = -1;
            return None;
        }
        // complete?
        if o.body_last < 0
            || o.body.len() != o.body_last as usize + 1
            || o.head_last < 0
            || o.head.len() != o.head_last as usize + 1
        {
            return None;
        }
        let h: Vec<u8> = o.head.values().flatten().copied().collect();
        let b: Vec<u8> = o.body.values().flatten().copied().collect();
        o.done = true;
        o.body.clear();
        if h.len() < 7 || b.len() > MAX_BODY {
            return None;
        }
        let mut params = [mot::MotParam::default(); 32];
        let mut caption = vec![0u8; h.len() * 3 + 8];
        let hd = mot::parse_header(&h, &mut params, &mut caption)?;
        if hd.body_size != 0 && hd.body_size as usize != b.len() {
            return None;
        }
        let name = if hd.has_name != 0 {
            h.get(hd.name.off as usize..(hd.name.off + hd.name.len) as usize)
                .map(|n| dab_text(15, n))
                .unwrap_or_default()
        } else {
            String::new()
        };
        Some(MotObject {
            content_type: hd.content_type,
            subtype: hd.subtype,
            name,
            body: b,
        })
    }
}

/// Decodes a PNG (subtype 3) or JPEG (subtype 1) picture to RGBA.
pub fn decode_picture(data: &[u8], subtype: i32) -> Option<(u32, u32, Vec<u8>)> {
    let is_png = data.starts_with(&[0x89, b'P', b'N', b'G']);
    let is_jpeg = data.starts_with(&[0xFF, 0xD8]);
    if is_png || (subtype == 3 && !is_jpeg) {
        decode_png(data)
    } else if is_jpeg || subtype == 1 {
        decode_jpeg(data)
    } else {
        None
    }
}

fn decode_png(data: &[u8]) -> Option<(u32, u32, Vec<u8>)> {
    let mut dec = png::Decoder::new(std::io::Cursor::new(data));
    dec.set_transformations(png::Transformations::normalize_to_color8());
    dec.set_limits(png::Limits { bytes: 64 << 20 });
    let mut r = dec.read_info().ok()?;
    let (w, h) = (r.info().width, r.info().height);
    if w == 0 || h == 0 || w > MAX_PICTURE || h > MAX_PICTURE {
        return None;
    }
    let mut buf = vec![0u8; r.output_buffer_size()?];
    let info = r.next_frame(&mut buf).ok()?;
    let px = &buf[..info.buffer_size()];
    let n = (w * h) as usize;
    let mut out = Vec::with_capacity(n * 4);
    match info.color_type {
        png::ColorType::Rgba => out.extend_from_slice(px.get(..n * 4)?),
        png::ColorType::Rgb => {
            for c in px.get(..n * 3)?.chunks_exact(3) {
                out.extend_from_slice(&[c[0], c[1], c[2], 255]);
            }
        }
        png::ColorType::Grayscale => {
            for &g in px.get(..n)? {
                out.extend_from_slice(&[g, g, g, 255]);
            }
        }
        png::ColorType::GrayscaleAlpha => {
            for c in px.get(..n * 2)?.chunks_exact(2) {
                out.extend_from_slice(&[c[0], c[0], c[0], c[1]]);
            }
        }
        png::ColorType::Indexed => return None,
    }
    Some((w, h, out))
}

fn decode_jpeg(data: &[u8]) -> Option<(u32, u32, Vec<u8>)> {
    use zune_jpeg::JpegDecoder;
    use zune_jpeg::zune_core::bytestream::ZCursor;
    use zune_jpeg::zune_core::colorspace::ColorSpace;
    use zune_jpeg::zune_core::options::DecoderOptions;
    let opts = DecoderOptions::default()
        .jpeg_set_out_colorspace(ColorSpace::RGBA)
        .set_max_width(MAX_PICTURE as usize)
        .set_max_height(MAX_PICTURE as usize);
    let mut d = JpegDecoder::new_with_options(ZCursor::new(data), opts);
    let px = d.decode().ok()?;
    let (w, h) = d.dimensions()?;
    let n = w * h * 4;
    (n > 0 && px.len() >= n).then(|| (w as u32, h as u32, px[..n].to_vec()))
}

/// The PAD of the selected service.
#[derive(Default)]
pub struct PadDecoder {
    last_cont: i32,
    last_type: i32,
    group: Vec<u8>,
    group_len: i32,
    collecting: bool,
    dls: Vec<u8>,
    dls_on: bool,
    dls_toggle: i32,
    dls_parts: BTreeMap<i32, Vec<u8>>,
    dls_last: i32,
    dls_charset: i32,
    /// The dynamic label.
    pub label: String,
    mot: MotDecoder,
    /// A new dynamic label, once.
    pub new_label: Option<String>,
    /// A new slide, once.
    pub new_slide: Option<Slide>,
    pub slides: u64,
}

impl PadDecoder {
    pub fn new() -> Self {
        PadDecoder {
            dls_toggle: -1,
            dls_last: -1,
            ..Default::default()
        }
    }

    /// The PAD in a DAB+ access unit (without its CRC).
    pub fn access_unit(&mut self, au: &[u8]) {
        let mut xp = [0u8; 512];
        if let Some(pb) = ppad::pad_from_au(au, &mut xp) {
            let n = (pb.xlen as usize).min(xp.len());
            self.pad(&xp[..n], pb.fpad);
        }
    }

    /// The PAD at the end of an MP2 frame.
    pub fn mp2_frame(&mut self, f: &[u8]) {
        let mut xp = [0u8; 4 + 4 * 48];
        if let Some(pb) = ppad::pad_from_mp2(f, &mut self.last_cont, &mut xp) {
            let n = (pb.xlen as usize).min(xp.len());
            self.pad(&xp[..n], pb.fpad);
        }
    }

    fn pad(&mut self, xp: &[u8], fpad: [u8; 2]) {
        let mut subs = [ppad::PadSub::default(); 5];
        let n = ppad::pad_split(xp, fpad, &mut self.last_type, &mut subs);
        for s in subs.iter().take(n.min(5)) {
            let (o, l) = (s.off as usize, s.len as usize);
            if let Some(d) = xp.get(o..o + l) {
                self.subfield(s.typ, d);
            }
        }
    }

    fn subfield(&mut self, typ: i32, d: &[u8]) {
        match typ {
            1 => {
                let mut len = self.group_len;
                match ppad::dg_length_indicator(d, &mut len) {
                    2 => {
                        self.group_len = len;
                        self.collecting = false;
                    }
                    1 => {
                        self.group_len = 0;
                        self.collecting = false;
                    }
                    _ => {}
                }
            }
            2 | 3 => {
                if typ == 2 {
                    self.dls.clear();
                    self.dls_on = true;
                }
                if !self.dls_on {
                    return;
                }
                self.dls.extend_from_slice(d);
                if self.dls.len() > 64 {
                    self.dls_on = false;
                    return;
                }
                if self.dls.len() >= 2 {
                    let st = ppad::dls_step(&self.dls);
                    if st.action == 2 {
                        self.dls_on = false;
                        let seg = self.dls[..(st.seg_len as usize).min(self.dls.len())].to_vec();
                        self.label_segment(&seg);
                    } else if st.action == 1 {
                        self.dls_on = false;
                    }
                }
            }
            12 | 13 => {
                if typ == 12 {
                    self.group.clear();
                    self.collecting = self.group_len > 0;
                }
                if !self.collecting {
                    return;
                }
                let want = (self.group_len as usize).saturating_sub(self.group.len());
                self.group.extend_from_slice(&d[..d.len().min(want)]);
                if self.group.len() >= self.group_len as usize {
                    let g = std::mem::take(&mut self.group);
                    self.collecting = false;
                    self.group_len = 0;
                    self.data_group(&g);
                }
            }
            _ => {}
        }
    }

    fn label_segment(&mut self, d: &[u8]) {
        let sg = ppad::dl_segment(d);
        if sg.cmd != 0 {
            if sg.code == 1 {
                // clear the display
                self.dls_parts.clear();
                self.dls_last = -1;
                if !self.label.is_empty() {
                    self.label.clear();
                }
            }
            return;
        }
        let text = d.get(2..).unwrap_or(&[]);
        if sg.toggle != self.dls_toggle
            || (sg.first != 0 && self.dls_parts.get(&0).is_some_and(|p| p.as_slice() != text))
        {
            self.dls_parts.clear();
            self.dls_last = -1;
            self.dls_toggle = sg.toggle;
        }
        if sg.first != 0 {
            self.dls_charset = sg.charset;
        }
        self.dls_parts.insert(sg.seg_no, text.to_vec());
        if sg.last != 0 {
            self.dls_last = sg.seg_no;
        }
        if self.dls_last < 0
            || self.dls_parts.len() != self.dls_last as usize + 1
            || !self.dls_parts.contains_key(&0)
        {
            return;
        }
        if self.dls_parts.keys().any(|&k| k > self.dls_last) {
            return;
        }
        let all: Vec<u8> = self.dls_parts.values().flatten().copied().collect();
        let label = dab_text(self.dls_charset, &all);
        if !label.is_empty() && label != self.label {
            self.label = label.clone();
            self.new_label = Some(label);
        }
    }

    fn data_group(&mut self, g: &[u8]) {
        let Some(o) = self.mot.data_group(g) else {
            return;
        };
        if o.content_type != 2 {
            return;
        }
        if let Some((w, h, rgba)) = decode_picture(&o.body, o.subtype) {
            self.slides += 1;
            self.new_slide = Some(Slide {
                name: o.name,
                width: w,
                height: h,
                rgba,
            });
        }
    }
}
