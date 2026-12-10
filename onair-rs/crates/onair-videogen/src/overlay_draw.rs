// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Draws an overlay layout into an RGBA picture: text with the `fontdue` rasteriser, the logo with the `image`
//! decoders. One renderer per thread (it keeps glyph and logo caches).
use crate::media::load_picture;
use crate::overlay::{Block, BlockKind, Layout, Rect};
use crate::params::{Settings, param_value};
use crate::picture::scale_rgba;
use std::collections::HashMap;

struct Glyph {
    w: usize,
    h: usize,
    xoff: i32,
    yoff: i32,
    adv: f32,
    bits: Vec<u8>,
}

struct Logo {
    path: String,
    w: usize,
    h: usize,
    /// Scaled into its box, straight alpha; `None`: the file could not be read.
    rgba: Option<Vec<u8>>,
}

/// A decoded picture file: width, height, RGBA.
type Picture = (usize, usize, Vec<u8>);

#[derive(Default)]
pub struct OverlayRenderer {
    font: Option<fontdue::Font>,
    glyphs: HashMap<(char, i32), Glyph>,
    logos: Vec<Logo>,
    /// The last logo file decoded, kept so that a new size does not read it again.
    src: Option<(String, Option<Picture>)>,
}

/// Straight alpha "over" of one colour (0xAABBGGRR) with coverage 0..255 onto an RGBA pixel.
#[inline]
fn over(d: &mut [u8], abgr: u32, cover: i32) {
    let sa = ((abgr >> 24) & 0xFF) as i32 * cover / 255;
    if sa <= 0 {
        return;
    }
    let (sr, sg, sb) = (
        (abgr & 0xFF) as i32,
        ((abgr >> 8) & 0xFF) as i32,
        ((abgr >> 16) & 0xFF) as i32,
    );
    let da = d[3] as i32;
    let oa = sa + da * (255 - sa) / 255;
    if oa <= 0 {
        return;
    }
    d[0] = ((sr * sa + d[0] as i32 * da * (255 - sa) / 255) / oa) as u8;
    d[1] = ((sg * sa + d[1] as i32 * da * (255 - sa) / 255) / oa) as u8;
    d[2] = ((sb * sa + d[2] as i32 * da * (255 - sa) / 255) / oa) as u8;
    d[3] = oa as u8;
}

fn fill_rect(rgba: &mut [u8], w: usize, h: usize, r: Rect, abgr: u32) {
    let (x0, x1) = (
        (r.x.floor() as i64).max(0) as usize,
        ((r.x + r.w).ceil() as i64).clamp(0, w as i64) as usize,
    );
    let (y0, y1) = (
        (r.y.floor() as i64).max(0) as usize,
        ((r.y + r.h).ceil() as i64).clamp(0, h as i64) as usize,
    );
    for y in y0..y1 {
        for x in x0..x1 {
            over(&mut rgba[(y * w + x) * 4..(y * w + x) * 4 + 4], abgr, 255);
        }
    }
}

impl OverlayRenderer {
    pub fn new() -> Self {
        Self::default()
    }

    /// A TrueType or OpenType font. False when it is not one; text is then not drawn.
    pub fn set_font(&mut self, data: &[u8]) -> bool {
        self.font = fontdue::Font::from_bytes(data, fontdue::FontSettings::default()).ok();
        self.glyphs.clear();
        self.font.is_some()
    }

    pub fn has_font(&self) -> bool {
        self.font.is_some()
    }

    /// (ascent, line height) at `px`.
    fn metrics(&self, px: f32) -> (f32, f32) {
        self.font
            .as_ref()
            .and_then(|f| f.horizontal_line_metrics(px))
            .map_or((px, px * 1.2), |m| (m.ascent, m.new_line_size))
    }

    fn glyph(&mut self, c: char, px: f32) -> Option<&Glyph> {
        let key = (c, (px * 4.0).round() as i32);
        if !self.glyphs.contains_key(&key) {
            let font = self.font.as_ref()?;
            if self.glyphs.len() > 4000 {
                self.glyphs.clear();
            }
            let (m, bits) = font.rasterize(c, px);
            let g = Glyph {
                w: m.width,
                h: m.height,
                xoff: m.xmin,
                yoff: -(m.ymin + m.height as i32),
                adv: m.advance_width,
                bits,
            };
            self.glyphs.insert(key, g);
        }
        self.glyphs.get(&key)
    }

    pub fn text_width(&mut self, s: &str, px: f32) -> f32 {
        if self.font.is_none() {
            return 0.55 * px * s.chars().count() as f32;
        }
        s.chars()
            .map(|c| self.glyph(c, px).map_or(0.0, |g| g.adv))
            .sum()
    }

    /// One line with its top-left at (`x`, `y`); only the part inside `clip` is drawn.
    #[allow(clippy::too_many_arguments)]
    fn draw_line(
        &mut self,
        rgba: &mut [u8],
        w: usize,
        h: usize,
        s: &str,
        px: f32,
        x: f32,
        y: f32,
        col: u32,
        clip: Rect,
    ) {
        if self.font.is_none() {
            return;
        }
        let (asc, _) = self.metrics(px);
        let (cx0, cx1) = (
            (clip.x as i64).max(0),
            ((clip.x + clip.w) as i64).min(w as i64),
        );
        let (cy0, cy1) = (
            (clip.y as i64).max(0),
            ((clip.y + clip.h) as i64).min(h as i64),
        );
        let mut pen = x;
        for c in s.chars() {
            let Some(g) = self.glyph(c, px) else { continue };
            let (gx, gy) = (
                pen.round() as i64 + g.xoff as i64,
                (y + asc).round() as i64 + g.yoff as i64,
            );
            pen += g.adv;
            if gx >= cx1 || gx + g.w as i64 <= cx0 {
                continue;
            }
            for r in 0..g.h {
                let yy = gy + r as i64;
                if yy < cy0 || yy >= cy1 {
                    continue;
                }
                for k in 0..g.w {
                    let xx = gx + k as i64;
                    let a = g.bits[r * g.w + k];
                    if a != 0 && xx >= cx0 && xx < cx1 {
                        let i = (yy as usize * w + xx as usize) * 4;
                        over(&mut rgba[i..i + 4], col, a as i32);
                    }
                }
            }
        }
    }

    /// The logo of `path` fitted inside a `w` x `h` box, centred, keeping its own proportions.
    fn logo(&mut self, path: &str, w: usize, h: usize) -> Option<&[u8]> {
        if let Some(i) = self
            .logos
            .iter()
            .position(|l| l.path == path && l.w == w && l.h == h)
        {
            return self.logos[i].rgba.as_deref();
        }
        if self.logos.len() > 8 {
            self.logos.remove(0);
        }
        if self.src.as_ref().is_none_or(|s| s.0 != path) {
            self.src = Some((path.to_string(), load_picture(path).ok()));
        }
        let mut rgba = None;
        if let Some((_, Some((sw, sh, src)))) = &self.src
            && w > 0
            && h > 0
        {
            let s = (w as f64 / *sw as f64).min(h as f64 / *sh as f64);
            let dw = ((*sw as f64 * s).round() as usize).clamp(1, w);
            let dh = ((*sh as f64 * s).round() as usize).clamp(1, h);
            let scaled = scale_rgba(src, *sw, 0, 0, *sw, *sh, dw, dh);
            let mut out = vec![0u8; w * h * 4];
            let (ox, oy) = ((w - dw) / 2, (h - dh) / 2);
            for y in 0..dh {
                let d = ((oy + y) * w + ox) * 4;
                out[d..d + dw * 4].copy_from_slice(&scaled[y * dw * 4..(y + 1) * dw * 4]);
            }
            rgba = Some(out);
        }
        self.logos.push(Logo {
            path: path.to_string(),
            w,
            h,
            rgba,
        });
        self.logos.last().and_then(|l| l.rgba.as_deref())
    }

    /// The text a block shows (`Param`: "label: value").
    pub fn block_text(b: &Block, s: &Settings) -> String {
        match b.kind {
            BlockKind::Param if b.text.is_empty() => param_value(b.param, s),
            BlockKind::Param => format!("{}: {}", b.text, param_value(b.param, s)),
            BlockKind::Logo => String::new(),
            _ => b.text.clone(),
        }
    }

    /// The rectangle of a block in pixels of a `w` x `h` picture.
    pub fn block_rect(&mut self, b: &Block, s: &Settings, w: usize, h: usize) -> Rect {
        let (x, y) = (b.x * w as f32, b.y * h as f32);
        let px = b.font_px;
        let pad = (px * 0.25).round();
        let (_, lh) = self.metrics(px);
        match b.kind {
            BlockKind::Logo => Rect {
                x,
                y,
                w: b.w * w as f32,
                h: b.h * h as f32,
            },
            BlockKind::Rolling => Rect {
                x,
                y,
                w: b.w * w as f32,
                h: lh + 2.0 * pad,
            },
            _ => {
                let text = Self::block_text(b, s);
                let lines: Vec<&str> = text.split('\n').collect();
                let tw = lines
                    .iter()
                    .map(|l| self.text_width(l, px))
                    .fold(0f32, f32::max);
                Rect {
                    x,
                    y,
                    w: px.max(tw) + 2.0 * pad,
                    h: lh * lines.len() as f32 + 2.0 * pad,
                }
            }
        }
    }

    /// Clears `rgba` (`w` x `h` x 4, straight alpha) and draws every block; `t` is the time in seconds (rolling text).
    pub fn render(
        &mut self,
        l: &Layout,
        s: &Settings,
        t: f64,
        w: usize,
        h: usize,
        rgba: &mut Vec<u8>,
    ) {
        rgba.clear();
        rgba.resize(w * h * 4, 0);
        const BG: u32 = 0x9900_0000;
        for b in &l.blocks {
            let r = self.block_rect(b, s, w, h);
            if b.kind == BlockKind::Logo {
                let (lw, lh) = (r.w.round() as usize, r.h.round() as usize);
                let (x0, y0) = (r.x.round() as i64, r.y.round() as i64);
                let Some(lg) = self.logo(&b.text, lw, lh) else {
                    continue;
                };
                for y in 0..lh {
                    let yy = y0 + y as i64;
                    if yy < 0 || yy >= h as i64 {
                        continue;
                    }
                    for x in 0..lw {
                        let xx = x0 + x as i64;
                        let sp = &lg[(y * lw + x) * 4..(y * lw + x) * 4 + 4];
                        if sp[3] == 0 || xx < 0 || xx >= w as i64 {
                            continue;
                        }
                        let col =
                            sp[0] as u32 | (sp[1] as u32) << 8 | (sp[2] as u32) << 16 | 0xFF00_0000;
                        let i = (yy as usize * w + xx as usize) * 4;
                        over(&mut rgba[i..i + 4], col, sp[3] as i32);
                    }
                }
                continue;
            }
            if b.background {
                fill_rect(rgba, w, h, r, BG);
            }
            let px = b.font_px;
            let pad = (px * 0.25).round();
            let (_, lh) = self.metrics(px);
            if b.kind == BlockKind::Rolling {
                // the text runs through the band and comes back when it has left it
                let tw = self.text_width(&b.text, px);
                let n = b.text.chars().count().max(1) as f32;
                let speed = b.chars_per_sec.max(0.1) * tw / n;
                let span = r.w + tw;
                let off = if span > 0.0 {
                    (t * speed as f64).rem_euclid(span as f64) as f32
                } else {
                    0.0
                };
                let tx = if b.direction == 0 {
                    r.x - tw + off
                } else {
                    r.x + r.w - off
                };
                self.draw_line(rgba, w, h, &b.text, px, tx, r.y + pad, b.color, r);
                continue;
            }
            let text = Self::block_text(b, s);
            for (i, line) in text.split('\n').enumerate() {
                self.draw_line(
                    rgba,
                    w,
                    h,
                    line,
                    px,
                    r.x + pad,
                    r.y + pad + lh * i as f32,
                    b.color,
                    r,
                );
            }
        }
    }
}
