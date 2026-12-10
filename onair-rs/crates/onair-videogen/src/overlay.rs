// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The overlay of the generator: blocks (a logo, free text, rolling text, the value of a setting) placed on the
//! picture. The layout is kept as text in the format of the C++ app's `videogen_overlay.txt`.
use crate::params::{PARAMS, Param};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BlockKind {
    Logo,
    Param,
    Text,
    Rolling,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Block {
    pub kind: BlockKind,
    /// `Param`: which parameter.
    pub param: Param,
    /// `Text` / `Rolling`: the text; `Param`: the label in front of the value; `Logo`: the picture file.
    pub text: String,
    /// The top-left corner as a part of the picture width / height (the layout survives a change of resolution).
    pub x: f32,
    pub y: f32,
    /// `Logo`: its box; `Rolling`: the width of the band (the height follows the font).
    pub w: f32,
    pub h: f32,
    /// Text height in pixels of the encoded picture.
    pub font_px: f32,
    /// Text colour, 0xAABBGGRR.
    pub color: u32,
    /// A half-transparent dark box behind the text.
    pub background: bool,
    /// `Rolling`: 0 left to right, 1 right to left.
    pub direction: i32,
    /// `Rolling`: speed in characters per second.
    pub chars_per_sec: f32,
}

impl Default for Block {
    fn default() -> Self {
        Block {
            kind: BlockKind::Text,
            param: Param::VideoCodec,
            text: String::new(),
            x: 0.05,
            y: 0.05,
            w: 0.2,
            h: 0.15,
            font_px: 24.0,
            color: 0xFFFF_FFFF,
            background: true,
            direction: 0,
            chars_per_sec: 1.0,
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Layout {
    pub blocks: Vec<Block>,
}

impl Layout {
    /// True when the overlay looks the same at every moment (no rolling text).
    pub fn is_static(&self) -> bool {
        !self.blocks.iter().any(|b| b.kind == BlockKind::Rolling)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Rect {
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
}

fn escape(s: &str) -> String {
    s.replace('\\', "\\\\").replace('\n', "\\n")
}

fn unescape(s: &str) -> String {
    let mut o = String::with_capacity(s.len());
    let mut it = s.chars();
    while let Some(c) = it.next() {
        if c == '\\' {
            match it.next() {
                Some('n') => o.push('\n'),
                Some(x) => o.push(x),
                None => o.push('\\'),
            }
        } else {
            o.push(c);
        }
    }
    o
}

/// "key=value" lines, one block after a "[block]" line.
pub fn save_layout(l: &Layout) -> String {
    let mut o = String::new();
    for b in &l.blocks {
        o += &format!(
            "[block]\nkind={}\nparam={}\ntext={}\nx={}\ny={}\nw={}\nh={}\nfont={}\ncolor={}\nbg={}\ndir={}\ncps={}\n",
            b.kind as i32,
            b.param as i32,
            escape(&b.text),
            b.x,
            b.y,
            b.w,
            b.h,
            b.font_px,
            b.color,
            b.background as i32,
            b.direction,
            b.chars_per_sec
        );
    }
    o
}

pub fn load_layout(text: &str) -> Layout {
    let mut l = Layout::default();
    for line in text.lines() {
        if line == "[block]" {
            l.blocks.push(Block::default());
            continue;
        }
        let Some(b) = l.blocks.last_mut() else {
            continue;
        };
        let Some((k, v)) = line.split_once('=') else {
            continue;
        };
        let d: f64 = v.trim().parse().unwrap_or(0.0);
        let i = d as i64;
        match k {
            "kind" => {
                b.kind = [
                    BlockKind::Logo,
                    BlockKind::Param,
                    BlockKind::Text,
                    BlockKind::Rolling,
                ][i.clamp(0, 3) as usize]
            }
            "param" => b.param = PARAMS[i.clamp(0, PARAMS.len() as i64 - 1) as usize],
            "text" => b.text = unescape(v),
            "x" => b.x = d.clamp(-1.0, 2.0) as f32,
            "y" => b.y = d.clamp(-1.0, 2.0) as f32,
            "w" => b.w = d.clamp(0.01, 1.0) as f32,
            "h" => b.h = d.clamp(0.01, 1.0) as f32,
            "font" => b.font_px = d.clamp(6.0, 200.0) as f32,
            "color" => b.color = v.trim().parse::<u32>().unwrap_or(0xFFFF_FFFF),
            "bg" => b.background = i != 0,
            "dir" => b.direction = i.clamp(0, 1) as i32,
            "cps" => b.chars_per_sec = d.clamp(0.1, 100.0) as f32,
            _ => {}
        }
    }
    l
}

/// Magnetic snapping in picture pixels: `r` moved so that an edge or the centre lands on an edge of another block
/// (side by side or aligned), of the picture or on its centre line, when it is within `dist`.
pub fn snap_rect(mut r: Rect, others: &[Rect], w: f32, h: f32, dist: f32) -> Rect {
    let mut xs = vec![0.0, w - r.w, w / 2.0 - r.w / 2.0];
    let mut ys = vec![0.0, h - r.h, h / 2.0 - r.h / 2.0];
    for o in others {
        xs.extend_from_slice(&[
            o.x,
            o.x + o.w,
            o.x - r.w,
            o.x + o.w - r.w,
            o.x + o.w / 2.0 - r.w / 2.0,
        ]);
        ys.extend_from_slice(&[
            o.y,
            o.y + o.h,
            o.y - r.h,
            o.y + o.h - r.h,
            o.y + o.h / 2.0 - r.h / 2.0,
        ]);
    }
    let best = |v: f32, c: &[f32]| {
        let (mut b, mut bd) = (v, dist);
        for x in c {
            if (x - v).abs() <= bd {
                bd = (x - v).abs();
                b = *x;
            }
        }
        b
    };
    r.x = best(r.x, &xs);
    r.y = best(r.y, &ys);
    r
}
