// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The tree in a rectangle: the box of each leaf, the bars between them,
//! and the drop targets.

use super::tree::{Kind, Node, Zone, clamp_ratio};

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Rect {
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
}

impl Rect {
    pub fn contains(&self, px: f32, py: f32) -> bool {
        px >= self.x && py >= self.y && px < self.x + self.w && py < self.y + self.h
    }
}

/// A leaf with its place. Only the alive tabs are here.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct LeafBox {
    pub r: Rect,
    pub tabs: Vec<String>,
    /// Index into `tabs`.
    pub active: usize,
}

/// The bar between the two children of a split.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct SplitBar {
    pub r: Rect,
    /// A bar between a left and a right child (it moves sideways).
    pub vertical: bool,
    /// The extent of the split along the drag axis.
    pub origin: f32,
    pub len: f32,
    /// Child indices from the root to the split.
    pub path: Vec<u8>,
}

/// Lay the tree out in `r`. Only panels for which `alive` is true take
/// space: a closed panel keeps its place in the tree for when it opens
/// again, and a subtree with nothing alive gives its space to its sibling.
pub fn layout(
    root: &Node,
    r: Rect,
    gap: f32,
    alive: &dyn Fn(&str) -> bool,
    leaves: &mut Vec<LeafBox>,
    bars: &mut Vec<SplitBar>,
) {
    leaves.clear();
    bars.clear();
    let mut path = Vec::new();
    rec(root, r, gap, alive, leaves, bars, &mut path);
}

fn rec(
    n: &Node,
    r: Rect,
    gap: f32,
    alive: &dyn Fn(&str) -> bool,
    leaves: &mut Vec<LeafBox>,
    bars: &mut Vec<SplitBar>,
    path: &mut Vec<u8>,
) {
    if n.kind == Kind::Leaf {
        let mut b = LeafBox {
            r,
            ..LeafBox::default()
        };
        for (i, t) in n.tabs.iter().enumerate() {
            if !alive(t) {
                continue;
            }
            if i == n.active {
                b.active = b.tabs.len();
            }
            b.tabs.push(t.clone());
        }
        if !b.tabs.is_empty() {
            leaves.push(b);
        }
        return;
    }
    if n.kids.len() != 2 {
        return;
    }
    let (a0, a1) = (n.kids[0].any_alive(alive), n.kids[1].any_alive(alive));
    if !a0 && !a1 {
        return;
    }
    if a0 != a1 {
        let k = if a0 { 0 } else { 1 };
        path.push(k);
        rec(&n.kids[k as usize], r, gap, alive, leaves, bars, path);
        path.pop();
        return;
    }
    let h = n.kind == Kind::SplitH;
    let len = if h { r.w } else { r.h };
    let g = gap.min(len.max(0.0));
    let first = ((len - g) * clamp_ratio(n.ratio)).floor();
    let (mut r0, mut r1, mut bar) = (r, r, r);
    if h {
        r0.w = first;
        r1.x = r.x + first + g;
        r1.w = (r.w - first - g).max(0.0);
        bar.x = r.x + first;
        bar.w = g;
    } else {
        r0.h = first;
        r1.y = r.y + first + g;
        r1.h = (r.h - first - g).max(0.0);
        bar.y = r.y + first;
        bar.h = g;
    }
    bars.push(SplitBar {
        r: bar,
        vertical: h,
        origin: if h { r.x } else { r.y },
        len,
        path: path.clone(),
    });
    for (k, rk) in [(0u8, r0), (1u8, r1)] {
        path.push(k);
        rec(&n.kids[k as usize], rk, gap, alive, leaves, bars, path);
        path.pop();
    }
}

/// A bar dragged to pixel `pos`: the new ratio for a split of extent
/// `origin .. origin + len`. Each side keeps `min_px` (or half when there
/// is no room for that).
pub fn ratio_at(pos: f32, origin: f32, len: f32, min_px: f32) -> f32 {
    if len.is_nan() || len <= 0.0 {
        return 0.5;
    }
    let (mut lo, mut hi) = (min_px / len, 1.0 - min_px / len);
    if lo > hi {
        (lo, hi) = (0.5, 0.5);
    }
    clamp_ratio(((pos - origin) / len).clamp(lo, hi))
}

/// A drop target: a square of side `size`. Inside a leaf the five targets
/// make a cross at its centre; on the dock space (`outer`) four targets are
/// at the middle of each edge.
pub fn zone_rect(r: Rect, z: Zone, size: f32, outer: bool) -> Rect {
    let (cx, cy) = (r.x + r.w * 0.5 - size * 0.5, r.y + r.h * 0.5 - size * 0.5);
    let (m, step) = (size * 0.25, size * 1.2);
    let (x, y) = match (z, outer) {
        (Zone::Left, true) => (r.x + m, cy),
        (Zone::Left, false) => (cx - step, cy),
        (Zone::Right, true) => (r.x + r.w - m - size, cy),
        (Zone::Right, false) => (cx + step, cy),
        (Zone::Top, true) => (cx, r.y + m),
        (Zone::Top, false) => (cx, cy - step),
        (Zone::Bottom, true) => (cx, r.y + r.h - m - size),
        (Zone::Bottom, false) => (cx, cy + step),
        (Zone::Centre, true) => return Rect::default(),
        (Zone::Centre, false) => (cx, cy),
    };
    Rect {
        x,
        y,
        w: size,
        h: size,
    }
}

/// The zone under the point.
pub fn hit_test(r: Rect, px: f32, py: f32, size: f32, outer: bool) -> Option<Zone> {
    [
        Zone::Centre,
        Zone::Left,
        Zone::Right,
        Zone::Top,
        Zone::Bottom,
    ]
    .into_iter()
    .find(|&z| !(outer && z == Zone::Centre) && zone_rect(r, z, size, outer).contains(px, py))
}

/// Where a panel dropped on zone `z` of `r` goes.
pub fn preview_rect(r: Rect, z: Zone, share: f32) -> Rect {
    let s = clamp_ratio(share);
    let (w, h) = ((r.w * s).floor(), (r.h * s).floor());
    match z {
        Zone::Left => Rect { w, ..r },
        Zone::Right => Rect {
            x: r.x + r.w - w,
            w,
            ..r
        },
        Zone::Top => Rect { h, ..r },
        Zone::Bottom => Rect {
            y: r.y + r.h - h,
            h,
            ..r
        },
        Zone::Centre => r,
    }
}
