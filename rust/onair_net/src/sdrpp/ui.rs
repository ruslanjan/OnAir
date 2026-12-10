// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The parser of the SDR++ server's user interface description: the draw list elements and the widgets they make.

use super::{
    label_from_id, le16, le32, text, visible_len, UiCounts, Widget, CHECKBOX, COMBO, EL_BOOL, EL_FLOAT, EL_INT, EL_STEP, EL_STRING,
    INPUT_INT, RADIO, SLIDER_FLOAT, SLIDER_INT, ST_BEGIN_DISABLED, ST_CHECKBOX, ST_COMBO, ST_END_DISABLED, ST_FILL_WIDTH, ST_INPUT_INT,
    ST_LEFT_LABEL, ST_RADIO, ST_SAME_LINE, ST_SLIDER_FLOAT, ST_SLIDER_FLOAT_STEPS, ST_SLIDER_INT, ST_TEXT, ST_TEXT_COLORED, TEXT,
};
use crate::Span;

#[derive(Clone, Copy)]
struct El {
    ty: u8,
    step: u8,
    b: bool,
    i: i32,
    f: f32,
    s: Span,
}

/// The element at byte `k` of the draw list as SmGui::DrawList::loadItem reads it, and the offset after it; None when it is cut short or of an unknown type.
fn element(p: &[u8], k: usize) -> Option<(El, usize)> {
    let ty = *p.get(k)?;
    let mut e = El { ty, step: 0, b: false, i: 0, f: 0.0, s: Span::default() };
    let k = k + 1;
    let n = p.len();
    match ty {
        EL_STEP => {
            if k + 2 > n {
                return None;
            }
            e.step = p[k];
            Some((e, k + 2))
        }
        EL_BOOL => {
            if k + 1 > n {
                return None;
            }
            e.b = p[k] != 0;
            Some((e, k + 1))
        }
        EL_INT => {
            if k + 4 > n {
                return None;
            }
            e.i = le32(&p[k..]) as i32;
            Some((e, k + 4))
        }
        EL_FLOAT => {
            if k + 4 > n {
                return None;
            }
            e.f = f32::from_bits(le32(&p[k..]));
            Some((e, k + 4))
        }
        EL_STRING => {
            if k + 2 > n {
                return None;
            }
            let len = le16(&p[k..]) as usize;
            let k = k + 2;
            if k + len > n {
                return None;
            }
            e.s = Span { off: k as u32, len: len as u32 };
            Some((e, k + len))
        }
        _ => None,
    }
}

/// Turns the draw list `p` (the answer to GET_UI / UI_ACTION without its command id) into widgets. `widgets`, `items` (the combo entries, ranges of `p`) and `arena`
/// (generated labels) are the caller's; `UiCounts::ok` is 0 for a list that is cut short or holds an unknown element type, and the counts then tell nothing. When an array
/// is too small `ok` is 0 as well and `arena` is `u32::MAX`; sizes that always suffice: widgets `p.len() / 3 + 1`, items `p.len() + 1`, arena `9 * p.len() + 64`.
pub fn parse_ui(p: &[u8], widgets: &mut [Widget], items: &mut [Span], arena: &mut [u8]) -> UiCounts {
    let bad = UiCounts::default();
    let too_small = UiCounts { arena: u32::MAX, ..UiCounts::default() };
    // pass 1: the whole list must read
    let mut k = 0usize;
    while k < p.len() {
        match element(p, k) {
            Some((_, nk)) => k = nk,
            None => return bad,
        }
    }
    let (mut nw, mut ni, mut na) = (0usize, 0usize, 0usize);
    let mut disabled = 0i32;
    let mut left_label = Span::default();
    let mut k = 0usize;
    while k < p.len() {
        let Some((first, mut next)) = element(p, k) else { return bad };
        if first.ty != EL_STEP {
            return bad; // every step is followed by its arguments, none of which is a step
        }
        let st = first.step;
        let a0 = next;
        let mut args = [El { ty: 0, step: 0, b: false, i: 0, f: 0.0, s: Span::default() }; 6];
        let mut na_args = 0usize;
        while next < p.len() {
            let Some((e, nk)) = element(p, next) else { return bad };
            if e.ty == EL_STEP {
                break;
            }
            if na_args < args.len() {
                args[na_args] = e;
            }
            na_args += 1;
            next = nk;
        }
        k = next;
        let is = |j: usize, t: u8| j < na_args && j < args.len() && args[j].ty == t;
        let mut w = Widget::default();
        let mut widget = false;
        match st {
            ST_BEGIN_DISABLED => disabled += 1,
            ST_END_DISABLED => disabled = (disabled - 1).max(0),
            ST_LEFT_LABEL => {
                if is(0, EL_STRING) {
                    left_label = args[0].s;
                }
            }
            ST_COMBO => {
                if is(0, EL_STRING) && is(1, EL_INT) && is(2, EL_STRING) {
                    w.kind = COMBO;
                    w.id = args[0].s;
                    w.i = args[1].i;
                    w.items_first = ni as u32;
                    // ImGui's "a\0b\0c\0" list
                    let list = text(p, args[2].s);
                    let base = args[2].s.off as usize;
                    let mut q = 0usize;
                    while q < list.len() {
                        let z = list[q..].iter().position(|&c| c == 0).map(|z| z + q);
                        let end = z.unwrap_or(list.len());
                        if ni >= items.len() {
                            return too_small;
                        }
                        items[ni] = Span { off: (base + q) as u32, len: (end - q) as u32 };
                        ni += 1;
                        if z.is_none() {
                            break;
                        }
                        q = end + 1;
                    }
                    w.items_count = ni as u32 - w.items_first;
                    widget = true;
                }
            }
            ST_CHECKBOX | ST_RADIO => {
                if is(0, EL_STRING) && is(1, EL_BOOL) {
                    w.kind = if st == ST_CHECKBOX { CHECKBOX } else { RADIO };
                    w.id = args[0].s;
                    w.b = args[1].b as u32;
                    widget = true;
                }
            }
            ST_SLIDER_INT => {
                if is(0, EL_STRING) && is(1, EL_INT) && is(2, EL_INT) && is(3, EL_INT) {
                    w.kind = SLIDER_INT;
                    w.id = args[0].s;
                    w.value = args[1].i as f64;
                    w.min_v = args[2].i as f64;
                    w.max_v = args[3].i as f64;
                    w.step = 1.0;
                    widget = true;
                }
            }
            ST_SLIDER_FLOAT_STEPS => {
                if is(0, EL_STRING) && is(1, EL_FLOAT) && is(2, EL_FLOAT) && is(3, EL_FLOAT) && is(4, EL_FLOAT) {
                    w.kind = SLIDER_FLOAT;
                    w.id = args[0].s;
                    w.value = args[1].f as f64;
                    w.min_v = args[2].f as f64;
                    w.max_v = args[3].f as f64;
                    w.step = args[4].f as f64;
                    widget = true;
                }
            }
            ST_SLIDER_FLOAT => {
                if is(0, EL_STRING) && is(1, EL_FLOAT) && is(2, EL_FLOAT) && is(3, EL_FLOAT) {
                    w.kind = SLIDER_FLOAT;
                    w.id = args[0].s;
                    w.value = args[1].f as f64;
                    w.min_v = args[2].f as f64;
                    w.max_v = args[3].f as f64;
                    w.step = 0.0;
                    widget = true;
                }
            }
            ST_INPUT_INT => {
                if is(0, EL_STRING) && is(1, EL_INT) && is(2, EL_INT) {
                    w.kind = INPUT_INT;
                    w.id = args[0].s;
                    w.value = args[1].i as f64;
                    w.step = args[2].i.max(1) as f64;
                    widget = true;
                }
            }
            ST_TEXT | ST_TEXT_COLORED => {
                // the last non-empty string among all the arguments
                let mut q = a0;
                while q < k {
                    let Some((e, nq)) = element(p, q) else { break };
                    if e.ty == EL_STRING && e.s.len > 0 {
                        w.kind = TEXT;
                        w.label = e.s;
                        widget = true;
                    }
                    q = nq;
                }
            }
            _ => {} // layout steps (columns, groups, tables, popups), buttons, text inputs: nothing to drive
        }
        if widget {
            w.disabled = (disabled > 0) as u32;
            if w.kind != TEXT {
                let id = text(p, w.id);
                let vis = visible_len(id);
                if left_label.len > 0 {
                    w.label = left_label;
                } else if vis > 0 && w.kind != RADIO {
                    w.label = Span { off: w.id.off, len: vis as u32 };
                } else {
                    let m = label_from_id(id, &mut arena[na..]);
                    if m == usize::MAX {
                        return too_small;
                    }
                    w.label = Span { off: na as u32, len: m as u32 };
                    w.label_in_arena = 1;
                    na += m;
                }
            }
            if nw >= widgets.len() {
                return too_small;
            }
            widgets[nw] = w;
            nw += 1;
        }
        if st != ST_LEFT_LABEL && st != ST_FILL_WIDTH && st != ST_SAME_LINE && st != ST_BEGIN_DISABLED && st != ST_END_DISABLED {
            left_label = Span::default();
        }
    }
    UiCounts { ok: 1, widgets: nw as u32, items: ni as u32, arena: na as u32 }
}
