// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Windows in the phone layout. A phone screen is too small for a window
//! that the user moves and sizes, so each window is a "sheet": it has the
//! position and the size of the page (between the top bar and the tab row),
//! its content scrolls, and its title bar with the Close button stays on the
//! screen. A tap on a tab of the tab row closes the sheets.

use egui::{Context, Id, Rect, Window, vec2};

/// Height that the title bar and the frame of a window take, points.
const CHROME_H: f32 = 26.0;
/// Width that the frame of a window takes, points.
const CHROME_W: f32 = 16.0;

fn key() -> Id {
    Id::unique("phone-sheet-area")
}

/// Sets the area of the page for this frame (`None`: the desktop layout).
pub fn set_area(ctx: &Context, area: Option<Rect>) {
    ctx.data_mut(|d| match area {
        Some(r) => {
            d.insert_temp(key(), r);
        }
        None => d.remove::<Rect>(key()),
    });
}

/// The area of the page in the phone layout (`None` in the desktop layout).
pub fn area(ctx: &Context) -> Option<Rect> {
    ctx.data(|d| d.get_temp::<Rect>(key()))
}

/// The size of the content of a sheet in `area`.
pub fn content_size(area: Rect) -> egui::Vec2 {
    vec2((area.width() - CHROME_W).max(120.0), (area.height() - CHROME_H).max(120.0))
}

/// Makes `window` a sheet in the phone layout. In the desktop layout the
/// window does not change.
pub fn sheet<'a>(ctx: &Context, window: Window<'a>) -> Window<'a> {
    let Some(area) = area(ctx) else {
        return window;
    };
    window
        .pivot(egui::Align2::LEFT_TOP)
        .fixed_pos(area.min)
        .fixed_size(content_size(area))
        .collapsible(false)
        .scroll([true, true])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_sheet_fits_the_page() {
        let ctx = Context::default();
        assert!(area(&ctx).is_none());
        let page = Rect::from_min_size(egui::pos2(0.0, 90.0), vec2(390.0, 600.0));
        set_area(&ctx, Some(page));
        assert_eq!(area(&ctx), Some(page));
        let s = content_size(page);
        assert!(s.x < page.width() && s.y < page.height());
        set_area(&ctx, None);
        assert!(area(&ctx).is_none());
    }
}
