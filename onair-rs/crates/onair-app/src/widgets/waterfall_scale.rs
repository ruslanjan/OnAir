// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The scales on the waterfall, as in the C++ app: the age of the rows at
//! the left ("seconds ago") and the colour bar with its dB range at the
//! right. They are painted over the picture; they take no input.

use crate::colormap::ColorMap;
use egui::{Align2, Color32, FontId, Painter, Rect, Stroke, pos2, vec2};

/// Least distance between two time labels, in points.
const TICK_GAP: f32 = 44.0;
const STEPS: [f32; 9] = [1.0, 2.0, 5.0, 10.0, 15.0, 30.0, 60.0, 120.0, 300.0];

/// The time labels of a waterfall `height` points high whose rows go down
/// by `pt_per_sec` points each second: (distance from the top in points,
/// seconds ago). The newest row (0 s) has no label.
pub fn time_ticks(height: f32, pt_per_sec: f32) -> Vec<(f32, f32)> {
    if !(height > 0.0 && pt_per_sec > 0.0 && pt_per_sec.is_finite()) {
        return Vec::new();
    }
    let step = STEPS
        .iter()
        .copied()
        .find(|s| s * pt_per_sec >= TICK_GAP)
        .unwrap_or(600.0);
    (1..)
        .map(|i| i as f32 * step)
        .map(|s| (s * pt_per_sec, s))
        .take_while(|t| t.0 < height - 6.0)
        .take(64)
        .collect()
}

/// "5", "90", "2 min".
pub fn age_text(seconds: f32) -> String {
    if seconds >= 120.0 {
        format!("{:.0} min", seconds / 60.0)
    } else {
        format!("{seconds:.0}")
    }
}

/// Paint both scales into the waterfall's `rect`. `rows_per_sec`: spectrum
/// rows the engine makes each second; a row is one physical pixel high.
pub fn paint_scales(
    painter: &Painter,
    rect: Rect,
    map: ColorMap,
    range: (f32, f32),
    rows_per_sec: f32,
    pixels_per_point: f32,
) {
    if rect.height() < 60.0 || rect.width() < 160.0 {
        return;
    }
    let font = FontId::proportional(11.0);
    let text = Color32::from_gray(215);
    let shade = Color32::from_black_alpha(150);
    let label = |pos, anchor, t: String| {
        let r = painter.text(pos, anchor, &t, font.clone(), Color32::TRANSPARENT);
        painter.rect_filled(r.expand2(vec2(2.0, 0.0)), 2.0, shade);
        painter.text(pos, anchor, t, font.clone(), text);
    };

    // the age of the rows
    let x = rect.left() + 4.0;
    label(
        pos2(x, rect.top() + 3.0),
        Align2::LEFT_TOP,
        "seconds ago".to_owned(),
    );
    for (dy, s) in time_ticks(rect.height(), rows_per_sec / pixels_per_point.max(0.1)) {
        let y = rect.top() + dy;
        painter.line_segment(
            [pos2(rect.left(), y), pos2(rect.left() + 5.0, y)],
            Stroke::new(1.0, text),
        );
        label(pos2(x + 4.0, y), Align2::LEFT_CENTER, age_text(s));
    }

    // the colour bar: the top of the range at the top
    let h = (rect.height() - 50.0).clamp(30.0, 130.0);
    let bar = Rect::from_min_size(pos2(rect.right() - 16.0, rect.top() + 34.0), vec2(8.0, h));
    painter.rect_filled(bar.expand(1.0), 0.0, Color32::BLACK);
    let steps = h.round().max(1.0) as usize;
    for i in 0..steps {
        let v = 1.0 - i as f32 / (steps - 1).max(1) as f32;
        let y = bar.top() + i as f32 * h / steps as f32;
        painter.rect_filled(
            Rect::from_min_size(
                pos2(bar.left(), y),
                vec2(bar.width(), h / steps as f32 + 0.5),
            ),
            0.0,
            map.color(v),
        );
    }
    label(
        pos2(bar.left() - 3.0, bar.top() - 16.0),
        Align2::RIGHT_TOP,
        "dB".to_owned(),
    );
    label(
        pos2(bar.left() - 3.0, bar.top()),
        Align2::RIGHT_TOP,
        format!("{:.0}", range.1),
    );
    label(
        pos2(bar.left() - 3.0, bar.bottom()),
        Align2::RIGHT_BOTTOM,
        format!("{:.0}", range.0),
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ticks_are_far_enough_apart_and_inside() {
        // 30 rows per second at one pixel per point: 5 s is 150 points
        let t = time_ticks(400.0, 30.0);
        assert_eq!(
            t.iter().map(|x| x.1).collect::<Vec<_>>(),
            [2.0, 4.0, 6.0, 8.0, 10.0, 12.0]
        );
        assert!(t.windows(2).all(|w| w[1].0 - w[0].0 >= TICK_GAP));
        assert!(t.iter().all(|x| x.0 < 400.0));
        // a slow waterfall gets wider steps
        assert_eq!(time_ticks(400.0, 2.0).first().map(|x| x.1), Some(30.0));
        assert!(
            time_ticks(0.0, 30.0).is_empty()
                && time_ticks(400.0, 0.0).is_empty()
                && time_ticks(400.0, f32::NAN).is_empty()
        );
        assert_eq!(age_text(5.0), "5");
        assert_eq!(age_text(180.0), "3 min");
    }
}
