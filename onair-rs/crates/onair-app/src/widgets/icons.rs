// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small icons painted with lines (no icon font to load): the play and
//! stop signs of the Start button, the loudspeaker of Mute and the signs of
//! the workspace tabs. [`icon_button`] is a button with an icon, with or
//! without a text, that keeps its name for screen readers and tests.

use egui::{
    Color32, Painter, Pos2, Rect, Response, Sense, Shape, Stroke, Ui, Vec2, WidgetInfo, pos2, vec2,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Icon {
    Play,
    Stop,
    Speaker,
    SpeakerOff,
    /// Receive: an antenna with waves.
    Rx,
    /// Transmit: a radio set.
    Tx,
    /// Amateur radio: a wave.
    Ham,
    /// Scan: a target.
    Scan,
    Plus,
    Close,
}

/// Paint `icon` centred in `rect` (it uses the smaller side).
pub fn paint_icon(p: &Painter, rect: Rect, icon: Icon, color: Color32) {
    let c = rect.center();
    let r = rect.width().min(rect.height()) * 0.5;
    let at = |x: f32, y: f32| pos2(c.x + x * r, c.y + y * r);
    let line = Stroke::new((r * 0.16).max(1.2), color);
    let arc = |centre: Pos2, radius: f32, from: f32, to: f32| {
        let pts: Vec<Pos2> = (0..=10)
            .map(|i| from + (to - from) * i as f32 / 10.0)
            .map(|a| centre + vec2(a.cos(), a.sin()) * radius)
            .collect();
        Shape::line(pts, line)
    };
    match icon {
        Icon::Play => {
            p.add(Shape::convex_polygon(
                vec![at(-0.55, -0.75), at(0.75, 0.0), at(-0.55, 0.75)],
                color,
                Stroke::NONE,
            ));
        }
        Icon::Stop => {
            p.rect_filled(Rect::from_center_size(c, Vec2::splat(r * 1.2)), 1.5, color);
        }
        Icon::Speaker | Icon::SpeakerOff => {
            let body = vec![
                at(-0.9, -0.28),
                at(-0.5, -0.28),
                at(-0.05, -0.7),
                at(-0.05, 0.7),
                at(-0.5, 0.28),
                at(-0.9, 0.28),
            ];
            p.add(Shape::convex_polygon(body, color, Stroke::NONE));
            if icon == Icon::Speaker {
                p.add(arc(at(0.0, 0.0), r * 0.42, -0.9, 0.9));
                p.add(arc(at(0.0, 0.0), r * 0.8, -0.9, 0.9));
            } else {
                p.line_segment([at(0.3, -0.35), at(0.95, 0.35)], line);
                p.line_segment([at(0.95, -0.35), at(0.3, 0.35)], line);
            }
        }
        Icon::Rx => {
            p.line_segment([at(0.0, -0.25), at(0.0, 0.9)], line);
            p.line_segment([at(-0.45, 0.9), at(0.45, 0.9)], line);
            p.circle_filled(at(0.0, -0.3), r * 0.17, color);
            let pi = std::f32::consts::PI;
            for (radius, side) in [(0.5, 0.0), (0.85, 0.0), (0.5, pi), (0.85, pi)] {
                p.add(arc(at(0.0, -0.3), r * radius, side - 0.75, side + 0.75));
            }
        }
        Icon::Tx => {
            p.rect_stroke(
                Rect::from_min_max(at(-0.85, -0.25), at(0.85, 0.8)),
                2.0,
                line,
                egui::StrokeKind::Inside,
            );
            p.line_segment([at(-0.5, -0.25), at(0.3, -0.9)], line);
            p.circle_stroke(at(0.35, 0.28), r * 0.25, line);
            p.line_segment([at(-0.6, 0.1), at(-0.15, 0.1)], line);
            p.line_segment([at(-0.6, 0.45), at(-0.15, 0.45)], line);
        }
        Icon::Ham => {
            let pts = vec![
                at(-0.9, 0.1),
                at(-0.5, 0.1),
                at(-0.3, -0.7),
                at(0.05, 0.75),
                at(0.35, -0.35),
                at(0.55, 0.1),
                at(0.9, 0.1),
            ];
            p.add(Shape::line(pts, line));
        }
        Icon::Plus => {
            p.line_segment([at(-0.8, 0.0), at(0.8, 0.0)], line);
            p.line_segment([at(0.0, -0.8), at(0.0, 0.8)], line);
        }
        Icon::Close => {
            p.line_segment([at(-0.6, -0.6), at(0.6, 0.6)], line);
            p.line_segment([at(-0.6, 0.6), at(0.6, -0.6)], line);
        }
        Icon::Scan => {
            p.circle_stroke(c, r * 0.85, line);
            p.circle_stroke(c, r * 0.45, line);
            p.circle_filled(c, r * 0.13, color);
        }
    }
}

/// A button with an icon. `text`: shown beside the icon when `show_text`,
/// and always the name of the button for screen readers. `fill`: the
/// background (None: the style's own, lit when `selected`).
pub fn icon_button(
    ui: &mut Ui,
    icon: Icon,
    text: &str,
    show_text: bool,
    selected: bool,
    min_size: Vec2,
    fill: Option<(Color32, Color32)>,
) -> Response {
    let font = egui::FontId::proportional(15.0);
    let galley = show_text.then(|| {
        ui.painter()
            .layout_no_wrap(text.to_owned(), font, Color32::PLACEHOLDER)
    });
    let icon_side = (min_size.y * 0.5).clamp(12.0, 26.0);
    let text_w = galley.as_ref().map_or(0.0, |g| g.size().x + 8.0);
    let size = vec2((icon_side + text_w + 20.0).max(min_size.x), min_size.y);
    let (rect, resp) = ui.allocate_exact_size(size, Sense::click());
    resp.widget_info(|| WidgetInfo::selected(egui::Role::Button, ui.is_enabled(), selected, text));
    if ui.is_rect_visible(rect) {
        let v = ui.style().interact_selectable(&resp, selected);
        let (bg, fg) = match fill {
            Some((bg, fg)) => (
                if resp.hovered() {
                    bg.gamma_multiply(1.15)
                } else {
                    bg
                },
                fg,
            ),
            None => (v.weak_bg_fill, v.fg_stroke.color),
        };
        ui.painter().rect_filled(rect, v.corner_radius, bg);
        let content = icon_side + text_w;
        let left = rect.center().x - content * 0.5;
        let icon_rect = Rect::from_min_size(
            pos2(left, rect.center().y - icon_side * 0.5),
            Vec2::splat(icon_side),
        );
        paint_icon(ui.painter(), icon_rect, icon, fg);
        if let Some(g) = galley {
            ui.painter().galley(
                pos2(left + icon_side + 8.0, rect.center().y - g.size().y * 0.5),
                g,
                fg,
            );
        }
    }
    resp
}
