// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The plots of the Sweep tab: the traces over MHz (max-hold red, average
//! white, min-hold green, current blue, floor yellow) with a dot on each
//! channel and an orange line at the step now, and under them the coverage
//! of the pass. Click: tune (to the nearest channel near the click),
//! wheel: zoom, drag: pan, Ctrl+drag: pick a range, double-click: the
//! whole range.

use super::FastPanel;
use crate::panels::PanelCtx;
use egui::{Align2, Color32, FontId, Pos2, Rect, Sense, Shape, Stroke, Ui, pos2, vec2};
use onair_scan::fastscan::{NO_DB, Traces};

/// The view of the plots.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(in crate::panels::scan) struct View {
    /// The MHz range shown; None: the whole range of the traces.
    pub range: Option<(f64, f64)>,
    /// A range picked with Ctrl+drag (MHz).
    pub pick: Option<(f64, f64)>,
}

const MAX_COLOR: Color32 = Color32::from_rgb(235, 85, 75);
const AVG_COLOR: Color32 = Color32::from_rgb(225, 230, 240);
const MIN_COLOR: Color32 = Color32::from_rgb(80, 210, 90);
const CUR_COLOR: Color32 = Color32::from_rgb(110, 160, 255);
const FLOOR_COLOR: Color32 = Color32::from_rgb(200, 180, 60);
const STEP_COLOR: Color32 = Color32::from_rgb(255, 150, 50);
const BG: Color32 = Color32::from_rgb(20, 20, 22);
const GRID: Color32 = Color32::from_rgb(48, 48, 52);

/// Margins of the plot area: left (the dB labels) and bottom (MHz).
const LEFT: f32 = 44.0;
const BOTTOM: f32 = 34.0;

/// A step of 1, 2 or 5 times a power of ten that gives about `n` ticks.
pub(in crate::panels::scan) fn nice_step(span: f64, n: f64) -> f64 {
    if !span.is_finite() || span <= 0.0 {
        return 1.0;
    }
    let raw = span / n.max(1.0);
    let p = 10f64.powf(raw.log10().floor());
    let m = raw / p;
    let k = if m < 1.5 {
        1.0
    } else if m < 3.5 {
        2.0
    } else if m < 7.5 {
        5.0
    } else {
        10.0
    };
    k * p
}

/// One value per pixel column: the highest of the bins under it
/// (`NO_DB` where nothing was measured).
pub(in crate::panels::scan) fn columns(
    t: &Traces,
    v: &[f32],
    lo_mhz: f64,
    hi_mhz: f64,
    cols: usize,
) -> Vec<f32> {
    let mut out = vec![NO_DB; cols];
    if t.bins() == 0
        || cols == 0
        || hi_mhz.partial_cmp(&lo_mhz) != Some(std::cmp::Ordering::Greater)
    {
        return out;
    }
    let per = (hi_mhz - lo_mhz) / cols as f64;
    for (c, o) in out.iter_mut().enumerate() {
        let f0 = (lo_mhz + per * c as f64) * 1e6;
        let f1 = (lo_mhz + per * (c + 1) as f64) * 1e6;
        let b0 = ((f0 - t.start_hz) / t.bin_hz).floor().max(0.0) as usize;
        let b1 = (((f1 - t.start_hz) / t.bin_hz).ceil().max(0.0) as usize).min(t.bins());
        let end = b1.max(b0 + 1).min(t.bins());
        *o = (b0..end)
            .filter(|&i| !t.mask.get(i).copied().unwrap_or(false))
            .filter_map(|i| v.get(i).copied())
            .fold(NO_DB, f32::max);
    }
    out
}

impl FastPanel {
    /// The MHz range of the plots.
    fn range(&self, t: &Traces) -> (f64, f64) {
        let full = (
            t.start_hz / 1e6,
            t.freq_of(t.bins().saturating_sub(1)) / 1e6,
        );
        match self.view.range {
            Some((a, b)) if b > a => (a, b),
            _ => full,
        }
    }

    pub(super) fn plots_ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new("click: tune   wheel: zoom   drag: pan   Ctrl+drag: pick a range   double-click: whole range").weak());
            if let Some((a, b)) = self.view.pick {
                let (lo, hi) = (a.min(b), a.max(b));
                if ui.small_button("Scan selection").clicked() {
                    self.saved.profile.bands = format!("{lo:.4}-{hi:.4}");
                    self.view.pick = None;
                    let s = self.start_of(cx, false);
                    self.start(cx, s);
                }
                if ui.small_button("Clear selection").clicked() {
                    self.view.pick = None;
                }
            }
        });
        let Some(t) = self.snap.traces.clone().filter(|t| t.bins() > 1) else {
            ui.label(
                egui::RichText::new("The traces fill in as the scan goes through the bands.")
                    .weak(),
            );
            return;
        };
        let h = (ui.available_height() * 0.42).clamp(160.0, 320.0);
        let (rect, resp) =
            ui.allocate_exact_size(vec2(ui.available_width(), h), Sense::click_and_drag());
        let (lo, hi) = self.range(&t);
        let area = Rect::from_min_max(rect.min + vec2(LEFT, 6.0), rect.max - vec2(8.0, BOTTOM));
        self.draw_traces(ui, &t, rect, area, lo, hi);
        self.mouse(ui, &resp, cx, &t, area, lo, hi);
        let ch = (ui.available_height() * 0.25).clamp(70.0, 120.0);
        let (crect, _) = ui.allocate_exact_size(vec2(ui.available_width(), ch), Sense::hover());
        let carea = Rect::from_min_max(crect.min + vec2(LEFT, 4.0), crect.max - vec2(8.0, BOTTOM));
        draw_coverage(ui, &t, crect, carea, lo, hi);
    }

    fn draw_traces(&self, ui: &Ui, t: &Traces, rect: Rect, area: Rect, lo: f64, hi: f64) {
        let p = ui.painter_at(rect);
        p.rect_filled(area, 0.0, BG);
        let cols = area.width().max(1.0) as usize;
        let s = &self.saved;
        // the max-hold last, so it is on top
        let show = [
            (s.show_min, &t.min, MIN_COLOR),
            (s.show_floor, &t.floor, FLOOR_COLOR),
            (s.show_avg, &t.avg, AVG_COLOR),
            (s.show_cur, &t.cur, CUR_COLOR),
            (s.show_max, &t.max, MAX_COLOR),
        ];
        let lines: Vec<(Vec<f32>, Color32)> = show
            .iter()
            .filter(|x| x.0)
            .map(|x| (columns(t, x.1, lo, hi, cols), x.2))
            .collect();
        // the dB range: from the lowest floor to the highest max-hold
        let (mut y0, mut y1) = (f32::MAX, f32::MIN);
        for v in [
            columns(t, &t.min, lo, hi, cols),
            columns(t, &t.max, lo, hi, cols),
        ] {
            for x in v.into_iter().filter(|x| *x > NO_DB) {
                y0 = y0.min(x);
                y1 = y1.max(x);
            }
        }
        if y0 > y1 {
            (y0, y1) = (-100.0, -20.0);
        }
        let (y0, y1) = (f64::from(y0) - 6.0, f64::from(y1) + 8.0);
        let ypos = |db: f64| area.bottom() - ((db - y0) / (y1 - y0)) as f32 * area.height();
        let xpos = |mhz: f64| area.left() + ((mhz - lo) / (hi - lo)) as f32 * area.width();
        grid(&p, area, lo, hi, true);
        let font = FontId::proportional(12.0);
        let text = ui.visuals().text_color();
        let ys = nice_step(y1 - y0, 6.0);
        let mut y = (y0 / ys).ceil() * ys;
        while y <= y1 {
            let py = ypos(y);
            p.line_segment(
                [pos2(area.left(), py), pos2(area.right(), py)],
                Stroke::new(1.0, GRID),
            );
            p.text(
                pos2(area.left() - 4.0, py),
                Align2::RIGHT_CENTER,
                format!("{y:.0}"),
                font.clone(),
                text,
            );
            y += ys;
        }
        p.text(
            area.left_top() + vec2(4.0, 2.0),
            Align2::LEFT_TOP,
            "dBFS",
            font.clone(),
            text,
        );
        if let Some((a, b)) = self.view.pick {
            let r = Rect::from_x_y_ranges(xpos(a.min(b))..=xpos(a.max(b)), area.y_range());
            p.rect_filled(r, 0.0, Color32::from_white_alpha(28));
        }
        for (v, color) in &lines {
            let mut run: Vec<Pos2> = Vec::new();
            for (i, &db) in v.iter().enumerate() {
                if db > NO_DB {
                    run.push(pos2(
                        area.left() + i as f32 + 0.5,
                        ypos(f64::from(db)).clamp(area.top(), area.bottom()),
                    ));
                } else if !run.is_empty() {
                    p.add(Shape::line(
                        std::mem::take(&mut run),
                        Stroke::new(1.0, *color),
                    ));
                }
            }
            if run.len() > 1 {
                p.add(Shape::line(run, Stroke::new(1.0, *color)));
            }
        }
        // the channels
        for c in self
            .snap
            .channels
            .iter()
            .filter(|c| !s.reliable_only || c.reliable())
        {
            let f = c.hit.freq_hz / 1e6;
            if f < lo || f > hi {
                continue;
            }
            let color = if Some(c.hit.id) == self.selected {
                Color32::YELLOW
            } else if c.hit.active {
                Color32::from_rgb(90, 255, 110)
            } else {
                Color32::from_gray(170)
            };
            let pt = pos2(
                xpos(f),
                ypos(f64::from(c.hit.peak_db)).clamp(area.top(), area.bottom()),
            );
            p.circle_filled(pt, 4.5, color);
        }
        if self.snap.running && self.snap.center_hz > 0.0 {
            let x = xpos(self.snap.center_hz / 1e6);
            if (area.left()..=area.right()).contains(&x) {
                p.line_segment(
                    [pos2(x, area.top()), pos2(x, area.bottom())],
                    Stroke::new(1.5, STEP_COLOR),
                );
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn mouse(
        &mut self,
        ui: &Ui,
        resp: &egui::Response,
        cx: &mut PanelCtx<'_>,
        t: &Traces,
        area: Rect,
        lo: f64,
        hi: f64,
    ) {
        let mhz_at = |x: f32| lo + f64::from((x - area.left()) / area.width().max(1.0)) * (hi - lo);
        let (full_lo, full_hi) = (t.start_hz / 1e6, t.freq_of(t.bins() - 1) / 1e6);
        let clamp = |a: f64, b: f64| -> Option<(f64, f64)> {
            let w = (b - a).clamp(t.bin_hz * 8.0 / 1e6, full_hi - full_lo);
            let a = a.clamp(full_lo, full_hi - w);
            Some((a, a + w))
        };
        let ctrl = ui.input(|i| i.modifiers.ctrl || i.modifiers.command);
        if let Some(pos) = resp.hover_pos() {
            let f = mhz_at(pos.x);
            resp.clone().on_hover_text_at_pointer(format!("{f:.4} MHz"));
            let wheel = ui.input(|i| i.smooth_scroll_delta.y);
            if wheel != 0.0 {
                let k = (-f64::from(wheel) / 200.0).exp();
                self.view.range = clamp(f - (f - lo) * k, f + (hi - f) * k);
            }
        }
        if resp.double_clicked() {
            self.view.range = None;
            return;
        }
        if resp.drag_started()
            && ctrl
            && let Some(p) = resp.interact_pointer_pos()
        {
            let f = mhz_at(p.x);
            self.view.pick = Some((f, f));
        }
        if resp.dragged() {
            if ctrl {
                if let (Some(p), Some((a, _))) = (resp.interact_pointer_pos(), self.view.pick) {
                    self.view.pick = Some((a, mhz_at(p.x).clamp(full_lo, full_hi)));
                }
            } else {
                let d = f64::from(resp.drag_delta().x / area.width().max(1.0)) * (hi - lo);
                if d != 0.0 {
                    self.view.range = clamp(lo - d, hi - d);
                }
            }
        }
        if resp.clicked()
            && !ctrl
            && let Some(p) = resp.interact_pointer_pos()
        {
            // the nearest channel within a few pixels, else the frequency clicked
            let f = mhz_at(p.x) * 1e6;
            let near = 6.0 / f64::from(area.width().max(1.0)) * (hi - lo) * 1e6;
            let best = self
                .snap
                .channels
                .iter()
                .filter(|c| !self.saved.reliable_only || c.reliable())
                .map(|c| (c.hit.id, c.hit.freq_hz, (c.hit.freq_hz - f).abs()))
                .filter(|c| c.2 <= near.max(t.bin_hz * 10.0))
                .min_by(|a, b| a.2.total_cmp(&b.2));
            let hint = best
                .and_then(|b| self.snap.channels.iter().find(|c| c.hit.id == b.0))
                .map(|c| c.hint.clone())
                .unwrap_or_default();
            let hz = match best {
                Some((id, hz, _)) => {
                    self.selected = Some(id);
                    hz
                }
                None => f,
            };
            self.tune(cx, hz, &hint);
        }
    }
}

/// The vertical grid lines and the MHz labels under an area.
fn grid(p: &egui::Painter, area: Rect, lo: f64, hi: f64, label_axis: bool) {
    let font = FontId::proportional(12.0);
    let text = Color32::from_gray(190);
    let step = nice_step(hi - lo, (area.width() / 90.0).max(2.0) as f64);
    let decimals = if step >= 1.0 {
        0
    } else {
        (-step.log10()).ceil() as usize
    };
    let mut x = (lo / step).ceil() * step;
    while x <= hi {
        let px = area.left() + ((x - lo) / (hi - lo)) as f32 * area.width();
        p.line_segment(
            [pos2(px, area.top()), pos2(px, area.bottom())],
            Stroke::new(1.0, GRID),
        );
        p.text(
            pos2(px, area.bottom() + 3.0),
            Align2::CENTER_TOP,
            format!("{x:.decimals$}"),
            font.clone(),
            text,
        );
        x += step;
    }
    if label_axis {
        p.text(
            pos2(area.center().x, area.bottom() + 18.0),
            Align2::CENTER_TOP,
            "MHz",
            font,
            text,
        );
    }
}

/// The coverage of the pass: 1 looked at in this pass, 0.5 in an earlier one.
fn draw_coverage(ui: &Ui, t: &Traces, rect: Rect, area: Rect, lo: f64, hi: f64) {
    let p = ui.painter_at(rect);
    p.rect_filled(area, 0.0, BG);
    grid(&p, area, lo, hi, true);
    let font = FontId::proportional(12.0);
    let text = ui.visuals().text_color();
    for (v, label) in [(0.0f32, "0.0"), (0.5, "0.5"), (1.0, "1.0")] {
        let y = area.bottom() - v * area.height();
        p.text(
            pos2(area.left() - 4.0, y),
            Align2::RIGHT_CENTER,
            label,
            font.clone(),
            text,
        );
    }
    let cols = area.width().max(1.0) as usize;
    let v = columns(t, &t.coverage, lo, hi, cols);
    for (i, c) in v.iter().enumerate() {
        if *c > 0.0 {
            let x = area.left() + i as f32 + 0.5;
            let color = if *c >= 1.0 {
                Color32::from_gray(235)
            } else {
                Color32::from_gray(110)
            };
            p.line_segment(
                [
                    pos2(x, area.bottom()),
                    pos2(x, area.bottom() - c.min(1.0) * area.height()),
                ],
                Stroke::new(1.0, color),
            );
        }
    }
}
