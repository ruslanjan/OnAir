// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The tours on the screen (C++ `app/ui/tour.cpp`): the first-run tour and
//! the four guided tours of Help > Guided tours. A step dims the window
//! except the part it describes, with a small callout next to it. The steps
//! and the rules are in `crate::tour`.
//!
//! A tour that is not open costs one test per frame.

use super::{OnAirApp, Options};
use crate::settings::Workspace;
use crate::tour::{self, TOURS};
use egui::{Color32, Id, Key, LayerId, Order, Rect, RichText, Stroke, Ui, pos2, vec2};

/// Frames that a tour waits for a part of the window to report itself.
const WAIT_FRAMES: u8 = 4;
/// Width of the callout.
const WIDTH: f32 = 340.0;

pub(super) struct TourUi {
    open: bool,
    /// The guided tour; None: the first-run tour.
    which: Option<usize>,
    /// None: the first step that can be shown.
    step: Option<usize>,
    /// "Don't show again" of the first-run tour.
    no_more: bool,
    /// Frames without a part to point at.
    waited: u8,
    /// Height of the callout in the last frame (to place it).
    height: f32,
}

impl TourUi {
    pub(super) fn is_open(&self) -> bool {
        self.open
    }
}

impl Default for TourUi {
    fn default() -> Self {
        TourUi {
            open: false,
            which: None,
            step: None,
            no_more: true,
            waited: 0,
            height: 150.0,
        }
    }
}

/// What the user did on the callout.
#[derive(Default)]
struct Act {
    back: bool,
    next: bool,
    skip: bool,
}

impl OnAirApp {
    /// Open the first-run tour on the first start of a new install.
    pub(super) fn tour_auto_start(&mut self, opts: &Options, fresh: bool) {
        let no_args = !opts.autostart
            && !opts.no_engine
            && opts.tab.is_none()
            && opts.device.is_none()
            && opts.sweep.is_none()
            && opts.show.is_none();
        if tour::auto_start(no_args, self.s.tour.done, fresh) {
            self.tour_start(None);
        }
    }

    /// Start the first-run tour (None) or a guided tour. A guided tour that
    /// was left before its end goes on at its step.
    pub(super) fn tour_start(&mut self, which: Option<usize>) {
        let which = which.filter(|i| *i < TOURS.len());
        let resume = which.is_some()
            && self.s.tour.guided == which
            && self.s.tour.guided_step < tour::steps_of(which).len();
        self.tour = TourUi {
            open: true,
            which,
            step: resume.then_some(self.s.tour.guided_step),
            ..TourUi::default()
        };
        // the parts that the steps point at are on the RX page
        self.s.workspace = Workspace::Rx;
        (self.s.show_left, self.s.show_decodes) = (true, true);
        self.egui_ctx.request_repaint();
    }

    /// The entries of Help > Guided tours.
    pub(super) fn tour_items(&mut self, ui: &mut Ui) {
        ui.menu_button("Guided tours", |ui| {
            let mut pick = None;
            if ui
                .button("The whole window")
                .on_hover_text("The tour of the first start")
                .clicked()
            {
                pick = Some(None);
            }
            ui.separator();
            for (i, t) in TOURS.iter().enumerate() {
                if ui.button(t.title).clicked() {
                    pick = Some(Some(i));
                }
            }
            if let Some(which) = pick {
                ui.close();
                self.tour_start(which);
            }
        });
    }

    #[cfg(test)]
    pub(super) fn tour_state(&self) -> Option<(Option<usize>, Option<usize>)> {
        self.tour.open.then_some((self.tour.which, self.tour.step))
    }

    fn tour_close(&mut self, finished: bool) {
        self.tour.open = false;
        tour::set_wanted(&self.egui_ctx, None);
        match self.tour.which {
            // a guided tour: the end forgets the place, a skip keeps it
            Some(_) if finished => self.s.tour.guided = None,
            Some(_) => {}
            None => self.s.tour.done |= self.tour.no_more,
        }
    }

    /// Draw the open tour. Call it after the window, so every part of this frame has reported itself.
    pub(super) fn tour_ui(&mut self, ctx: &egui::Context) {
        if !self.tour.open {
            return;
        }
        let frame = ctx.cumulative_frame_nr();
        let a = tour::anchors(ctx);
        let steps = tour::steps_of(self.tour.which);
        if a.visible_count(steps, frame) == 0 {
            // nothing to point at yet (the first frames), or at all
            self.tour.waited += 1;
            if self.tour.waited > WAIT_FRAMES {
                self.tour_close(false);
            }
            ctx.request_repaint();
            return;
        }
        self.tour.waited = 0;
        // the part of the step went away (a hidden panel): the next one, else the one before
        let cur = match self.tour.step {
            Some(c) if c < steps.len() && a.has(steps[c].anchor, frame) => Some(c),
            Some(c) => a
                .next(steps, Some(c), true, frame)
                .or_else(|| a.next(steps, Some(c), false, frame)),
            None => a.next(steps, None, true, frame),
        };
        let Some(cur) = cur else {
            self.tour_close(false);
            return;
        };
        self.tour.step = Some(cur);
        if self.tour.which.is_some() {
            (self.s.tour.guided, self.s.tour.guided_step) = (self.tour.which, cur);
        }
        tour::set_wanted(ctx, Some(steps[cur].anchor));
        let screen = ctx.content_rect();
        let Some(part) = a
            .get(steps[cur].anchor)
            .map(|p| p.expand(3.0).intersect(screen))
            .filter(Rect::is_positive)
        else {
            // the part comes into view
            ctx.request_repaint();
            return;
        };
        let (prev, next) = (
            a.next(steps, Some(cur), false, frame),
            a.next(steps, Some(cur), true, frame),
        );
        let width = WIDTH.min(screen.width() - 24.0);
        let at = callout_pos(part, screen, vec2(width, self.tour.height));
        dim(ctx, screen, part);

        let mut act = Act::default();
        let area = egui::Area::new(Id::unique("tour-callout"))
            .order(Order::Tooltip)
            .fixed_pos(at)
            .show(ctx, |ui| {
                egui::Frame::popup(ui.style())
                    .inner_margin(14.0)
                    .show(ui, |ui| {
                        ui.set_width(width - 28.0);
                        let count = format!(
                            "{} / {}",
                            a.position(steps, cur, frame),
                            a.visible_count(steps, frame)
                        );
                        self.callout(
                            ui,
                            &steps[cur],
                            &count,
                            prev.is_none(),
                            next.is_none(),
                            &mut act,
                        );
                    });
            });
        let h = area.response.rect.height();
        if (h - self.tour.height).abs() > 0.5 {
            self.tour.height = h;
            ctx.request_repaint();
        }
        if !ctx.text_edit_focused() {
            // keyboard: Left and Right to move, Esc to close
            ctx.input(|i| {
                act.back |= i.key_pressed(Key::ArrowLeft) && prev.is_some();
                act.next |= i.key_pressed(Key::ArrowRight);
                act.skip |= i.key_pressed(Key::Escape);
            });
        }
        if act.skip {
            self.tour_close(false);
        } else if act.back {
            self.tour.step = prev.or(Some(cur));
        } else if act.next {
            match next {
                Some(n) => self.tour.step = Some(n),
                None => self.tour_close(true),
            }
        }
        if act.skip || act.back || act.next {
            ctx.request_repaint();
        }
    }

    fn callout(
        &mut self,
        ui: &mut Ui,
        step: &tour::Step,
        count: &str,
        first: bool,
        last: bool,
        act: &mut Act,
    ) {
        let accent = ui.visuals().selection.bg_fill;
        let strong = ui.visuals().strong_text_color();
        if let Some(t) = self.tour.which.and_then(|i| TOURS.get(i)) {
            ui.label(
                RichText::new(t.title)
                    .small()
                    .color(ui.visuals().hyperlink_color),
            );
        }
        ui.horizontal(|ui| {
            ui.label(RichText::new(step.title).strong());
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.weak(count)
            });
        });
        ui.add_space(2.0);
        ui.add(egui::Label::new(tour::body(step.text, onair_modes::registry::all().len())).wrap());
        ui.add_space(6.0);
        if self.tour.which.is_none() {
            // a guided tour is started on purpose, so it has no such box
            ui.checkbox(&mut self.tour.no_more, "Don't show again");
        }
        ui.horizontal(|ui| {
            act.back |= ui
                .add_enabled(!first, egui::Button::new("Back").min_size(vec2(70.0, 0.0)))
                .clicked();
            let go = egui::Button::new(
                RichText::new(if last { "Finish" } else { "Next" }).color(strong),
            )
            .fill(accent)
            .min_size(vec2(80.0, 0.0));
            act.next |= ui.add(go).clicked();
            if !last {
                ui.add_space(8.0);
                act.skip |= ui.add(egui::Button::new("Skip").frame(false)).clicked();
            }
        });
    }
}

/// The place of the callout: beside the part (right, left, below, above),
/// else inside it at the bottom; always on the screen.
fn callout_pos(part: Rect, screen: Rect, size: egui::Vec2) -> egui::Pos2 {
    let (margin, gap) = (12.0, 12.0);
    let mid = part.center().x - size.x * 0.5;
    let p = if part.right() + gap + size.x <= screen.right() - margin {
        pos2(part.right() + gap, part.top())
    } else if part.left() - gap - size.x >= screen.left() + margin {
        pos2(part.left() - gap - size.x, part.top())
    } else if part.bottom() + gap + size.y <= screen.bottom() - margin {
        pos2(mid, part.bottom() + gap)
    } else if part.top() - gap - size.y >= screen.top() + margin {
        pos2(mid, part.top() - gap - size.y)
    } else {
        pos2(mid, part.bottom() - size.y - 3.0 * gap)
    };
    let max = (screen.max - size - vec2(margin, margin)).max(screen.min + vec2(margin, margin));
    p.clamp(screen.min + vec2(margin, margin), max)
}

/// Dim the window except `part`, and draw a line around the part.
fn dim(ctx: &egui::Context, screen: Rect, part: Rect) {
    let painter = ctx.layer_painter(LayerId::new(Order::Foreground, Id::unique("tour-dim")));
    let shade = Color32::from_black_alpha(150);
    for r in [
        Rect::from_min_max(screen.min, pos2(screen.right(), part.top())),
        Rect::from_min_max(pos2(screen.left(), part.bottom()), screen.max),
        Rect::from_min_max(pos2(screen.left(), part.top()), part.left_bottom()),
        Rect::from_min_max(part.right_top(), pos2(screen.right(), part.bottom())),
    ] {
        if r.is_positive() {
            painter.rect_filled(r, 0.0, shade);
        }
    }
    painter.rect_stroke(
        part,
        2.0,
        Stroke::new(1.5, ctx.global_style().visuals.selection.bg_fill),
        egui::StrokeKind::Outside,
    );
}

/// Report a section of the left panel (its heading and its body) to the
/// tours. The section that the step of the open tour points at comes into view.
pub(super) fn mark_section<R>(ui: &Ui, a: tour::Anchor, r: &egui::CollapsingResponse<R>) {
    let rect = r
        .body_response
        .as_ref()
        .map_or(r.header_response.rect, |b| {
            b.rect.union(r.header_response.rect)
        });
    let clip = ui.clip_rect();
    let seen = rect.intersect(clip);
    // as much of it as the scroll area can show, less the margin that a scroll leaves
    let full = rect.height().min(clip.height());
    if tour::wanted(ui.ctx()) == Some(a) && seen.height() < full - (full * 0.5).min(16.0) {
        ui.scroll_to_rect(rect, Some(egui::Align::Min));
        ui.ctx().request_repaint();
    }
    tour::mark(ui.ctx(), a, if seen.height() >= 12.0 { seen } else { rect });
}
