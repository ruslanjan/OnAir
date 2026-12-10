// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The sky plot of a pass and the armed pass ("Track this pass") of the
//! Satellite passes window.

use super::*;
use onair_geo::passes::{PassTracker, TrackStep};

/// The radio is tuned again when the Doppler shift moved this much (Hz).
const TOLERANCE_HZ: f64 = 150.0;
const PLOT: f32 = 210.0;

fn min_sec(sec: f64) -> String {
    let s = sec.max(0.0) as u64;
    if s >= 3600 {
        format!("{}:{:02}:{:02}", s / 3600, (s / 60) % 60, s % 60)
    } else {
        format!("{}:{:02}", s / 60, s % 60)
    }
}

impl PassesPanel {
    fn sat_name(&self, norad: u64) -> String {
        self.sh
            .borrow()
            .sats
            .iter()
            .find(|s| s.norad == norad)
            .map_or_else(|| format!("#{norad}"), |s| s.name.clone())
    }

    /// Arm a pass of a satellite. False when the satellite has no downlink.
    pub(super) fn arm(&mut self, norad: u64, pass: passes::Pass) -> bool {
        let Some(f) = self.downlink(norad).filter(|f| *f > 0.0) else {
            self.message = "Type the downlink frequency first.".into();
            return false;
        };
        self.armed = Some(PassTracker::new(norad, pass, f, TOLERANCE_HZ));
        self.follower = None;
        true
    }

    /// The armed pass: start the receiver at the rise, follow the Doppler
    /// shift, stop following at the set.
    pub(super) fn armed_tick(&mut self, cx: &mut PanelCtx<'_>, now: f64) {
        let (Some(t), Some(o)) = (self.armed.as_mut(), observer(cx)) else {
            return;
        };
        let sh = self.sh.borrow();
        let step = sh
            .sats
            .iter()
            .find(|s| s.norad == t.norad)
            .map(|s| t.step(s, &o, now));
        drop(sh);
        match step {
            Some(TrackStep::Waiting(_) | TrackStep::Hold) => {}
            Some(TrackStep::Start(hz)) => {
                cx.tune(Some(hz), Some(0.0));
                cx.start_receiver();
            }
            Some(TrackStep::Retune(hz)) => cx.tune(Some(hz - cx.offset), None),
            Some(TrackStep::Done) => {
                let (norad, n) = (t.norad, t.retunes());
                self.armed = None;
                self.message = format!(
                    "The pass of {} is over ({n} retunes).",
                    self.sat_name(norad)
                );
            }
            None => {
                self.armed = None;
                self.message =
                    "The armed pass was cancelled: the elements of the satellite are gone.".into();
            }
        }
    }

    pub(super) fn armed_ui(&mut self, ui: &mut Ui, now: f64) {
        let Some(t) = &self.armed else { return };
        let (p, name) = (t.pass, self.sat_name(t.norad));
        ui.horizontal(|ui| {
            let text = if now < p.aos {
                format!(
                    "Armed: {name} rises in {} (max {:.0}°). The receiver starts by itself.",
                    min_sec(p.aos - now),
                    p.max_el_deg
                )
            } else {
                format!("Tracking {name}: {} left.", min_sec(p.los - now))
            };
            ui.colored_label(ui.visuals().warn_fg_color, text);
            if ui
                .small_button(if now < p.aos {
                    "Cancel this pass"
                } else {
                    "Stop this pass"
                })
                .clicked()
            {
                self.armed = None;
            }
        });
    }

    /// The sky plot of the selected pass, its numbers and the Arm button.
    pub(super) fn sky_ui(&mut self, ui: &mut Ui, o: &Observer, now: f64) {
        let Some(norad) = self.s.selected else { return };
        self.pick = self.pick.min(self.list.len().saturating_sub(1));
        let Some(p) = self.list.get(self.pick).copied() else {
            ui.weak("No pass of this satellite in the chosen time.");
            return;
        };
        let f = self.downlink(norad).unwrap_or(0.0);
        let (mut now_look, mut dop) = (None, None);
        {
            let sh = self.sh.borrow();
            let Some(s) = sh.sats.iter().find(|s| s.norad == norad) else {
                return;
            };
            if self.sky_for != Some((norad, p.aos)) {
                self.sky = passes::pass_track(s, o, &p, 90);
                self.sky_for = Some((norad, p.aos));
            }
            if now >= p.aos && now <= p.los {
                now_look = passes::look_at(s, o, now);
            }
            if f > 0.0
                && let (Some(a), Some(l)) = (
                    passes::look_at(s, o, p.aos + 1.0),
                    passes::look_at(s, o, p.los - 1.0),
                )
            {
                dop = Some((
                    passes::doppler_hz(f, a.range_rate_kms),
                    passes::doppler_hz(f, l.range_rate_kms),
                ));
            }
        }
        ui.horizontal(|ui| {
            self.sky_plot(ui, now_look.map(|l| (l.az_deg, l.el_deg)));
            ui.vertical(|ui| {
                ui.strong(self.sat_name(norad));
                ui.label(format!("Rise {} UTC, azimuth {:.0}°", utc_hms(p.aos), p.aos_az_deg));
                ui.label(format!("Peak {} UTC, elevation {:.0}°", utc_hms(p.tca), p.max_el_deg));
                ui.label(format!("Set {} UTC, azimuth {:.0}°", utc_hms(p.los), p.los_az_deg));
                ui.label(if now < p.aos {
                    format!("Starts in {}, length {}", min_sec(p.aos - now), min_sec(p.duration()))
                } else {
                    format!("Now, {} left", min_sec(p.los - now))
                });
                if let Some((a, l)) = dop {
                    ui.label(format!("Doppler {:+.1} kHz at the rise, {:+.1} kHz at the set", a / 1e3, l / 1e3));
                }
                let same = self.armed.as_ref().is_some_and(|t| t.norad == norad && (t.pass.aos - p.aos).abs() < 1.0);
                if ui
                    .add_enabled(!same && f > 0.0, egui::Button::new("Track this pass"))
                    .on_hover_text("At the rise the receiver starts, tunes to the downlink and follows the Doppler shift until the set. The mode does not change. A recording does not start by itself: use Record IQ.")
                    .on_disabled_hover_text(if same { "This pass is armed." } else { "Type the downlink frequency first." })
                    .clicked()
                {
                    self.arm(norad, p);
                }
            });
        });
    }

    /// Draw the plot: the horizon circle, the rings of 30° and 60°, the
    /// track of the pass and the satellite of now.
    fn sky_plot(&self, ui: &mut Ui, now: Option<(f64, f64)>) {
        let (rect, _) = ui.allocate_exact_size(Vec2::splat(PLOT), Sense::hover());
        let paint = ui.painter_at(rect);
        let (c, r) = (rect.center(), PLOT / 2.0 - 14.0);
        let at = |az: f64, el: f64| {
            let (x, y) = passes::sky_xy(az, el);
            Pos2::new(c.x + r * x as f32, c.y + r * y as f32)
        };
        let weak = ui.visuals().weak_text_color();
        let grid = Stroke::new(1.0, weak.gamma_multiply(0.6));
        for el in [0.0f32, 30.0, 60.0] {
            paint.circle_stroke(c, r * (90.0 - el) / 90.0, grid);
        }
        paint.line_segment([at(0.0, 0.0), at(180.0, 0.0)], grid);
        paint.line_segment([at(90.0, 0.0), at(270.0, 0.0)], grid);
        let font = FontId::proportional(11.0);
        for (az, name, align) in [
            (0.0, "N", Align2::CENTER_BOTTOM),
            (90.0, "E", Align2::LEFT_CENTER),
            (180.0, "S", Align2::CENTER_TOP),
            (270.0, "W", Align2::RIGHT_CENTER),
        ] {
            paint.text(at(az, 0.0), align, name, font.clone(), weak);
        }
        let line = ui.visuals().hyperlink_color;
        let pts: Vec<Pos2> = self.sky.iter().map(|&(az, el)| at(az, el)).collect();
        if let (Some(first), Some(last)) = (pts.first().copied(), pts.last().copied()) {
            paint.add(egui::Shape::line(pts, Stroke::new(2.0, line)));
            paint.circle_filled(first, 3.0, line);
            paint.text(first, Align2::LEFT_BOTTOM, " rise", font.clone(), line);
            paint.text(last, Align2::LEFT_BOTTOM, " set", font, line);
        }
        if let Some((az, el)) = now {
            paint.circle_filled(at(az, el), 5.0, ui.visuals().warn_fg_color);
        }
    }
}
