// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The workspace tabs (RX / TX / Ham / Scan) and the top bar of the RX tab,
//! as in the C++ app: Start/Stop, the big frequency display with its step, the Modes button and
//! the mode, the rec light, Memory, the offset, the ADC level meter, and the
//! volume with mute and the Audio cleanup button. It edits the settings and reports what the app must act
//! on; it never talks to the engine itself.

use crate::format::{FREQ_DIGITS, first_significant, format_offset, freq_digits, step_digit};
use crate::settings::{Settings, TUNE_STEPS, Workspace};
use crate::tour::{self, Anchor};
use crate::widgets::cleanup_popup::cleanup_button;
use crate::widgets::freq_entry;
use crate::widgets::icons::{Icon, icon_button};
use crate::widgets::mode_picker::mode_tree;
use egui::{Align2, Color32, CornerRadius, FontId, Id, Rect, RichText, Sense, Ui, pos2, vec2};
use onair_core::{Hz, RxStatus};
use onair_engine::CleanupStats;
use onair_modes::registry;

/// What the top bar asks the app to do this frame.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct ToolbarOut {
    pub start: bool,
    pub stop: bool,
    /// The mode changed (the app retunes to the mode's default frequency).
    pub mode_changed: bool,
    /// Open the Memory window (Memory button).
    pub open_memories: bool,
    /// The star was pressed: store this frequency and mode in the memories,
    /// or remove them when they are there.
    pub star: bool,
    /// Open the settings window.
    pub open_settings: bool,
    /// The user changed the big frequency readout: tune to this frequency
    /// (Hz, absolute). The app moves the channel inside the band and retunes
    /// the radio outside it.
    pub tune: Option<Hz>,
}

/// Read-only state the top bar shows.
pub struct ToolbarState<'a> {
    pub running: bool,
    pub engine_ok: bool,
    pub status: &'a RxStatus,
    /// A panel records now (the rec light).
    pub recording: bool,
    /// Peak level of the radio's samples in dBFS (None: no samples).
    pub adc_peak_db: Option<f32>,
    /// The tuned frequency (radio centre plus channel offset) that the big
    /// readout shows.
    pub listen: Hz,
    /// The live state of the audio clean-up chain of the engine.
    pub cleanup: &'a CleanupStats,
    /// The tuned frequency and mode are in the memories (the star is lit).
    pub starred: bool,
}

/// Text of the editable fields (kept between frames).
#[derive(Default)]
pub struct ToolbarText {
    /// Search text of the Modes pop-up.
    mode_search: String,
    /// The ADC meter's slow peak (dBFS) and when it was set.
    adc_hold: Option<(f32, f64)>,
}

/// Lowest level of the ADC meter (dBFS).
const ADC_FLOOR: f32 = -60.0;
/// Segments of the ADC meter.
const ADC_SEGMENTS: usize = 24;

/// The step text of the top bar ("step 10 Hz", "step 12.5 kHz").
pub fn step_text(hz: f64) -> String {
    if hz >= 1e6 {
        format!("{} MHz", trim(hz / 1e6))
    } else if hz >= 1e3 {
        format!("{} kHz", trim(hz / 1e3))
    } else {
        format!("{} Hz", trim(hz))
    }
}

fn trim(v: f64) -> String {
    let t = format!("{v:.3}");
    t.trim_end_matches('0').trim_end_matches('.').to_owned()
}

/// Lit segments of the ADC meter for a level in dBFS.
pub fn adc_segments(db: Option<f32>) -> usize {
    match db {
        Some(d) if d.is_finite() => {
            let f = ((d - ADC_FLOOR) / -ADC_FLOOR).clamp(0.0, 1.0);
            (f * ADC_SEGMENTS as f32).round() as usize
        }
        _ => 0,
    }
}

/// The workspace tabs under the menu (RX, TX, Ham, Scan), as in the C++
/// app: big buttons; each tab is a whole page. True when the tab changed.
pub fn workspace_tabs(ui: &mut Ui, s: &mut Settings) -> bool {
    let mut changed = false;
    ui.add_space(4.0);
    let row = ui.horizontal(|ui| {
        for w in Workspace::ALL {
            let sel = s.workspace == w;
            let icon = match w {
                Workspace::Rx => Icon::Rx,
                Workspace::Tx => Icon::Tx,
                Workspace::Ham => Icon::Ham,
                Workspace::Scan => Icon::Scan,
            };
            let tip = match w {
                Workspace::Rx => "Receive: the radio, the spectrum, the waterfall and the decodes",
                Workspace::Tx => "Transmit",
                Workspace::Ham => "Amateur radio: operate, logbook, awards, spots",
                Workspace::Scan => {
                    "Scan: sweep a frequency range, hunt a channel list, the hit log"
                }
            };
            if icon_button(ui, icon, w.name(), true, sel, vec2(92.0, 34.0), None)
                .on_hover_text(tip)
                .clicked()
                && !sel
            {
                s.workspace = w;
                changed = true;
            }
        }
    });
    tour::mark(ui.ctx(), Anchor::Workspace, row.response.rect);
    ui.add_space(4.0);
    changed
}

pub fn toolbar(
    ui: &mut Ui,
    s: &mut Settings,
    st: &ToolbarState<'_>,
    text: &mut ToolbarText,
) -> ToolbarOut {
    let mut out = ToolbarOut::default();
    ui.add_space(4.0);
    ui.horizontal(|ui| {
        // Start / Stop, like the play button of the C++ app.
        // the play sign of the C++ app: green to start, a red square to stop
        let (label, icon, fill) =
            if st.running { ("Stop", Icon::Stop, Color32::from_rgb(200, 55, 50)) } else { ("Start", Icon::Play, Color32::from_rgb(40, 140, 70)) };
        let tip = match (st.engine_ok, st.running) {
            (false, _) => "Start the engine again",
            (true, true) => "Stop the receiver",
            (true, false) => "Start the receiver",
        };
        if icon_button(ui, icon, label, false, false, vec2(52.0, 44.0), Some((fill, Color32::WHITE))).on_hover_text(tip).clicked() {
            if st.running {
                out.stop = true;
            } else {
                out.start = true;
            }
        }
        ui.add_space(6.0);

        let mut listen = st.listen;
        if freq_display(ui, &mut listen, ui.make_persistent_id("center-digits")) {
            out.tune = Some(listen);
        }
        ui.vertical(|ui| {
            ui.label(RichText::new("Hz").weak());
            let step = s.step();
            let r = ui
                .add(egui::Label::new(RichText::new(format!("step {}", step_text(step))).weak().small()).sense(Sense::click()))
                .on_hover_text(
                    "The tuning step of a click on the spectrum. Click for the next step, right-click for the step of the mode.",
                );
            if r.clicked() {
                let i = TUNE_STEPS.iter().position(|&v| v == s.tune_step).unwrap_or(0);
                s.tune_step = TUNE_STEPS[(i + 1) % TUNE_STEPS.len()];
            }
            if r.secondary_clicked() {
                s.tune_step = 0.0;
            }
        });
        if star_button(ui, st.starred).clicked() {
            out.star = true;
        }
        ui.separator();

        let modes = ui.button("Modes").on_hover_text("Choose the mode (also in the Mode section of the left panel)");
        egui::Popup::from_toggle_button_response(&modes).close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside).width(380.0).show(
            |ui| {
                ui.set_min_width(360.0);
                egui::ScrollArea::vertical().max_height(480.0).show(ui, |ui| {
                    if mode_tree(ui, &mut s.mode, &mut text.mode_search) {
                        out.mode_changed = true;
                        egui::Popup::close_all(ui.ctx());
                    }
                });
            },
        );
        ui.vertical(|ui| {
            ui.label(RichText::new(registry::name(s.mode)).strong().size(15.0))
                .on_hover_text(registry::info(s.mode).map_or("", |i| i.blurb));
            let ok = Color32::from_rgb(110, 200, 120);
            if st.running {
                if st.status.locked {
                    ui.colored_label(ok, "locked");
                } else {
                    ui.weak("searching");
                }
            } else {
                ui.weak("stopped");
            }
        });
        ui.separator();

        let red = Color32::from_rgb(220, 60, 50);
        if st.recording {
            ui.colored_label(red, RichText::new("REC").strong()).on_hover_text("A recording is on (see the Record section)");
        } else {
            ui.weak("rec").on_hover_text("No recording");
        }
        let memory = ui.button("Memory").on_hover_text("The memories (stored frequencies)");
        tour::mark(ui.ctx(), Anchor::Memory, memory.rect);
        if memory.clicked() {
            out.open_memories = true;
        }
        ui.separator();
        ui.weak("offset");
        let mut khz = s.offset / 1e3;
        let r = ui
            .add(egui::DragValue::new(&mut khz).speed(s.step() / 1e3).max_decimals(3).suffix(" kHz"))
            .on_hover_text(format!("The channel is {} from the centre. Drag or type to move it.", format_offset(s.offset)));
        if r.changed() && khz.is_finite() {
            s.offset = khz * 1e3;
        }
        ui.separator();
        adc_meter(ui, st.adc_peak_db, &mut text.adc_hold);
        ui.separator();

        let icon = if s.muted { Icon::SpeakerOff } else { Icon::Speaker };
        let mute = icon_button(ui, icon, "Mute", false, s.muted, vec2(30.0, 24.0), None)
            .on_hover_text(if s.muted { "Sound is off. Click to hear it." } else { "Mute" });
        if mute.clicked() {
            s.muted = !s.muted;
        }
        let has_audio = registry::info(s.mode).is_some_and(|i| i.audio);
        let volume = ui
            .add_enabled(!s.muted, egui::Slider::new(&mut s.volume, 0.0..=1.0).show_value(false))
            .on_hover_text(format!("Volume {:.0} %", s.volume * 100.0));
        tour::mark(ui.ctx(), Anchor::Audio, mute.rect.union(volume.rect));
        ui.label(format!("{:>3.0} %", s.volume * 100.0));
        cleanup_button(ui, &mut s.cleanup, &mut s.cleanup_advanced, s.mode, st.cleanup);
        if !has_audio {
            ui.weak("(no sound)").on_hover_text("This mode makes no sound");
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            if ui.button("Settings").on_hover_text("Settings").clicked() {
                out.open_settings = true;
            }
        });
    });
    ui.add_space(2.0);
    out
}

/// The star beside the frequency, as in the C++ app: one press keeps this
/// frequency and mode as a bookmark, the next removes it.
fn star_button(ui: &mut Ui, on: bool) -> egui::Response {
    let (rect, resp) = ui.allocate_exact_size(vec2(26.0, 26.0), Sense::click());
    resp.widget_info(|| egui::WidgetInfo::selected(egui::Role::Button, true, on, "Bookmark"));
    if ui.is_rect_visible(rect) {
        let v = ui.style().interact_selectable(&resp, false);
        if resp.hovered() {
            ui.painter()
                .rect_filled(rect, v.corner_radius, v.weak_bg_fill);
        }
        let c = rect.center() + vec2(0.0, 1.0);
        let pt = |i: usize| {
            let a = std::f32::consts::PI * (i as f32 / 5.0 - 0.5);
            let r = if i.is_multiple_of(2) { 9.0 } else { 3.9 };
            c + vec2(a.cos(), a.sin()) * r
        };
        let gold = Color32::from_rgb(245, 200, 70);
        if on {
            // a star is not convex: the inner pentagon and the five tips
            let inner: Vec<_> = (0..5).map(|k| pt(2 * k + 1)).collect();
            ui.painter()
                .add(egui::Shape::convex_polygon(inner, gold, egui::Stroke::NONE));
            for k in 0..5 {
                let tip = vec![pt(2 * k), pt(2 * k + 1), pt((2 * k + 9) % 10)];
                ui.painter()
                    .add(egui::Shape::convex_polygon(tip, gold, egui::Stroke::NONE));
            }
        } else {
            let outline: Vec<_> = (0..10).map(pt).collect();
            ui.painter().add(egui::Shape::closed_line(
                outline,
                egui::Stroke::new(1.5, v.fg_stroke.color),
            ));
        }
    }
    resp.on_hover_text(if on {
        "Bookmarked. Click to remove"
    } else {
        "Click to bookmark this frequency and mode"
    })
}

/// "ADC level" and a row of segments; the peak holds for 1.5 s.
fn adc_meter(ui: &mut Ui, db: Option<f32>, hold: &mut Option<(f32, f64)>) {
    let now = ui.input(|i| i.time);
    if let Some(d) = db {
        match hold {
            Some((h, t)) if *h >= d && now - *t < 1.5 => {}
            _ => *hold = Some((d, now)),
        }
    }
    let shown = hold.map(|h| h.0);
    ui.vertical(|ui| {
        ui.horizontal(|ui| {
            ui.weak("ADC level");
            match shown {
                Some(d) => ui.weak(format!("{d:.0} dBFS")),
                None => ui.weak("-"),
            };
        });
        let (rect, resp) = ui.allocate_exact_size(vec2(200.0, 12.0), Sense::hover());
        let p = ui.painter_at(rect);
        let lit = adc_segments(shown);
        let w = rect.width() / ADC_SEGMENTS as f32;
        for i in 0..ADC_SEGMENTS {
            let r = Rect::from_min_size(
                pos2(rect.left() + i as f32 * w, rect.top()),
                vec2(w - 2.0, rect.height()),
            );
            let c = if i >= lit {
                ui.visuals().widgets.inactive.bg_fill
            } else if i + 2 >= ADC_SEGMENTS {
                Color32::from_rgb(220, 60, 50)
            } else if i + 6 >= ADC_SEGMENTS {
                Color32::from_rgb(230, 180, 60)
            } else {
                Color32::from_rgb(90, 180, 110)
            };
            p.rect_filled(r, CornerRadius::same(1), c);
        }
        resp.on_hover_text(
            "Peak level of the radio's samples. Red: the ADC clips; lower the gain.",
        );
    });
}

/// The big frequency readout. Scroll on a digit, click its upper or lower
/// half, or push the Up or Down arrow key while the pointer is on it, to step
/// it. Leading zeros are dim, like the C++ app. A double click, or a digit
/// key while the pointer is on it, opens the typed entry (`freq_entry`).
pub fn freq_display(ui: &mut Ui, hz: &mut Hz, id: Id) -> bool {
    let digits = freq_digits(*hz);
    let first = first_significant(&digits);
    let font = FontId::monospace(30.0);
    let dw = ui.ctx().fonts_mut(|f| f.glyph_width(&font, '0'));
    let sep_w = dw * 0.45;
    let h = 40.0;
    let groups = FREQ_DIGITS / 3;
    let total = dw * FREQ_DIGITS as f32 + sep_w * (groups - 1) as f32;
    let (rect, whole) = ui.allocate_exact_size(vec2(total, h), Sense::hover());
    if freq_entry::typing(ui, id) {
        return freq_entry::show(ui, id, rect).is_some_and(|f| {
            *hz = f;
            true
        });
    }
    if whole.contains_pointer()
        && ui.memory(|m| m.focused().is_none())
        && let Some(d) = freq_entry::typed_digit(ui)
    {
        freq_entry::open(ui, id, &d);
    }
    let painter = ui.painter_at(rect);
    let strong = ui.visuals().strong_text_color();
    let dim = ui.visuals().weak_text_color().gamma_multiply(0.6);
    let mut changed = false;
    let mut x = rect.left();
    for (i, &d) in digits.iter().enumerate() {
        let r = Rect::from_min_size(pos2(x, rect.top()), vec2(dw, h));
        let resp = ui.interact(r, id.with(i), Sense::click());
        if resp.hovered() {
            painter.rect_filled(
                r,
                CornerRadius::same(3),
                ui.visuals().widgets.hovered.weak_bg_fill,
            );
            let steps: i32 = ui.input(|inp| {
                inp.events
                    .iter()
                    .map(|e| match e {
                        egui::Event::MouseWheel { delta, .. } if delta.y > 0.0 => 1,
                        egui::Event::MouseWheel { delta, .. } if delta.y < 0.0 => -1,
                        _ => 0,
                    })
                    .sum()
            });
            let keys = ui.input_mut(|inp| {
                i32::from(inp.consume_key(egui::Modifiers::NONE, egui::Key::ArrowUp))
                    - i32::from(inp.consume_key(egui::Modifiers::NONE, egui::Key::ArrowDown))
            });
            // one step for each frame: a wheel notch can come as several events
            let steps = (steps + keys).signum();
            if steps != 0 {
                *hz = step_digit(*hz, i, steps);
                changed = true;
            }
            let up = resp.hover_pos().is_some_and(|p| p.y < r.center().y);
            let tri = if up {
                r.center_top() + vec2(0.0, 3.0)
            } else {
                r.center_bottom() - vec2(0.0, 3.0)
            };
            painter.circle_filled(tri, 2.0, ui.visuals().selection.stroke.color);
        }
        if let Some(p) = resp.interact_pointer_pos().filter(|_| resp.clicked()) {
            let dir = if p.y < r.center().y { 1 } else { -1 };
            // a double click opens the typed entry: its first click is undone
            let twice = resp.double_clicked();
            if twice {
                freq_entry::open(ui, id, "");
            }
            *hz = step_digit(*hz, i, if twice { -dir } else { dir });
            changed = true;
        }
        let color = if i < first { dim } else { strong };
        painter.text(
            r.center(),
            Align2::CENTER_CENTER,
            char::from(b'0' + d),
            font.clone(),
            color,
        );
        x += dw;
        if i % 3 == 2 && i + 1 < FREQ_DIGITS {
            painter.text(
                pos2(x + sep_w * 0.5, r.center().y),
                Align2::CENTER_CENTER,
                ".",
                font.clone(),
                if i < first { dim } else { strong },
            );
            x += sep_w;
        }
    }
    changed
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn steps_and_meter() {
        assert_eq!(step_text(10.0), "10 Hz");
        assert_eq!(step_text(12_500.0), "12.5 kHz");
        assert_eq!(step_text(6_250.0), "6.25 kHz");
        assert_eq!(step_text(2e6), "2 MHz");
        assert_eq!(adc_segments(None), 0);
        assert_eq!(adc_segments(Some(f32::NAN)), 0);
        assert_eq!(adc_segments(Some(-100.0)), 0);
        assert_eq!(adc_segments(Some(0.0)), ADC_SEGMENTS);
        assert_eq!(adc_segments(Some(-30.0)), ADC_SEGMENTS / 2);
    }
}
