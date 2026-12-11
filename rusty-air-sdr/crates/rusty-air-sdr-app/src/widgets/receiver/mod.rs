// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Receiver tab (as in the C++ app): the carriers in the span with
//! level, SNR, width and state, and under them "Why: decoding well" - the
//! receiver's own numbers (`rusty_air_sdr_core::quality`). Also the badges of the
//! voice modes: lock, voice codec, encrypted call.

pub mod carriers;

use crate::format::format_freq;
use carriers::Carriers;
use egui::{Color32, RichText, Ui};
use rusty_air_sdr_core::quality::{DECODING_ERRORS, DECODING_WELL, QUALITY_KEY};
use rusty_air_sdr_core::{Hz, ModeId, RxStatus, TableOut};
use std::sync::Arc;
use std::time::Instant;

const GOOD: Color32 = Color32::from_rgb(110, 200, 120);
const WARN: Color32 = Color32::from_rgb(230, 170, 60);

/// The speech codec plug-in of a digital voice mode: (plug-in id, name).
pub fn voice_codec(mode: ModeId) -> Option<(&'static str, &'static str)> {
    Some(match mode.0 {
        "p25" => ("imbe", "IMBE"),
        "dmr" | "nxdn" | "dpmr_pmr446" | "p25_phase_2" => ("ambe2", "AMBE+2"),
        "d_star" => ("ambe", "AMBE"),
        "yaesu_fusion" => ("ysf", "Fusion codec"),
        "tetra" => ("tetra", "TETRA codec"),
        _ => return None,
    })
}

/// The receiver's quality table among the tables of the snapshot.
pub fn quality_of(tables: &[Arc<TableOut>]) -> Option<&TableOut> {
    tables.iter().find(|t| t.key == QUALITY_KEY).map(|t| &**t)
}

fn badge(ui: &mut Ui, text: &str, fill: Color32, hover: &str) {
    let label = RichText::new(text).small().color(Color32::from_rgb(16, 18, 20));
    egui::Frame::NONE.fill(fill).corner_radius(3).inner_margin(egui::Margin::symmetric(5, 1)).show(ui, |ui| ui.label(label)).response.on_hover_text(hover);
}

/// A badge that is a button (the pointer changes on it). True when it was clicked.
fn badge_button(ui: &mut Ui, text: &str, fill: Color32, hover: &str) -> bool {
    let label = RichText::new(text).small().color(Color32::from_rgb(16, 18, 20));
    let button = egui::Button::new(label).fill(fill).corner_radius(3).frame(true).small();
    ui.add(button).on_hover_cursor(egui::CursorIcon::PointingHand).on_hover_text(hover).clicked()
}

/// Where the click on the "codec missing" badge is kept until the app opens the Voice codecs window.
fn open_codecs_id() -> egui::Id {
    egui::Id::unique("open-voice-codecs")
}

/// True, one time, after a click on the "codec missing" badge: the app then opens Help > Voice codecs.
pub fn take_open_codecs(ctx: &egui::Context) -> bool {
    ctx.data_mut(|d| d.remove_temp::<bool>(open_codecs_id())).unwrap_or(false)
}

/// The badge row of a voice mode. `encrypted`: the name of an encrypted call
/// that is on the air now.
pub fn badges(ui: &mut Ui, mode: ModeId, running: bool, status: &RxStatus, encrypted: Option<&str>) {
    ui.horizontal_wrapped(|ui| {
        if running && status.locked {
            badge(ui, "locked", GOOD, "The receiver has the frame sync of this mode");
        } else if running {
            badge(ui, "searching", Color32::from_gray(150), "The receiver looks for the frame sync of this mode");
        } else {
            badge(ui, "stopped", Color32::from_gray(110), "Press Start to listen");
        }
        if let Some((id, name)) = voice_codec(mode) {
            if rusty_air_sdr_core::codec::available(id) {
                badge(ui, &format!("{name} ready"), GOOD, "The speech codec plug-in is loaded: clear calls are played");
            } else {
                let hover = "No speech codec plug-in: calls are listed but not played. Click to see how to install it (Help > Voice codecs).";
                if badge_button(ui, &format!("{name} missing: how to install…"), WARN, hover) {
                    ui.ctx().data_mut(|d| d.insert_temp(open_codecs_id(), true));
                }
            }
        }
        if let Some(name) = encrypted {
            badge(ui, "encrypted call: not decoded", WARN, &format!("{name} is encrypted. Encrypted calls are listed but never decoded."));
        }
    });
}

fn verdict_color(ui: &Ui, verdict: &str) -> Color32 {
    match verdict {
        DECODING_WELL => GOOD,
        DECODING_ERRORS => WARN,
        _ => ui.visuals().weak_text_color(),
    }
}

/// "Why: decoding well" and the receiver's numbers. Without a quality table
/// (a mode that gives none) the lock, level and SNR of the status are shown.
pub fn quality_ui(ui: &mut Ui, table: Option<&TableOut>, running: bool, status: &RxStatus) {
    let fallback;
    let (verdict, rows): (&str, &[Vec<String>]) = match table {
        Some(t) if running => (t.title.as_str(), &t.rows),
        _ => {
            let mut rows = vec![vec!["state".to_owned(), if status.text.is_empty() { "-".to_owned() } else { status.text.clone() }]];
            if running {
                rows.push(vec!["level".into(), format!("{:.1} dBFS", status.level_db)]);
                rows.push(vec!["SNR".into(), status.snr_db.map_or("not measured".into(), |s| format!("{s:.1} dB"))]);
                rows.push(vec!["decodes".into(), status.decodes.to_string()]);
            }
            fallback = rows;
            let v = match (running, status.locked) {
                (false, _) => "stopped",
                (true, true) => "locked",
                (true, false) => "looking for a signal",
            };
            (v, &fallback)
        }
    };
    ui.horizontal(|ui| {
        ui.label("Why:");
        ui.colored_label(verdict_color(ui, verdict), verdict);
    });
    egui::Grid::new("quality-rows").num_columns(2).spacing([24.0, 2.0]).show(ui, |ui| {
        for r in rows {
            ui.weak(r.first().map_or("", String::as_str));
            ui.add(egui::Label::new(RichText::new(r.get(1).map_or("", String::as_str)).monospace()).wrap());
            ui.end_row();
        }
    });
}

/// What the tab needs from the app this frame.
pub struct ReceiverCtx<'a> {
    pub spectrum: &'a [f32],
    pub seq: u64,
    pub center: Hz,
    pub rate: f64,
    /// The channel (absolute, Hz) and its width.
    pub channel: Hz,
    pub channel_width: Hz,
    pub running: bool,
    pub status: &'a RxStatus,
    pub quality: Option<&'a TableOut>,
}

#[derive(Default)]
pub struct ReceiverPanel {
    pub carriers: Carriers,
    pub on_air_only: bool,
}

fn age_text(secs: u64) -> String {
    if secs >= 3600 {
        format!("{} h {} min", secs / 3600, secs / 60 % 60)
    } else if secs >= 60 {
        format!("{} min", secs / 60)
    } else {
        format!("{secs} s")
    }
}

impl ReceiverPanel {
    /// Draw the tab. Returns the frequency of a carrier the user tunes to.
    pub fn ui(&mut self, ui: &mut Ui, cx: &ReceiverCtx<'_>) -> Option<Hz> {
        let now = Instant::now();
        if cx.running {
            self.carriers.update(cx.spectrum, cx.seq, cx.center, cx.rate, now);
        }
        let mut tune = None;
        let list = self.carriers.list();
        ui.horizontal_wrapped(|ui| {
            ui.label("Carriers in the span").on_hover_text("Found in the spectrum: every signal well above the noise floor. Tune puts the channel on it.");
            ui.checkbox(&mut self.on_air_only, "on air only");
        });
        if cx.running {
            ui.weak(format!("noise {:.1} dB, {} carriers, at most {}", self.carriers.noise_db(), list.len(), carriers::MAX_CARRIERS));
        } else {
            ui.weak("Stopped. Press Start to see the carriers.");
        }
        let half = 0.5 * cx.channel_width.abs().max(1.0);
        egui::ScrollArea::horizontal().id_salt("carriers-scroll").show(ui, |ui| {
            egui::Grid::new("carriers-grid").num_columns(8).striped(true).show(ui, |ui| {
                for h in ["", "Carrier MHz", "Level dB", "SNR dB", "Width kHz", "State", "Seen", "Age"] {
                    ui.label(RichText::new(h).strong());
                }
                ui.end_row();
                for c in list.iter().filter(|c| c.on_air || !self.on_air_only) {
                    let mine = (c.freq - cx.channel).abs() <= half.max(0.5 * c.width_hz);
                    if ui.add_enabled(!mine, egui::Button::new("Tune").small()).on_hover_text(format!("Put the channel on {}", format_freq(c.freq))).clicked() {
                        tune = Some(c.freq);
                    }
                    ui.monospace(format!("{:.4}", c.freq / 1e6));
                    ui.monospace(format!("{:.1}", c.level_db));
                    ui.monospace(format!("{:.1}", c.snr_db));
                    ui.monospace(format!("{:.1}", c.width_hz / 1e3));
                    match (mine, cx.status.locked) {
                        (true, true) => ui.colored_label(GOOD, "decoding"),
                        (true, false) => ui.label("searching"),
                        _ => ui.weak("not tuned"),
                    };
                    if c.on_air {
                        ui.label("on air");
                    } else {
                        ui.weak(format!("held {} s", now.duration_since(c.last).as_secs()));
                    }
                    ui.label(age_text(now.duration_since(c.first).as_secs()));
                    ui.end_row();
                }
            });
        });
        ui.add_space(6.0);
        ui.separator();
        quality_ui(ui, cx.quality, cx.running, cx.status);
        tune
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A click on the "codec missing" badge is given to the app one time.
    #[test]
    fn the_request_to_open_the_codecs_window_is_taken_once() {
        let ctx = egui::Context::default();
        assert!(!take_open_codecs(&ctx));
        ctx.data_mut(|d| d.insert_temp(open_codecs_id(), true));
        assert!(take_open_codecs(&ctx));
        assert!(!take_open_codecs(&ctx));
    }

    /// Without a codec, the badge of a voice mode is a button, and its click asks for the window.
    #[test]
    fn the_missing_codec_badge_is_a_button() {
        use egui_kittest::kittest::Queryable;
        let mut h = egui_kittest::Harness::builder().with_max_steps(60).build_ui(|ui| {
            badges(ui, ModeId("dmr"), false, &RxStatus::default(), None);
        });
        h.run();
        h.get_by_label_contains("AMBE+2 missing").click();
        h.run();
        assert!(take_open_codecs(&h.ctx));
    }
}
