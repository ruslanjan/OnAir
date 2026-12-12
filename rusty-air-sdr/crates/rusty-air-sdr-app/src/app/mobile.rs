// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The phone layout: the window of a phone in portrait, or of a narrow
//! window on a small screen (View > Phone layout).
//!
//! The parts are the parts of the desktop layout, one at a time:
//! * at the top, a short top bar (`widgets::phone_bar`): Start/Stop, the
//!   frequency, the mode and the volume;
//! * in the middle, the page of the selected tab;
//! * at the bottom, the tabs: Spectrum (the spectrum and the waterfall),
//!   Radio (the left panel), Modes (the mode list), Decodes (the right
//!   panel) and More (Transmit, Ham, Scan, the menus, the settings).
//!
//! The menu bar, the status bar and the docking are not on the screen; the
//! More tab has the menus. Only the page on the screen is drawn, so a
//! phone draws less than a desktop window.

use super::RustyAirSdrApp;
use crate::format::format_freq;
use crate::settings::Workspace;
use crate::widgets::mode_picker::{mode_tree, tune_toggle};
use crate::widgets::phone_bar::{PhoneTab, TOUCH_H, phone_bar, phone_tabs};
use crate::widgets::spectrum::Band;
use crate::widgets::toolbar::ToolbarState;
use egui::{Panel, RichText, Ui, vec2};
use std::sync::Arc;

/// The recordings that the file list of the phone layout shows.
pub(super) const IQ_EXTENSIONS: [&str; 10] = ["cu8", "cs8", "cs16", "ci16", "cf32", "iq", "raw", "bin", "wav", "sigmf-meta"];
/// Most files in the list.
const MAX_FILES: usize = 200;

/// The state of the phone layout (not saved).
#[derive(Default)]
pub(super) struct MobileUi {
    /// The phone layout is on the screen in this frame.
    pub on: bool,
    pub tab: PhoneTab,
    /// The file list is open (Android has no file dialog): its folder and files.
    pub files: Option<(std::path::PathBuf, Vec<std::path::PathBuf>)>,
    /// A notice for the user (where a file went), and when it came.
    pub notice: Option<(String, f64)>,
    /// When a finger was last on the screen (seconds of egui's clock).
    pub last_touch: f64,
}

/// Time that a notice stays on the screen, seconds.
const NOTICE_TIME: f64 = 20.0;

/// Why a zoom control is off.
pub(super) const ZOOM_OFF: &str = "Start the receiver to zoom (or the view is at the end of the zoom)";

impl RustyAirSdrApp {
    /// True when this frame uses the phone layout.
    pub(crate) fn phone(&self, ctx: &egui::Context) -> bool {
        self.s.prefs.phone.active(ctx.content_rect().size(), cfg!(target_os = "android"))
    }

    /// Shows a tab of the phone layout (also from a test or the command line).
    pub(super) fn show_phone_tab(&mut self, tab: PhoneTab) {
        self.mobile.tab = tab;
        self.s.workspace = Workspace::Rx;
    }

    /// Closes the windows (the sheets of the phone layout).
    fn close_sheets(&mut self) {
        self.about_open = false;
        self.station_open = false;
        self.settings_window.open = false;
        self.codecs_window.open = false;
        self.s.open_panels.clear();
        self.mobile.files = None;
    }

    /// Takes the answer of the file picker of Android (`crate::picker`).
    pub(super) fn picker_poll(&mut self, ctx: &egui::Context) {
        use crate::picker::PickFor;
        if crate::picker::pending() {
            // the copy of the picked file ends without an event of the window
            ctx.request_repaint_after(std::time::Duration::from_millis(300));
        }
        let Some((what, answer)) = crate::picker::poll() else {
            return;
        };
        match (what, answer) {
            (_, Ok(None)) => {}
            (_, Err(why)) => crate::filedlg::set_notice(format!("The file could not be read: {why}.")),
            (PickFor::IqFile, Ok(Some(path))) => {
                self.mobile.files = None;
                self.use_file(&path);
                self.show_phone_tab(PhoneTab::Spectrum);
            }
            (PickFor::Codecs, Ok(Some(path))) => {
                let mut report = crate::codec_import::Report::default();
                match rusty_air_sdr_codecs::paths::user_codec_dir() {
                    Some(to) => crate::codec_import::import_file(&path, &to, &mut report),
                    None => report.refused.push((path.display().to_string(), "no codecs folder".into())),
                }
                // the copy in the files folder is not necessary after the import
                let _ = std::fs::remove_file(&path);
                self.codecs.rescan();
                crate::filedlg::set_notice(report.text().unwrap_or_else(|| "These codecs are installed already.".to_owned()));
            }
        }
    }

    /// One frame of the phone layout.
    pub(super) fn phone_ui(&mut self, ui: &mut Ui) {
        let snap = Arc::clone(&self.snap);
        let st = ToolbarState {
            running: snap.running,
            engine_ok: self.engine.is_ok(),
            status: &snap.status,
            recording: self.recording(),
            adc_peak_db: snap.adc_peak_db,
            listen: self.band().center + self.s.offset,
            cleanup: &snap.cleanup.stats,
            starred: self.starred,
        };
        let s = &mut self.s;
        let top = Panel::top("phone-top").show(ui, |ui| phone_bar(ui, s, &st)).inner;
        self.toolbar_actions(top.bar);
        if top.open_modes {
            self.show_phone_tab(PhoneTab::Modes);
        }
        let on_page = self.s.workspace == Workspace::Rx;
        let picked = Panel::bottom("phone-tabs")
            .show(ui, |ui| {
                self.notice_line(ui);
                // a page of the More tab keeps the More tab lit
                phone_tabs(ui, if on_page { self.mobile.tab } else { PhoneTab::More })
            })
            .inner;
        if let Some(t) = picked {
            self.show_phone_tab(t);
            self.close_sheets();
        }
        // the windows are sheets over the page (`widgets::sheet`)
        crate::widgets::sheet::set_area(ui.ctx(), Some(ui.available_rect_before_wrap()));
        egui::CentralPanel::default().show(ui, |ui| {
            if self.s.workspace != Workspace::Rx {
                self.workspace_page(ui);
                return;
            }
            match self.mobile.tab {
                PhoneTab::Spectrum => self.central(ui),
                PhoneTab::Radio => self.left_panel(ui),
                PhoneTab::Modes => self.phone_modes(ui),
                PhoneTab::Decodes => self.right_panel(ui),
                PhoneTab::More => self.phone_more(ui),
            }
        });
        self.file_list(ui.ctx());
    }

    /// The notice of a file dialog of Android ("Saved to ..."), for some seconds.
    fn notice_line(&mut self, ui: &mut Ui) {
        let now = ui.input(|i| i.time);
        if let Some(text) = crate::filedlg::take_notice() {
            self.mobile.notice = Some((text, now));
        }
        let Some((text, at)) = &self.mobile.notice else {
            return;
        };
        if now - at > NOTICE_TIME {
            self.mobile.notice = None;
            return;
        }
        let mut close = false;
        ui.horizontal_wrapped(|ui| {
            ui.label(text);
            close = ui.small_button("OK").clicked();
        });
        if close {
            self.mobile.notice = None;
        }
        ui.ctx().request_repaint_after(std::time::Duration::from_secs(1));
    }

    /// The Modes tab: the mode tree over the whole page.
    fn phone_modes(&mut self, ui: &mut Ui) {
        egui::ScrollArea::vertical().id_salt("phone-modes").auto_shrink([false, false]).show(ui, |ui| {
            tune_toggle(ui, &mut self.s.mode_tunes);
            if mode_tree(ui, &mut self.s.mode, &mut self.mode_search) {
                self.mode_picked_now(ui.ctx());
                self.show_phone_tab(PhoneTab::Spectrum);
            }
        });
    }

    /// The More tab: the other pages, the windows and the menus.
    fn phone_more(&mut self, ui: &mut Ui) {
        egui::ScrollArea::vertical().id_salt("phone-more").auto_shrink([false, false]).show(ui, |ui| {
            let w = ui.available_width();
            let big = |ui: &mut Ui, text: &str, tip: &str| ui.add_sized(vec2(w, TOUCH_H), egui::Button::new(RichText::new(text).size(16.0))).on_hover_text(tip).clicked();
            ui.label(RichText::new("Pages").strong());
            for (ws, text, tip) in [
                (Workspace::Tx, "Transmit", "Transmit"),
                (Workspace::Ham, "Ham", "Amateur radio: operate, logbook, awards, spots"),
                (Workspace::Scan, "Scan", "Sweep a frequency range, hunt a channel list, the hit log"),
            ] {
                if big(ui, text, tip) {
                    self.s.workspace = ws;
                }
            }
            ui.add_space(8.0);
            ui.label(RichText::new("Windows").strong());
            if big(ui, "Memory", "The memories (stored frequencies)") {
                self.open_panel("store_memories");
            }
            if big(ui, "Open IQ file", "Play a recording") {
                self.open_file();
            }
            if big(ui, "Settings", "All the settings, with a search") {
                self.settings_window.open = true;
            }
            if big(ui, "About", "Version, licence and credits") {
                self.about_open = true;
            }
            ui.add_space(8.0);
            ui.label(RichText::new("Menus").strong());
            egui::ScrollArea::horizontal().id_salt("phone-menus").show(ui, |ui| self.menu(ui));
            ui.add_space(8.0);
            ui.label(RichText::new("Layout").strong());
            if big(ui, "Use the desktop layout", "The layout of a large screen. View > Phone layout brings this layout back.") {
                self.s.prefs.phone = crate::prefs::PhoneLayout::Off;
            }
            ui.add_space(8.0);
            ui.weak(rusty_air_sdr_core::ATTRIBUTION);
        });
    }

    /// The header of the spectrum in the phone layout: the centre, the
    /// tuning step buttons, the zoom buttons and the width of the view.
    pub(super) fn phone_spectrum_header(&mut self, ui: &mut Ui, band: Band, vis: Band) {
        ui.horizontal(|ui| {
            let b = |ui: &mut Ui, text: &str, tip: &str| ui.add(egui::Button::new(text).min_size(vec2(40.0, 34.0))).on_hover_text(tip).clicked();
            if b(ui, "<", "One tuning step down") {
                self.tune_steps(-1);
            }
            if b(ui, ">", "One tuning step up") {
                self.tune_steps(1);
            }
            ui.separator();
            // no spectrum yet (stopped): nothing to zoom into
            let max = crate::widgets::view::max_zoom_for(self.snap.spectrum.len(), crate::settings::MAX_ZOOM);
            let z = |ui: &mut Ui, on: bool, text: &str, tip: &str| {
                ui.add_enabled(on, egui::Button::new(text).min_size(vec2(40.0, 34.0))).on_hover_text(tip).on_disabled_hover_text(ZOOM_OFF).clicked()
            };
            if z(ui, self.s.zoom > 1.0, "\u{2212}", "Zoom out") {
                self.s.zoom = (self.s.zoom / 2.0).max(1.0);
            }
            if z(ui, self.s.zoom < max, "+", "Zoom in") {
                self.s.zoom = (self.s.zoom * 2.0).min(max);
            }
            if ui.add_enabled(self.s.zoom > 1.0, egui::Button::new("All").min_size(vec2(40.0, 34.0))).on_hover_text("Show the whole band").clicked() {
                self.s.zoom = 1.0;
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.weak(format!("BW {}", super::central::hz_text(vis.rate))).on_hover_text(format!("The radio's centre frequency is {}", format_freq(band.center)));
            });
        });
    }

    /// Opens the file list of the phone layout on `dir` (Android: the files folder of the app),
    /// with the IQ recordings of the app (its `Recordings` folder) first.
    pub(super) fn open_file_list(&mut self, dir: std::path::PathBuf) {
        let mut files = crate::filedlg::list_files(&dir.join("Recordings"), &IQ_EXTENSIONS, MAX_FILES);
        files.extend(crate::filedlg::list_files(&dir, &IQ_EXTENSIONS, MAX_FILES.saturating_sub(files.len())));
        self.mobile.files = Some((dir, files));
    }

    /// The file list: the recordings of the files folder.
    fn file_list(&mut self, ctx: &egui::Context) {
        let Some((dir, files)) = &self.mobile.files else {
            return;
        };
        let (mut open, mut picked, mut again) = (true, None, false);
        egui::Window::new("Open IQ file").open(&mut open).collapsible(false).anchor(egui::Align2::CENTER_CENTER, vec2(0.0, 0.0)).show(ctx, |ui| {
            ui.label(format!("Recordings in {}", dir.display()));
            ui.weak("Copy recordings to this folder with a file manager or from a computer.");
            again = ui.button("Read the folder again").clicked();
            if cfg!(target_os = "android") && ui.button("Pick a file on the phone…").on_hover_text("Opens the file picker of Android. The file is copied into the folder of the app.").clicked() {
                // an error is shown as a notice (`picker::start`)
                let _ = crate::picker::start(crate::picker::PickFor::IqFile);
            }
            ui.separator();
            if files.is_empty() {
                ui.label("No recordings in this folder.");
            }
            egui::ScrollArea::vertical().max_height(360.0).show(ui, |ui| {
                for p in files {
                    let name = p.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
                    if ui.add(egui::Button::new(name).min_size(vec2(ui.available_width(), 38.0))).clicked() {
                        picked = Some(p.clone());
                    }
                }
            });
        });
        if again {
            let dir = dir.clone();
            self.open_file_list(dir);
            let n = self.mobile.files.as_ref().map_or(0, |f| f.1.len());
            crate::notice::show(&self.egui_ctx, format!("{n} recordings in the folder"));
        }
        if let Some(p) = picked {
            self.mobile.files = None;
            self.use_file(&p);
            self.show_phone_tab(PhoneTab::Spectrum);
        } else if !open {
            self.mobile.files = None;
        }
    }
}
