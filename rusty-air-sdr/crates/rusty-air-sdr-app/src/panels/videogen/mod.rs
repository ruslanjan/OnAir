// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tools > Digital video generator: a test picture or a still picture as an
//! MPEG transport stream in a `.ts` file or as a UDP or RTP stream, with an
//! overlay, a bitrate estimate and the Digital Television Mode Selector
//! (port of `app/panels/videogen_ui.cpp` and `videogen_modes_ui.cpp`; the
//! core is the crate `rusty-air-sdr-videogen`).
//!
//! The tool stands alone: it does not change the receiver or the
//! transmitter. The encoder and the network work run on a worker thread.
//! The settings are kept in `videogen.txt`, `videogen_overlay.txt` and
//! `videogen_modes.txt` of the data folder, as the C++ program does.

mod encode_tab;
mod modes_tab;
mod persist;
mod preview_tab;
#[cfg(test)]
mod tests;

use super::{Panel, PanelCtx, PanelGroup};
use egui::{Color32, RichText, TextureHandle, Ui};
use rusty_air_sdr_videogen::generator::{GenConfig, GenStats, VideoGenerator};
use rusty_air_sdr_videogen::output::{Output, stream_url, vlc_open_url};
use rusty_air_sdr_videogen::overlay::{load_layout, save_layout};
use rusty_air_sdr_videogen::overlay_draw::OverlayRenderer;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant};

/// The panels of the video generator.
pub fn panels() -> Vec<Box<dyn Panel>> {
    vec![Box::new(VideoGenPanel::new(rusty_air_sdr_store::default_root()))]
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Tab {
    Encode,
    Preview,
    Modes,
}

pub struct VideoGenPanel {
    root: PathBuf,
    cfg: GenConfig,
    /// Show the output, the sound and every encoding setting.
    advanced: bool,
    tab: Tab,
    generator: VideoGenerator,
    /// The generator runs for the preview only.
    previewing: bool,
    /// The settings text of the run in progress (a preview starts again when it changes).
    run_key: String,
    stats: GenStats,
    error: String,
    /// The picture of the Preview tab and what it shows.
    tex: Option<TextureHandle>,
    tex_serial: u64,
    card_key: String,
    renderer: OverlayRenderer,
    selected: Option<usize>,
    /// The drag in progress changes the size of the selected block (not its place).
    resizing: bool,
    magnetic: bool,
    new_param: usize,
    sel: modes_tab::Sel,
    /// The texts last written to the three files.
    saved: [String; 3],
    last_save: Instant,
}

impl VideoGenPanel {
    pub fn new(root: PathBuf) -> Self {
        let mut cfg = GenConfig::default();
        let mut advanced = false;
        let read = |name: &str| std::fs::read_to_string(root.join(name)).unwrap_or_default();
        let saved = [
            read(persist::SETTINGS_FILE),
            read(persist::OVERLAY_FILE),
            read(persist::MODES_FILE),
        ];
        persist::config_from_text(&saved[0], &mut cfg, &mut advanced);
        cfg.overlay = load_layout(&saved[1]);
        let mut sel = modes_tab::Sel::default();
        sel.load_text(&saved[2]);
        // the overlay text uses the font of the interface
        let font = egui::FontDefinitions::default()
            .font_data
            .get("Ubuntu-Light")
            .map(|d| Arc::new(d.font.as_ref().as_ref().to_vec()));
        let mut renderer = OverlayRenderer::new();
        if let Some(f) = &font {
            renderer.set_font(f);
        }
        cfg.font = font;
        VideoGenPanel {
            root,
            cfg,
            advanced,
            tab: Tab::Encode,
            generator: VideoGenerator::new(),
            previewing: false,
            run_key: String::new(),
            stats: GenStats::default(),
            error: String::new(),
            tex: None,
            tex_serial: 0,
            card_key: String::new(),
            renderer,
            selected: None,
            resizing: false,
            magnetic: true,
            new_param: 0,
            sel,
            saved,
            last_save: Instant::now(),
        }
    }

    /// The generator encodes (not only a preview).
    fn encoding(&self) -> bool {
        self.generator.running() && !self.previewing
    }

    fn start(&mut self, preview: bool) {
        self.generator.stop();
        let mut c = self.cfg.clone();
        c.preview_only = preview;
        self.error.clear();
        self.run_key = persist::config_text(&self.cfg, self.advanced);
        match self.generator.start(c) {
            Ok(()) => self.previewing = preview,
            Err(e) => {
                self.previewing = false;
                self.error = e;
            }
        }
    }

    fn stop(&mut self) {
        self.generator.stop();
        self.previewing = false;
        self.stats = self.generator.stats();
    }

    /// Writes the three settings files when their text changed, at most once a second.
    fn save_soon(&mut self) {
        if self.last_save.elapsed() < Duration::from_secs(1) {
            return;
        }
        self.last_save = Instant::now();
        let texts = [
            persist::config_text(&self.cfg, self.advanced),
            save_layout(&self.cfg.overlay),
            self.sel.save_text(),
        ];
        let names = [
            persist::SETTINGS_FILE,
            persist::OVERLAY_FILE,
            persist::MODES_FILE,
        ];
        for ((text, name), saved) in texts.into_iter().zip(names).zip(self.saved.iter_mut()) {
            if text != *saved {
                let _ = std::fs::create_dir_all(&self.root);
                if let Err(e) = rusty_air_sdr_store::util::write_atomic(&self.root.join(name), text.as_bytes()) {
                    log::warn!("video generator: cannot write {name}: {e}");
                }
                *saved = text;
            }
        }
    }

    fn top_bar(&mut self, ui: &mut Ui) {
        let encoding = self.encoding();
        let file = self.cfg.output == Output::File;
        ui.horizontal_wrapped(|ui| {
            if encoding {
                if ui.button("Stop").clicked() {
                    self.stop();
                }
            } else {
                let label = if file { "Start encoding" } else { "Start streaming" };
                if ui.button(RichText::new(label).strong()).clicked() {
                    self.start(false);
                }
                if self.previewing {
                    if ui.button("Stop preview").clicked() {
                        self.stop();
                    }
                } else if ui
                    .button("Start preview")
                    .on_hover_text("Run the input with the overlay in real time. Nothing is encoded, written or sent.")
                    .clicked()
                {
                    self.start(true);
                    self.tab = Tab::Preview;
                }
            }
            let s = &self.stats;
            if encoding {
                ui.label(format!(
                    "{} {:.1} s, {} pictures, {:.0} kbit/s",
                    if file { "Encoding" } else { "Streaming" },
                    s.seconds,
                    s.frames,
                    s.kbps
                ));
                if file {
                    ui.add(egui::ProgressBar::new(s.progress as f32).desired_width(120.0).show_percentage());
                }
                if s.late_frames > 0 {
                    ui.colored_label(ui.visuals().warn_fg_color, format!("{} pictures late", s.late_frames)).on_hover_text(
                        "The computer is too slow for real time: use a lower resolution or frame rate.",
                    );
                }
                if s.repeated_frames > 0 {
                    ui.colored_label(ui.visuals().warn_fg_color, format!("{} pictures repeated", s.repeated_frames))
                        .on_hover_text("The video bitrate has no room for every picture: raise it, or lower the resolution or the frame rate.");
                }
            } else if s.finished && !self.previewing && s.frames > 0 && s.error.is_empty() && s.bytes > 0 {
                ui.weak(format!("Done: {:.1} s, {:.1} MB", s.seconds, s.bytes as f64 / 1e6));
            }
        });
        if encoding && !file {
            ui.horizontal_wrapped(|ui| {
                let url = stream_url(self.cfg.output, &self.cfg.host, self.cfg.port);
                ui.monospace(&url);
                if ui.small_button("Copy").clicked() {
                    ui.ctx().copy_text(url);
                }
                ui.weak(format!(
                    "In VLC on the receiving computer: {}",
                    vlc_open_url(self.cfg.output, &self.cfg.host, self.cfg.port)
                ));
            });
        }
        let err = if self.error.is_empty() {
            &self.stats.error
        } else {
            &self.error
        };
        if !err.is_empty() {
            ui.colored_label(Color32::from_rgb(230, 80, 80), err);
        }
    }
}

impl Panel for VideoGenPanel {
    fn id(&self) -> &'static str {
        "videogen_generator"
    }

    fn title(&self) -> &str {
        "Digital video generator"
    }

    fn group(&self) -> PanelGroup {
        PanelGroup::Tools
    }

    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if self.generator.running() {
            self.stats = self.generator.stats();
            self.generator.set_overlay(&self.cfg.overlay);
            // a preview follows the input, the resolution and the frame rate
            if self.previewing && persist::config_text(&self.cfg, self.advanced) != self.run_key {
                self.start(true);
            }
        } else if self.stats.running || self.previewing {
            self.stats = self.generator.stats();
            self.previewing = false;
        }
        self.save_soon();
    }

    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        self.top_bar(ui);
        ui.horizontal(|ui| {
            ui.selectable_value(&mut self.tab, Tab::Encode, "Sources and encoding");
            ui.selectable_value(&mut self.tab, Tab::Preview, "Preview");
            ui.selectable_value(
                &mut self.tab,
                Tab::Modes,
                "Digital Television Mode Selector",
            );
        });
        ui.separator();
        match self.tab {
            Tab::Encode => self.encode_tab(ui),
            Tab::Preview => self.preview_tab(ui),
            Tab::Modes => {
                let kbps = rusty_air_sdr_videogen::params::estimate(&self.cfg.enc).mux;
                self.sel.ui(ui, kbps);
            }
        }
        if self.generator.running() {
            ui.ctx().request_repaint_after(Duration::from_millis(100));
        }
    }
}
