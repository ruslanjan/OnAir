// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The settings pane of the Transcripts window, with the tabs and the
//! sections of the C++ app: Transcription, Subtitles and captions, Speech
//! model.

use super::stt_hub::*;
use super::stt_panel::TranscriptsPanel;
use super::*;
use onair_voice::captions::{CAPTION_STANDARDS, CaptionSource, CaptionText};
use onair_voice::models::{
    DownloadState, SPEECH_MODELS, find_speech_model, model_present, user_speech_models,
};
use onair_voice::transcribe::TranscriberStats;

#[derive(PartialEq, Clone, Copy, Default)]
pub(super) enum SetTab {
    #[default]
    Transcription,
    Captions,
    Model,
}

/// The languages of the C++ list.
pub(super) const LANGS: [(&str, &str); 16] = [
    ("en", "English"),
    ("auto", "Auto-detect (needs a multilingual model)"),
    ("de", "Deutsch"),
    ("fr", "Français"),
    ("es", "Español"),
    ("it", "Italiano"),
    ("nl", "Nederlands"),
    ("pl", "Polski"),
    ("pt", "Português"),
    ("lt", "Lietuvių"),
    ("ru", "Русский"),
    ("hu", "Magyar"),
    ("tr", "Türkçe"),
    ("ar", "العربية"),
    ("zh", "中文"),
    ("ja", "日本語"),
];

pub(super) const COLUMN_NAMES: [&str; 7] = [
    "Time (UTC)",
    "Time (local)",
    "Channel",
    "Frequency",
    "Text",
    "Aircraft",
    "Confidence",
];

const TIP_AUDIO: &str = "Current receiver audio in other supported modes (FM, AM, amateur, CB, digital voice ...). Airband and Marine VHF use their own source switches.";
const TIP_PROGRAM: &str = "The whisper.cpp command line program (whisper-cli). Give its name when it is in the PATH, or its full path. RustyAirSDR does not include a speech engine.";
const CAPTION_NOTE: &str = "Captions are generated locally with the offline speech model and shown on the receiver. They are kept in memory unless you save them. Music is skipped.";
const SLOW_NOTE: &str = "The speech engine is slower than the audio: use a smaller model or fewer CPU threads. The oldest speech is skipped, never the newest.";

fn section(ui: &mut Ui, heading: &str) {
    ui.add_space(6.0);
    ui.strong(heading);
    ui.separator();
}

fn processing(st: &TranscriberStats) -> String {
    format!(
        "Heard {}, kept {}, left out {} (silence, noise, repeats), skipped {} (too slow), errors {}, speed {:.2} x real time",
        st.segments, st.kept, st.filtered, st.dropped, st.errors, st.avg_rtf
    )
}

impl TranscriptsPanel {
    pub(super) fn settings_ui(&mut self, ui: &mut Ui) {
        ui.horizontal_wrapped(|ui| {
            for (t, n) in [
                (SetTab::Transcription, "Transcription"),
                (SetTab::Captions, "Subtitles and captions"),
                (SetTab::Model, "Speech model"),
            ] {
                ui.selectable_value(&mut self.tab, t, n);
            }
        });
        let before = self.s.clone();
        egui::ScrollArea::vertical()
            .id_salt("stt_settings_scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| match self.tab {
                SetTab::Transcription => self.transcription_tab(ui),
                SetTab::Captions => self.captions_tab(ui),
                SetTab::Model => self.model_tab(ui),
            });
        if self.s != before {
            self.s.clamp();
            self.run.apply(&self.s);
        }
    }

    fn refresh_models(&mut self, ui: &Ui) {
        let now = ui.input(|i| i.time);
        if now - self.files_at > 3.0 {
            self.files_at = now;
            self.user_files = user_speech_models(&models_dir());
        }
    }

    fn model_selector(&mut self, ui: &mut Ui) {
        self.refresh_models(ui);
        let dir = models_dir();
        egui::Grid::new("stt_engine_grid")
            .num_columns(2)
            .show(ui, |ui| {
                let l = ui.label("Engine").id;
                let name = |e| {
                    if e == EngineKind::Whisper {
                        "Whisper"
                    } else {
                        "Other program"
                    }
                };
                egui::ComboBox::from_id_salt("stt_engine")
                    .selected_text(name(self.s.engine))
                    .show_ui(ui, |ui| {
                        for e in [EngineKind::Whisper, EngineKind::Custom] {
                            ui.selectable_value(&mut self.s.engine, e, name(e));
                        }
                    })
                    .response
                    .labelled_by(l);
                ui.end_row();
                if self.s.engine == EngineKind::Whisper {
                    let l = ui.label("Model").id;
                    let cur = if model_present(&dir, &self.s.model) {
                        self.s.model.trim_start_matches("file:").to_owned()
                    } else {
                        "none".to_owned()
                    };
                    egui::ComboBox::from_id_salt("stt_model")
                        .selected_text(cur)
                        .show_ui(ui, |ui| {
                            for m in SPEECH_MODELS.iter().filter(|m| m.installed(&dir)) {
                                ui.selectable_value(&mut self.s.model, m.id.to_owned(), m.id);
                            }
                            for f in &self.user_files {
                                ui.selectable_value(&mut self.s.model, format!("file:{f}"), f);
                            }
                        })
                        .response
                        .labelled_by(l);
                    ui.end_row();
                }
            });
        if !SttRun::engine_present(&self.s) {
            ui.weak(match self.s.engine {
                EngineKind::Whisper => "No installed model selected. See Speech model settings.",
                EngineKind::Custom => "No speech program is set. See Speech model settings.",
            });
        }
    }

    fn transcription_tab(&mut self, ui: &mut Ui) {
        section(ui, "Speech engine and model");
        self.model_selector(ui);
        ui.checkbox(&mut self.s.enabled, "Transcribe speech")
            .on_hover_text("Enable speech recognition for the selected sources.");

        section(ui, "Source");
        ui.add_enabled_ui(self.s.enabled, |ui| {
            ui.checkbox(&mut self.s.airband, "Airband channels");
            ui.checkbox(&mut self.s.marine, "Marine VHF");
            ui.checkbox(
                &mut self.s.other,
                "Audio (transcribe what I am listening to)",
            )
            .on_hover_text(TIP_AUDIO);
        });

        section(ui, "Table headings");
        egui::Grid::new("stt_columns").num_columns(2).show(ui, |ui| {
            for (i, name) in COLUMN_NAMES.iter().enumerate() {
                let mut shown = self.s.columns & (1 << i) != 0;
                let r = ui.checkbox(&mut shown, *name);
                if i == 6 {
                    r.on_hover_text("Average word confidence reported by the speech recognizer; not a guarantee of accuracy.");
                }
                self.s.columns = (self.s.columns & !(1 << i)) | (u32::from(shown) << i);
                if i % 2 == 1 {
                    ui.end_row();
                }
            }
        });

        section(ui, "Translation");
        ui.horizontal(|ui| {
            let l = ui.label("Language").id;
            let name = LANGS
                .iter()
                .find(|l| l.0 == self.s.lang)
                .map_or(self.s.lang.as_str(), |l| l.1)
                .to_owned();
            egui::ComboBox::from_id_salt("stt_lang")
                .selected_text(name)
                .show_ui(ui, |ui| {
                    for (code, name) in LANGS {
                        ui.selectable_value(&mut self.s.lang, code.to_owned(), name);
                    }
                })
                .response
                .labelled_by(l);
        });
        let can = SttRun::translation_supported(&self.s);
        // the preference stays when the model cannot translate
        let mut checked = can && self.s.translate;
        let r = ui.add_enabled(
            can,
            egui::Checkbox::new(&mut checked, "Translate to English"),
        );
        if r.changed() {
            self.s.translate = checked;
        }
        r.on_hover_text("Translate foreign-language speech into English offline. Auto-detect is supported with a multilingual model.")
            .on_disabled_hover_text("Translation requires a multilingual model and a language other than English. The preference is remembered.");
        if !can && self.s.lang != "en" {
            ui.weak("Select a multilingual model to enable translation.");
        }

        section(ui, "Processing and storage");
        ui.add(egui::Slider::new(&mut self.s.threads, 1..=8).text("CPU threads"))
            .on_hover_text("Processor threads used by the speech recognizer for a transmission.");
        ui.add(egui::Slider::new(&mut self.s.days, 1..=90).text("Keep transcripts (days)"));
    }

    fn captions_tab(&mut self, ui: &mut Ui) {
        section(ui, "Caption generation");
        ui.checkbox(&mut self.s.cap, "Make captions");
        let on = self.s.cap;
        ui.add_enabled_ui(on, |ui| {
            ui.checkbox(&mut self.s.cap_save, "Save .srt and .vtt next to audio recordings");
            ui.weak(CAPTION_NOTE);

            section(ui, "Sources");
            egui::Grid::new("stt_cap_sources").num_columns(2).show(ui, |ui| {
                for (i, c) in CAPTION_STANDARDS.iter().enumerate() {
                    let mut t = self.s.cap_ticked(c);
                    if ui.checkbox(&mut t, c.name).changed() {
                        self.s.set_cap_ticked(c, t);
                    }
                    if i % 2 == 1 {
                        ui.end_row();
                    }
                }
            });

            section(ui, "TV subtitles");
            egui::ComboBox::from_id_salt("stt_cap_tv").selected_text(self.s.cap_source.name()).show_ui(ui, |ui| {
                for c in CaptionSource::ALL {
                    ui.selectable_value(&mut self.s.cap_source, c, c.name());
                }
            }).response.widget_info(|| egui::WidgetInfo::labeled(egui::Role::ComboBox, true, "TV subtitles"));

            section(ui, "Caption appearance");
            ui.horizontal(|ui| {
                let l = ui.label("Caption text").id;
                egui::ComboBox::from_id_salt("stt_cap_text").selected_text(self.s.cap_text.name()).show_ui(ui, |ui| {
                    for c in CaptionText::ALL {
                        ui.selectable_value(&mut self.s.cap_text, c, c.name());
                    }
                }).response.labelled_by(l);
            });
            if self.s.cap_text != CaptionText::AsSpoken && !(self.s.translate && SttRun::translation_supported(&self.s)) {
                ui.colored_label(ui.visuals().warn_fg_color, "Enable Translate to English under Transcription and select a multilingual model to get translated captions.");
            }
            let st = &mut self.s.cap_style;
            ui.add(egui::Slider::new(&mut st.size_pct, 60..=250).text("Caption size, percent"));
            ui.add(egui::Slider::new(&mut st.bg_alpha, 0..=100).text("Background, percent"));
            ui.add(egui::Slider::new(&mut st.lines, 1..=4).text("Lines"));
            ui.checkbox(&mut st.top, "At the top of the picture");
        });

        section(ui, "Processing");
        let st = self.run.hub.cap.stats();
        ui.weak(format!(
            "Captions: {} pieces, {} music skipped, {} skipped (too slow), speed {:.2} x real time",
            st.segments, st.music_skipped, st.dropped, st.avg_rtf
        ));
        if st.avg_rtf > 1.0 {
            ui.colored_label(ui.visuals().warn_fg_color, SLOW_NOTE);
        }
    }

    fn model_tab(&mut self, ui: &mut Ui) {
        self.refresh_models(ui);
        ui.horizontal(|ui| {
            for (e, n) in [
                (EngineKind::Whisper, "Whisper"),
                (EngineKind::Custom, "Other program"),
            ] {
                ui.selectable_value(&mut self.model_page, e, n);
            }
        });
        let st = self.run.hub.tr.stats();
        if self.model_page == EngineKind::Custom {
            section(ui, "Speech program");
            ui.weak("Any speech program that reads a 16 kHz WAV file and prints the text. In the arguments, {wav} is the file, {lang} the language, {threads} the thread count, {prompt} the prompt and {task} \"transcribe\" or \"translate\".");
            egui::Grid::new("stt_custom").num_columns(2).show(ui, |ui| {
                ui.label("Program");
                ui.text_edit_singleline(&mut self.s.custom_program);
                ui.end_row();
                ui.label("Arguments");
                ui.text_edit_singleline(&mut self.s.custom_args);
                ui.end_row();
            });
            section(ui, "Processing");
            ui.weak(processing(&st));
            return;
        }
        let dir = models_dir();
        section(ui, "Speech program");
        ui.horizontal(|ui| {
            ui.label("Program");
            ui.text_edit_singleline(&mut self.s.whisper_program)
                .on_hover_text(TIP_PROGRAM);
            if ui.button("Select...").clicked()
                && let Some(p) = rfd::FileDialog::new().pick_file()
            {
                self.s.whisper_program = p.to_string_lossy().into_owned();
            }
        });
        if program_found(&self.s.whisper_program) {
            ui.colored_label(egui::Color32::LIGHT_GREEN, "The program was found.");
        } else {
            ui.colored_label(
                ui.visuals().warn_fg_color,
                "The program was not found. Install whisper.cpp (whisper-cli) or select its file.",
            );
        }

        ui.add_space(6.0);
        ui.horizontal(|ui| {
            ui.strong("Models");
            if ui
                .small_button("Open folder")
                .on_hover_text(format!(
                    "{}\nPut a whisper.cpp model file (ggml-*.bin) here to use it.",
                    dir.display()
                ))
                .clicked()
                && let Err(e) = crate::widgets::codecs::open_folder(&dir)
            {
                self.note = e;
            }
        });
        ui.separator();
        if self.s.enabled && !model_present(&dir, &self.s.model) {
            ui.colored_label(
                ui.visuals().warn_fg_color,
                "No speech model installed or selected.",
            );
        } else if self.s.enabled && self.run.hub.tr.has_engine() {
            ui.colored_label(egui::Color32::LIGHT_GREEN, "Speech model selected.");
        }
        match self.run.dl.state() {
            s @ (DownloadState::Downloading | DownloadState::Verifying) => {
                let (done, total) = (
                    self.run.dl.done_bytes() as f32,
                    self.run.dl.total_bytes().max(1) as f32,
                );
                let what = if s == DownloadState::Verifying {
                    "checking".to_owned()
                } else {
                    self.run.dl.model_id()
                };
                ui.add(egui::ProgressBar::new(done / total).text(format!(
                    "{what} {:.0} / {:.0} MB",
                    done / 1_048_576.0,
                    total / 1_048_576.0
                )));
                if ui.small_button("Cancel").clicked() {
                    self.run.dl.cancel();
                }
                ui.ctx()
                    .request_repaint_after(std::time::Duration::from_millis(300));
            }
            DownloadState::Failed => {
                ui.colored_label(egui::Color32::LIGHT_RED, self.run.dl.error());
            }
            _ => {}
        }
        for (title, ids) in [
            ("English-only models", ["tiny.en", "base.en", "small.en"]),
            ("Multilingual models", ["tiny", "base", "small"]),
        ] {
            ui.weak(title);
            for m in ids.iter().filter_map(|id| find_speech_model(id)) {
                ui.horizontal(|ui| {
                    ui.label(format!("{} ({} MB)", m.id, m.mib));
                    if m.installed(&dir) {
                        ui.weak("Installed");
                    } else if ui
                        .add_enabled(!self.run.dl.busy(), egui::Button::new("Download").small())
                        .clicked()
                    {
                        self.ask_model = Some(m);
                    }
                });
            }
            ui.add_space(4.0);
        }
        if !self.user_files.is_empty() {
            ui.weak("Other installed models");
            for f in &self.user_files {
                ui.label(format!("{f} (Installed)"));
            }
        }

        section(ui, "Engine information");
        ui.label("Backend: Whisper (the whisper.cpp program, one run for each transmission)");
        ui.label(format!(
            "Model status: {}",
            if self.run.hub.tr.has_engine() {
                "Ready"
            } else {
                "Not loaded"
            }
        ));
        section(ui, "Processing");
        ui.weak(processing(&st));
        if !st.error.is_empty() {
            ui.colored_label(egui::Color32::LIGHT_RED, &st.error);
        }
    }
}
