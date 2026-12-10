// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Transcripts window (port of the C++ `tx::windowPanel`): the status
//! line, the settings pane, the search, the frequency filter, the exports
//! and the table. The Captions window is in this file too.

use super::stt_hub::*;
use super::stt_settings::{COLUMN_NAMES, SetTab};
use super::*;
use onair_voice::models::SpeechModel;
use onair_voice::transcript::{
    all_fields, transcripts_csv, transcripts_json, transcripts_srt, transcripts_txt, words_match,
};
use onair_voice::{TranscriptEntry, TranscriptFilter};

const PRIVACY: &str = "Privacy: what is said on public aviation radio is public, but the speech engine runs here on your computer and the text is kept in your data folder. Do not use it on private conversations. It is on for what you are listening to (FM, AM, marine, amateur, CB, digital voice ...) once a speech model is installed; untick the boxes in Transcription settings to stop it. A visible line shows what it is doing.";
const DOWNLOAD_NOTE: &str = "RustyAirSDR asks the model repository (huggingface.co) for this one file and sends nothing else. The file is checked against a fixed SHA-256 checksum and thrown away if it does not match. The model is MIT licensed.";
pub(super) const CAPTIONS_PANEL: &str = "audio_captions";

/// Where the search looks.
#[derive(PartialEq, Clone, Copy, Default)]
enum Scope {
    #[default]
    All,
    Channel,
    Text,
    Aircraft,
}

impl Scope {
    const ALL: [(Scope, &'static str); 4] = [
        (Scope::All, "All"),
        (Scope::Channel, "Channel"),
        (Scope::Text, "Text"),
        (Scope::Aircraft, "Aircraft"),
    ];

    fn hay(self, e: &TranscriptEntry) -> String {
        match self {
            Scope::All => all_fields(e),
            Scope::Channel => e.channel.clone(),
            Scope::Text => format!("{} {}", e.text, e.translation),
            Scope::Aircraft => format!("{} {} {}", e.callsign, e.reg, e.aircraft),
        }
    }
}

/// A table cell of a fixed width with its text at the left.
fn left_cell(ui: &mut Ui, w: f32, h: f32, label: egui::Label) -> egui::Response {
    ui.allocate_ui_with_layout(
        egui::vec2(w, h),
        egui::Layout::left_to_right(egui::Align::Center),
        |ui| {
            ui.set_min_width(w);
            ui.add(label)
        },
    )
    .inner
}

pub(super) struct TranscriptsPanel {
    pub(super) s: SttSaved,
    pub(super) run: SttRun,
    pub(super) tab: SetTab,
    pub(super) model_page: EngineKind,
    pub(super) user_files: Vec<String>,
    pub(super) files_at: f64,
    pub(super) ask_model: Option<&'static SpeechModel>,
    pub(super) note: String,
    query: String,
    scope: Scope,
    /// The frequency filter, Hz (None: all).
    freq: Option<f64>,
    freqs: Vec<f64>,
    rows: Vec<TranscriptEntry>,
    /// (store version, query, scope, frequency) that `rows` was made for.
    rows_key: Option<(u64, String, u8, i64)>,
    total: usize,
    ask_delete: bool,
    attached: bool,
    cap_opened: bool,
}

impl TranscriptsPanel {
    pub(super) fn new(hub: Arc<SttHub>) -> TranscriptsPanel {
        TranscriptsPanel {
            s: SttSaved::default(),
            run: SttRun::new(hub),
            tab: SetTab::default(),
            model_page: EngineKind::Whisper,
            user_files: Vec::new(),
            files_at: -100.0,
            ask_model: None,
            note: String::new(),
            query: String::new(),
            scope: Scope::All,
            freq: None,
            freqs: Vec::new(),
            rows: Vec::new(),
            rows_key: None,
            total: 0,
            ask_delete: false,
            attached: false,
            cap_opened: false,
        }
    }

    #[cfg(test)]
    pub(super) fn query_set(&mut self, q: &str) {
        self.query = q.into();
    }

    fn refresh_rows(&mut self) {
        let store = &self.run.hub.store;
        let key = (
            store.version(),
            self.query.clone(),
            self.scope as u8,
            self.freq.map_or(0, |f| f as i64),
        );
        if self.rows_key.as_ref() == Some(&key) {
            return;
        }
        self.rows_key = Some(key);
        let all = store.find(&TranscriptFilter::default(), 0);
        self.total = all.len();
        let mut fr: Vec<i64> = all
            .iter()
            .filter(|e| e.freq_hz > 0.0)
            .map(|e| (e.freq_hz / 1000.0).round() as i64)
            .collect();
        fr.sort_unstable();
        fr.dedup();
        self.freqs = fr.into_iter().map(|k| k as f64 * 1000.0).collect();
        if self
            .freq
            .is_some_and(|f| !self.freqs.iter().any(|x| (x - f).abs() < 1500.0))
        {
            self.freq = None;
        }
        let f = TranscriptFilter {
            freq_hz: self.freq.unwrap_or(0.0),
            ..Default::default()
        };
        let (q, scope) = (self.query.clone(), self.scope);
        self.rows = all
            .into_iter()
            .filter(|e| TranscriptStore::matches(e, &f) && words_match(&scope.hay(e), &q))
            .collect();
    }

    fn export(&mut self, ext: &str) {
        let Some(path) = rfd::FileDialog::new()
            .set_file_name(format!("rustyairsdr_transcripts.{ext}"))
            .save_file()
        else {
            return;
        };
        let data = match ext {
            "txt" => transcripts_txt(&self.rows),
            "srt" => transcripts_srt(&self.rows),
            "json" => transcripts_json(&self.rows),
            // the mark makes spreadsheet programs read the file as UTF-8
            _ => format!("\u{FEFF}{}", transcripts_csv(&self.rows)),
        };
        self.note = match std::fs::write(&path, data) {
            Ok(()) => format!("Saved {}", path.display()),
            Err(e) => format!("Cannot write {}: {e}", path.display()),
        };
    }

    fn toolbar(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            ui.add(
                egui::TextEdit::singleline(&mut self.query)
                    .hint_text("Search the text ...")
                    .desired_width(180.0),
            );
            let name = Scope::ALL
                .iter()
                .find(|s| s.0 == self.scope)
                .map_or("All", |s| s.1);
            egui::ComboBox::from_id_salt("stt_scope")
                .selected_text(name)
                .width(80.0)
                .show_ui(ui, |ui| {
                    for (s, n) in Scope::ALL {
                        ui.selectable_value(&mut self.scope, s, n);
                    }
                })
                .response
                .widget_info(|| egui::WidgetInfo::labeled(egui::Role::ComboBox, true, "Search in"));
            let cur = self.freq.map_or("All frequencies".to_owned(), |f| {
                format!("{:.3} MHz", f / 1e6)
            });
            egui::ComboBox::from_id_salt("stt_freq")
                .selected_text(cur)
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut self.freq, None, "All frequencies");
                    for f in &self.freqs {
                        ui.selectable_value(
                            &mut self.freq,
                            Some(*f),
                            format!("{:.3} MHz", f / 1e6),
                        );
                    }
                })
                .response
                .widget_info(|| egui::WidgetInfo::labeled(egui::Role::ComboBox, true, "Frequency"));
        });
        ui.horizontal_wrapped(|ui| {
            ui.weak(format!("{} of {}", self.rows.len(), self.total));
            if ui.small_button("Copy all shown").clicked() {
                ui.ctx().copy_text(transcripts_txt(&self.rows));
            }
            for ext in ["txt", "srt", "json", "csv"] {
                if ui.small_button(format!("Export {ext}")).clicked() {
                    self.export(ext);
                }
            }
            if ui.small_button("Delete all ...").clicked() {
                self.ask_delete = true;
            }
        });
        if !self.note.is_empty() {
            ui.weak(&self.note);
        }
    }

    fn cell(e: &TranscriptEntry, col: usize) -> String {
        match col {
            0 => {
                let u = Utc::from_unix(e.wall);
                format!(
                    "{:02}-{:02} {:02}:{:02}:{:02}",
                    u.month, u.day, u.hour, u.minute, u.second
                )
            }
            1 => chrono::DateTime::from_timestamp(e.wall, 0)
                .map(|t| {
                    t.with_timezone(&chrono::Local)
                        .format("%m-%d %H:%M:%S")
                        .to_string()
                })
                .unwrap_or_default(),
            2 => e.channel.clone(),
            3 if e.freq_hz > 0.0 => format!("{:.3} MHz", e.freq_hz / 1e6),
            4 if !e.translation.is_empty() => {
                format!(
                    "{}  [{} > EN] {}",
                    e.text,
                    if e.lang.is_empty() { "?" } else { &e.lang },
                    e.translation
                )
            }
            4 => e.text.clone(),
            5 if !e.callsign.is_empty() => e.callsign.clone(),
            5 if !e.reg.is_empty() => e.reg.clone(),
            6 if !e.confidence_available => "N/A".into(),
            6 => format!("{:.0}%", e.confidence * 100.0),
            _ => "-".into(),
        }
    }

    /// The table: only the rows on the screen are drawn.
    fn table(&self, ui: &mut Ui) {
        const WIDTH: [f32; 7] = [104.0, 104.0, 120.0, 88.0, 0.0, 76.0, 44.0];
        let cols: Vec<usize> = (0..7).filter(|i| self.s.columns & (1 << i) != 0).collect();
        if cols.is_empty() {
            return;
        }
        let row_h = ui.text_style_height(&egui::TextStyle::Body) + 2.0;
        let fixed: f32 = cols
            .iter()
            .map(|c| WIDTH[*c] + ui.spacing().item_spacing.x)
            .sum();
        let text_w = (ui.available_width() - fixed - 16.0).max(120.0);
        let width = |c: usize| if c == 4 { text_w } else { WIDTH[c] };
        ui.horizontal(|ui| {
            for c in &cols {
                left_cell(
                    ui,
                    width(*c),
                    row_h,
                    egui::Label::new(egui::RichText::new(COLUMN_NAMES[*c]).strong()).truncate(),
                );
            }
        });
        ui.separator();
        let shown = self.rows.len().min(600);
        egui::ScrollArea::vertical()
            .id_salt("stt_rows")
            .auto_shrink([false, false])
            .show_rows(ui, row_h, shown, |ui, range| {
                for e in &self.rows[range] {
                    ui.horizontal(|ui| {
                        for c in &cols {
                            let label = egui::Label::new(Self::cell(e, *c)).truncate();
                            let r =
                                left_cell(ui, width(*c), row_h, label.sense(egui::Sense::click()));
                            match c {
                                2 if !e.speaker.is_empty() => {
                                    r.on_hover_text(format!(
                                        "Speaker (a guess from the wording): {}",
                                        e.speaker
                                    ));
                                }
                                4 => {
                                    let line = if e.translation.is_empty() {
                                        e.text.clone()
                                    } else {
                                        format!("{}\n[EN] {}", e.text, e.translation)
                                    };
                                    if r.clicked() {
                                        let ch = if e.channel.is_empty() {
                                            String::new()
                                        } else {
                                            format!("{}: ", e.channel)
                                        };
                                        ui.ctx().copy_text(format!("{ch}{line}"));
                                    }
                                    r.on_hover_text(format!("{line}\n\nClick to copy this line"));
                                }
                                5 if !e.aircraft.is_empty() => {
                                    r.on_hover_text(format!(
                                        "Aircraft on the screen: {}",
                                        e.aircraft
                                    ));
                                }
                                _ => {}
                            }
                        }
                    });
                }
            });
    }

    fn modals(&mut self, ui: &mut Ui) {
        if let Some(m) = self.ask_model {
            egui::Modal::new(egui::Id::unique("stt_dl_ask")).show(ui.ctx(), |ui| {
                ui.set_max_width(460.0);
                ui.label(format!(
                    "Download the speech model {} ({} MB)?",
                    m.id, m.mib
                ));
                ui.weak(m.url());
                ui.label(DOWNLOAD_NOTE);
                ui.horizontal(|ui| {
                    if ui.button("Download").clicked() {
                        self.run.dl.start(m, &models_dir());
                        self.ask_model = None;
                    }
                    if ui.button("Cancel").clicked() {
                        self.ask_model = None;
                    }
                });
            });
        }
        if self.ask_delete {
            egui::Modal::new(egui::Id::unique("stt_delete_ask")).show(ui.ctx(), |ui| {
                ui.label("Delete all saved transcripts? This cannot be undone.");
                ui.horizontal(|ui| {
                    if ui.button("Delete all").clicked() {
                        self.run.hub.store.clear();
                        self.ask_delete = false;
                    }
                    if ui.button("Cancel").clicked() {
                        self.ask_delete = false;
                    }
                });
            });
        }
        if !self.s.privacy_accepted {
            egui::Modal::new(egui::Id::unique("stt_privacy")).show(ui.ctx(), |ui| {
                ui.set_max_width(470.0);
                ui.colored_label(ui.visuals().warn_fg_color, "Before using transcripts");
                ui.label(PRIVACY);
                if ui.button("I understand and accept").clicked() {
                    self.s.privacy_accepted = true;
                }
            });
        }
    }
}

impl Panel for TranscriptsPanel {
    fn id(&self) -> &'static str {
        "audio_transcripts"
    }
    fn title(&self) -> &str {
        "Transcripts"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Radio
    }
    fn attach(&mut self, engine: &mut EngineHost<'_>) {
        engine.add_tap(self.run.hub.tr.tap());
        engine.add_tap(self.run.hub.cap.tap());
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        if !self.attached {
            self.attached = true;
            self.run.hub.store.set_limits(20000, self.s.days);
            let p = home()
                .join("RustyAirSDR")
                .join("transcripts")
                .join("transcripts.jsonl");
            if let Err(e) = self.run.hub.store.attach_file(&p) {
                self.note = e;
            }
        }
        self.run.tick(&mut self.s, cx);
        // the Captions window opens by itself with the first caption
        match self.run.hub.captions_now() {
            Some(_) if !self.cap_opened && !self.run.hub.track.is_empty() => {
                self.cap_opened = true;
                cx.open_panel(CAPTIONS_PANEL);
            }
            None => self.cap_opened = false,
            _ => {}
        }
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        // a useful first size, but not larger than a small screen
        let screen = ui.ctx().content_rect().size();
        ui.set_min_size(egui::vec2(
            (screen.x - 60.0).clamp(300.0, if self.s.show_settings { 900.0 } else { 600.0 }),
            (screen.y - 220.0).clamp(240.0, 460.0),
        ));
        ui.horizontal(|ui| {
            if ui
                .small_button(if self.s.show_settings {
                    "Hide settings"
                } else {
                    "Show settings"
                })
                .clicked()
            {
                self.s.show_settings = !self.s.show_settings;
            }
            let (level, text) = self.run.hub.status();
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let color = match level {
                    2 => ui.visuals().warn_fg_color,
                    1 => egui::Color32::LIGHT_GREEN,
                    _ => ui.visuals().weak_text_color(),
                };
                ui.add(egui::Label::new(egui::RichText::new(text).color(color)).truncate());
            });
        });
        ui.separator();
        if self.s.show_settings {
            egui::Panel::left("stt_settings_pane")
                .resizable(true)
                .default_size(330.0)
                .min_size(190.0)
                .show(ui, |ui| self.settings_ui(ui));
        }
        self.refresh_rows();
        egui::CentralPanel::default().show(ui, |ui| {
            self.toolbar(ui);
            self.table(ui);
        });
        self.modals(ui);
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str::<SttSaved>(saved) {
            self.s = s;
            self.s.clamp();
        }
    }
}

/// The Captions window: the cues of the sound that plays now.
pub(super) struct CaptionsPanel {
    hub: Arc<SttHub>,
    msg: String,
}

impl CaptionsPanel {
    pub(super) fn new(hub: Arc<SttHub>) -> CaptionsPanel {
        CaptionsPanel {
            hub,
            msg: String::new(),
        }
    }
}

impl Panel for CaptionsPanel {
    fn id(&self) -> &'static str {
        CAPTIONS_PANEL
    }
    fn title(&self) -> &str {
        "Captions"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Radio
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let Some((standard, text, style)) = self.hub.captions_now() else {
            let (_, status) = self.hub.status();
            ui.weak(format!("No captions for this mode now. {status}"));
            if ui.small_button("Transcripts ...").clicked() {
                cx.open_panel("audio_transcripts");
            }
            return;
        };
        let cues = self.hub.track.visible(style.lines as usize);
        let size = ui.text_style_height(&egui::TextStyle::Body) * style.size_pct as f32 / 100.0;
        let bg = egui::Color32::from_black_alpha((255 * style.bg_alpha / 100) as u8);
        egui::Frame::new()
            .fill(bg)
            .inner_margin(8.0)
            .corner_radius(6.0)
            .show(ui, |ui| {
                ui.set_min_width(ui.available_width());
                if cues.is_empty() {
                    ui.weak(format!("{}: {}", standard.name, self.hub.status().1));
                }
                for c in &cues {
                    ui.label(
                        egui::RichText::new(text.line(c))
                            .size(size)
                            .color(egui::Color32::WHITE),
                    );
                }
            });
        ui.separator();
        ui.horizontal_wrapped(|ui| {
            for (vtt, name) in [(false, "Save SRT"), (true, "Save VTT")] {
                if ui.small_button(name).clicked() {
                    self.msg = match self.hub.export_captions(vtt) {
                        Ok(p) => format!("captions saved to {}", p.display()),
                        Err(e) => e,
                    };
                }
            }
            let st = self.hub.cap.stats();
            if st.avg_rtf > 1.0 {
                ui.weak(format!(
                    "behind real time ({:.1} x): the oldest speech is skipped",
                    st.avg_rtf
                ));
            } else {
                ui.weak(format!("speed {:.2} x real time", st.avg_rtf));
            }
            if st.music_skipped > 0 {
                ui.weak(format!("music skipped {}", st.music_skipped));
            }
        });
        if !self.msg.is_empty() {
            ui.weak(&self.msg);
        }
        // the cues leave the screen by the audio clock
        ui.ctx()
            .request_repaint_after(std::time::Duration::from_millis(500));
    }
}
