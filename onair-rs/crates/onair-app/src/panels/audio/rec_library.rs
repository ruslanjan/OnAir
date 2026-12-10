// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Recording library: the files of the recordings folder with what
//! their names and headers say (length, rate, centre frequency, mode).
//! "Open" makes an IQ recording the source. As in the C++ app, the library
//! reads only names and headers, never the samples; it deletes nothing.

use super::*;
use onair_source::{FileOptions, probe};
use std::sync::Mutex;

pub(super) const LIBRARY_PANEL: &str = "rec_library";

/// Most files the list shows (the newest first).
const MAX_ROWS: usize = 500;

#[derive(Debug, Clone, PartialEq)]
pub(super) struct RecRow {
    pub name: String,
    pub path: PathBuf,
    pub modified: i64,
    /// False: an audio file (it cannot be a source).
    pub iq: bool,
    pub seconds: f64,
    pub rate: f64,
    pub center: f64,
    /// The mode id of the file name ("onair_<mode>_..."), or empty.
    pub mode: String,
}

/// The mode id that an OnAir file name holds.
pub(super) fn mode_of(name: &str) -> String {
    let rest = name
        .strip_prefix("onair_audio_")
        .or_else(|| name.strip_prefix("onair_"))
        .unwrap_or("");
    rest.split('_')
        .next()
        .filter(|m| !m.is_empty() && !m.contains('.'))
        .unwrap_or("")
        .to_owned()
}

fn row_of(path: &Path) -> Option<RecRow> {
    let name = path.file_name()?.to_str()?.to_owned();
    let lower = name.to_ascii_lowercase();
    let ext = lower.rsplit('.').next().unwrap_or("");
    let md = std::fs::metadata(path).ok()?;
    let modified = md
        .modified()
        .ok()
        .and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok())
        .map_or(0, |d| d.as_secs() as i64);
    let mut r = RecRow {
        mode: mode_of(&name),
        name,
        path: path.to_path_buf(),
        modified,
        iq: false,
        seconds: 0.0,
        rate: 0.0,
        center: 0.0,
    };
    let audio = lower.starts_with("onair_audio_");
    match ext {
        "mp3" => {
            r.seconds = md.len() as f64 * 8.0 / (f64::from(onair_audio::MP3_KBPS) * 1000.0);
        }
        "wav" if audio => {
            if let Ok(h) = onair_audio::wav::wav_info(path) {
                r.seconds = h.seconds();
                r.rate = f64::from(h.rate);
            }
        }
        "sigmf-data" => return None, // listed by its .sigmf-meta
        // the data file of a SigMF pair: listed by its .sigmf-meta
        _ if ext != "sigmf-meta" && path.with_extension("sigmf-meta").exists() => return None,
        _ if ext == "wav" || ext == "sigmf-meta" || IqFormat::from_extension(ext).is_some() => {
            let info = probe(path, &FileOptions::default()).ok()?;
            r.iq = true;
            r.rate = info.rate;
            r.center = info.center;
            if let Some(n) = info.total_samples().filter(|_| info.rate > 0.0) {
                r.seconds = n as f64 / info.rate;
            }
        }
        _ => return None,
    }
    Some(r)
}

/// The recordings of `dir`, the newest first.
pub(super) fn list_recordings(dir: &Path) -> Vec<RecRow> {
    let Ok(rd) = std::fs::read_dir(dir) else {
        return Vec::new();
    };
    let mut rows: Vec<RecRow> = rd.flatten().filter_map(|e| row_of(&e.path())).collect();
    rows.sort_by(|a, b| {
        b.modified
            .cmp(&a.modified)
            .then_with(|| a.name.cmp(&b.name))
    });
    rows.truncate(MAX_ROWS);
    rows
}

pub(super) fn length_text(sec: f64) -> String {
    if sec <= 0.0 {
        return String::new();
    }
    let s = sec.round() as u64;
    if s >= 3600 {
        format!("{}:{:02}:{:02}", s / 3600, s / 60 % 60, s % 60)
    } else {
        format!("{}:{:02}", s / 60, s % 60)
    }
}

pub(super) struct LibraryPanel {
    dir: Arc<Mutex<String>>,
    shown_dir: String,
    rows: Vec<RecRow>,
    search: String,
    loaded: bool,
    notes: std::collections::BTreeMap<String, String>,
    error: String,
}

impl LibraryPanel {
    pub(super) fn new(dir: Arc<Mutex<String>>) -> LibraryPanel {
        LibraryPanel {
            dir,
            shown_dir: String::new(),
            rows: Vec::new(),
            search: String::new(),
            loaded: false,
            notes: Default::default(),
            error: String::new(),
        }
    }

    fn reload(&mut self) {
        self.shown_dir = self.dir.lock().map(|d| d.clone()).unwrap_or_default();
        self.rows = list_recordings(Path::new(&self.shown_dir));
        self.notes = rec_notes::load(Path::new(&self.shown_dir));
        self.loaded = true;
    }
}

impl Panel for LibraryPanel {
    fn id(&self) -> &'static str {
        LIBRARY_PANEL
    }
    fn title(&self) -> &str {
        "Recording library"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Radio
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let dir_now = self.dir.lock().map(|d| d.clone()).unwrap_or_default();
        if !self.loaded || dir_now != self.shown_dir {
            self.reload();
        }
        ui.set_min_width(640.0);
        ui.horizontal(|ui| {
            if ui.button("Refresh").clicked() {
                self.reload();
            }
            ui.weak(&self.shown_dir);
        });
        let search = ui.add(
            egui::TextEdit::singleline(&mut self.search)
                .hint_text("Search the file names and the notes")
                .desired_width(300.0),
        );
        search.widget_info(|| {
            egui::WidgetInfo::labeled(
                egui::Role::TextInput,
                true,
                "Search the file names and the notes",
            )
        });
        if self.rows.is_empty() {
            ui.weak("No recordings in this folder yet. Use Record IQ or Record audio, or put a SigMF or WAV file here.");
            return;
        }
        let words: Vec<String> = self
            .search
            .to_lowercase()
            .split_whitespace()
            .map(str::to_owned)
            .collect();
        let mut open = None;
        let mut save = false;
        let mut tags: Vec<String> = self
            .notes
            .values()
            .flat_map(|n| rec_notes::tags(n))
            .map(str::to_owned)
            .collect();
        tags.sort();
        tags.dedup();
        if !tags.is_empty() {
            ui.horizontal_wrapped(|ui| {
                ui.weak("Tags:");
                for t in tags.iter().take(24) {
                    if ui.selectable_label(self.search == *t, t).clicked() {
                        self.search = if self.search == *t {
                            String::new()
                        } else {
                            t.clone()
                        };
                    }
                }
            });
        }
        if !self.error.is_empty() {
            ui.colored_label(ui.visuals().error_fg_color, &self.error);
        }
        egui::ScrollArea::both().max_height(380.0).show(ui, |ui| {
            egui::Grid::new("rec-library").striped(true).num_columns(8).show(ui, |ui| {
                for h in ["File", "Date (UTC)", "Length", "Rate", "Centre", "Recorded in", "Note and #tags", ""] {
                    ui.strong(h);
                }
                ui.end_row();
                for r in &self.rows {
                    let lower = format!("{} {}", r.name, self.notes.get(&r.name).map_or("", String::as_str)).to_lowercase();
                    if !words.iter().all(|w| lower.contains(w)) {
                        continue;
                    }
                    ui.label(&r.name).on_hover_text(r.path.to_string_lossy());
                    ui.label(if r.modified > 0 { Utc::from_unix(r.modified).text() } else { String::new() });
                    ui.label(length_text(r.seconds));
                    ui.label(match r.rate {
                        x if x <= 0.0 => String::new(),
                        x if r.iq => format!("{:.3} Msps", x / 1e6),
                        x => format!("{:.1} kHz", x / 1e3),
                    });
                    ui.label(if r.center > 0.0 { format!("{:.3} MHz", r.center / 1e6) } else { String::new() });
                    ui.label(&r.mode);
                    let note = self.notes.entry(r.name.clone()).or_default();
                    let e = ui.add(egui::TextEdit::singleline(note).desired_width(160.0).hint_text("note #tag"));
                    e.widget_info(|| egui::WidgetInfo::labeled(egui::Role::TextInput, true, format!("Note of {}", r.name)));
                    save |= e.lost_focus();
                    ui.horizontal(|ui| {
                        if r.iq {
                            if ui.small_button("Open").on_hover_text("Makes this recording the IQ file source (press Start to play it)").clicked() {
                                open = Some(r.path.clone());
                            }
                        } else {
                            ui.weak("audio");
                        }
                        if ui.small_button("Copy path").on_hover_text("Copies the path of the file").clicked() {
                            ui.ctx().copy_text(r.path.to_string_lossy().into_owned());
                        }
                    });
                    ui.end_row();
                }
            });
        });
        if save {
            self.error = rec_notes::save(Path::new(&self.shown_dir), &mut self.notes)
                .err()
                .unwrap_or_default();
        }
        if let Some(p) = open {
            cx.requests.open_file = Some(p.to_string_lossy().into_owned());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_library_lists_iq_and_audio_files() {
        let dir = std::env::temp_dir().join(format!("onair-lib-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        // 1 s of cu8 at 1 Msps; the rate and the centre come from the name
        std::fs::write(
            dir.join("onair_fm_98.000MHz_1Msps_20261017-101500.cu8"),
            vec![127u8; 2_000_000],
        )
        .unwrap();
        let mut w = onair_audio::WavWriter::create(
            dir.join("onair_audio_am_7.100MHz_20261017-101500.wav"),
            48_000,
            1,
        )
        .unwrap();
        w.write_f32(&vec![0.0; 96_000]).unwrap();
        w.finish().unwrap();
        std::fs::write(dir.join("notes.txt"), "x").unwrap();
        let rows = list_recordings(&dir);
        assert_eq!(rows.len(), 2);
        let iq = rows.iter().find(|r| r.iq).unwrap();
        assert_eq!((iq.mode.as_str(), iq.rate, iq.center), ("fm", 1e6, 98e6));
        assert!((iq.seconds - 1.0).abs() < 1e-6);
        let audio = rows.iter().find(|r| !r.iq).unwrap();
        assert_eq!((audio.mode.as_str(), audio.rate), ("am", 48_000.0));
        assert_eq!(length_text(audio.seconds), "0:02");
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn names_and_lengths() {
        assert_eq!(
            mode_of("onair_dvb_554.000MHz_10Msps_20261009-071530.cs8"),
            "dvb"
        );
        assert_eq!(mode_of("capture.cu8"), "");
        assert_eq!(length_text(3725.0), "1:02:05");
        assert_eq!(length_text(0.0), "");
    }
}
