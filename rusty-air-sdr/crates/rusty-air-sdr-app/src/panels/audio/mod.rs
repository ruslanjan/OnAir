// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The panels of the platform package `audio` (rusty-air-sdr-audio, rusty-air-sdr-voice); see
//! `docs/PLATFORM_PLAN.md`. Only that package edits this file.
//! Menu: `PanelGroup::Radio`.

use super::{EngineHost, Panel, PanelCtx, PanelGroup, Slot};
use egui::Ui;
use rusty_air_sdr_audio::timefmt::Utc;
use rusty_air_sdr_audio::{
    AudioFormat, AudioProfile, AudioRecOptions, AudioRecorder, CleanupSettings, IqRecOptions, IqRecorder,
    IqTapPoint, Listener, OutputDevice, TimeMachine, audio_file_name, iq_file_name, mp3_available,
    output_devices,
};
use rusty_air_sdr_engine::Command;
use rusty_air_sdr_source::IqFormat;
use rusty_air_sdr_voice::clips::{Clip, ClipHistory, ClipPolicy, ClipRing, now_unix};
use rusty_air_sdr_voice::codec::{CODEC_NOTICE, CODECS, CodecRegistry};
use rusty_air_sdr_voice::keys::{KeyStore, VoiceKey};
use rusty_air_sdr_voice::{
    ExternalEngine, Monitor, MonitorLink, MonitorSettings, SpeechEngine, TranscribeConfig,
    Transcriber, TranscriptStore,
};
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};
use std::sync::Arc;

mod call_file;
mod call_rec;
#[cfg(test)]
mod call_rec_tests;
mod codec_keys;
mod iq_request;
mod output_rec;
mod rec_library;
mod rec_notes;
mod record_slot;
mod stt_hub;
mod stt_panel;
mod stt_settings;
#[cfg(test)]
mod stt_tests;
mod time_machine;
mod voice_panel;

use codec_keys::*;
use output_rec::*;
use rec_library::*;
use time_machine::*;
use voice_panel::*;

/// The panels of this package, in menu order.
pub fn panels() -> Vec<Box<dyn Panel>> {
    let stt = stt_hub::SttHub::new();
    let mut rec = RecorderPanel::default();
    rec.captions = Some(stt.clone());
    let library = LibraryPanel::new(rec.dir_out.clone());
    vec![
        Box::new(OutputPanel::default()),
        Box::new(rec),
        Box::new(library),
        Box::new(TimeMachinePanel::default()),
        Box::new(VoicePanel::default()),
        Box::new(stt_panel::TranscriptsPanel::new(stt.clone())),
        Box::new(stt_panel::CaptionsPanel::new(stt)),
        Box::new(CodecKeyPanel::default()),
    ]
}

/// The folder of the user's files of this package (recordings, clips,
/// models): `~/RustyAirSDR` on the desktop. Android gives an app no home
/// folder (HOME is unset or `/`, which is read-only), so there it is the
/// files folder of the app on the shared storage ([`crate::filedlg::files_dir`]),
/// which the user can open with a file manager.
fn user_dir() -> PathBuf {
    user_dir_from(
        crate::filedlg::files_dir(),
        std::env::var_os("HOME").or_else(|| std::env::var_os("USERPROFILE")),
    )
}

fn user_dir_from(files: Option<PathBuf>, home: Option<std::ffi::OsString>) -> PathBuf {
    if let Some(f) = files {
        return f;
    }
    home.map(PathBuf::from)
        .unwrap_or_default()
        .join("RustyAirSDR")
}

fn default_dir(sub: &str) -> String {
    user_dir().join(sub).to_string_lossy().into_owned()
}

/// Makes the folder `dir` for a recording. When that fails (a folder saved
/// by an older version on Android, a drive that is gone), the recording goes
/// to the default folder `sub` instead and `dir` is set to it; the text then
/// says so. Err: no folder can be made.
fn ready_dir(dir: &mut String, sub: &str) -> Result<Option<String>, String> {
    ready_dir_or(dir, default_dir(sub))
}

fn ready_dir_or(dir: &mut String, def: String) -> Result<Option<String>, String> {
    let Err(e) = std::fs::create_dir_all(&*dir) else {
        return Ok(None);
    };
    if def == *dir {
        return Err(format!("cannot create the folder {dir}: {e}"));
    }
    std::fs::create_dir_all(&def)
        .map_err(|e2| format!("cannot create the folder {dir}: {e}; nor {def}: {e2}"))?;
    let text = format!("The folder {dir} cannot be used ({e}), so the recording goes to {def}.");
    log::warn!("{text}");
    *dir = def;
    Ok(Some(text))
}

fn folder_row(ui: &mut Ui, label: &str, dir: &mut String) {
    ui.horizontal(|ui| {
        let name_lbl = ui.label(label);
        ui.text_edit_singleline(dir).labelled_by(name_lbl.id);
        if ui.button("Select...").clicked()
            && let Some(p) = crate::filedlg::FileDialog::new().set_directory(&*dir).pick_folder()
        {
            *dir = p.to_string_lossy().into_owned();
        }
    });
}

fn mb(b: u64) -> String {
    format!("{:.1} MB", b as f64 / 1e6)
}

fn cleanup_ui(ui: &mut Ui, s: &mut CleanupSettings) -> bool {
    let old = s.clone();
    ui.horizontal_wrapped(|ui| {
        ui.label("Profile:");
        for p in AudioProfile::ALL {
            if ui.button(p.name()).clicked() {
                *s = p.preset();
            }
        }
    });
    ui.checkbox(&mut s.master, "Clean-up on");
    ui.add_enabled_ui(s.master, |ui| {
        egui::Grid::new("audio_cleanup_grid")
            .num_columns(2)
            .show(ui, |ui| {
                ui.checkbox(&mut s.nr, "Noise reduction");
                ui.add(egui::Slider::new(&mut s.nr_strength, 0.0..=1.0).text("strength"));
                ui.end_row();
                ui.checkbox(&mut s.auto_notch, "Auto notch (tones)");
                ui.label("");
                ui.end_row();
                ui.checkbox(&mut s.notch, "Manual notch");
                ui.add(egui::Slider::new(&mut s.notch_hz, 20.0..=5000.0).text("Hz"));
                ui.end_row();
                ui.checkbox(&mut s.level, "Leveller");
                ui.add(egui::Slider::new(&mut s.level_target_db, -40.0..=-6.0).text("target dB"));
                ui.end_row();
                ui.checkbox(&mut s.gate, "Noise gate");
                ui.add(egui::Slider::new(&mut s.gate_offset_db, 3.0..=30.0).text("dB above floor"));
                ui.end_row();
                ui.checkbox(&mut s.voice, "Voice band");
                ui.add(egui::Slider::new(&mut s.voice_amount, 0.0..=1.0).text("amount"));
                ui.end_row();
                ui.checkbox(&mut s.deess, "De-esser");
                ui.add(egui::Slider::new(&mut s.deess_amount, 0.0..=1.0).text("amount"));
                ui.end_row();
                ui.checkbox(&mut s.sub_hp, "Remove sub-audible tones");
                ui.end_row();
            });
    });
    *s != old
}

#[cfg(test)]
mod folder_tests {
    use super::*;

    #[test]
    fn android_uses_the_files_folder_and_the_desktop_the_home_folder() {
        let f = PathBuf::from("/storage/emulated/0/Android/data/x/files");
        assert_eq!(user_dir_from(Some(f.clone()), Some("/".into())), f);
        assert_eq!(
            user_dir_from(None, Some("/home/a".into())),
            Path::new("/home/a/RustyAirSDR")
        );
    }

    #[test]
    fn a_folder_that_cannot_be_made_gives_way_to_the_default() {
        let t = std::env::temp_dir().join(format!("rasdr_ready_dir_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&t);
        std::fs::create_dir_all(&t).unwrap();
        let def = t.join("Recordings").to_string_lossy().into_owned();
        let mut ok = t.join("mine").to_string_lossy().into_owned();
        assert_eq!(ready_dir_or(&mut ok, def.clone()), Ok(None));
        assert!(Path::new(&ok).is_dir());
        // a folder under a file cannot be made (as `/` is read-only on Android)
        std::fs::write(t.join("file"), b"x").unwrap();
        let mut bad = t
            .join("file")
            .join("Recordings")
            .to_string_lossy()
            .into_owned();
        let moved = ready_dir_or(&mut bad, def.clone()).unwrap();
        assert!(moved.is_some_and(|m| m.contains(&def)));
        assert_eq!(bad, def);
        assert!(Path::new(&def).is_dir());
        // the default itself cannot be made: an error, the folder stays
        let mut bad = t.join("file").join("a").to_string_lossy().into_owned();
        let def2 = t.join("file").join("b").to_string_lossy().into_owned();
        assert!(ready_dir_or(&mut bad, def2).is_err());
        let _ = std::fs::remove_dir_all(&t);
    }
}
