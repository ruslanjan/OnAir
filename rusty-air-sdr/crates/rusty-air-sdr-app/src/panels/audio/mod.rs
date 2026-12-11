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

fn home() -> PathBuf {
    std::env::var_os("HOME")
        .or_else(|| std::env::var_os("USERPROFILE"))
        .map(PathBuf::from)
        .unwrap_or_default()
}

fn default_dir(sub: &str) -> String {
    home()
        .join("RustyAirSDR")
        .join(sub)
        .to_string_lossy()
        .into_owned()
}

fn folder_row(ui: &mut Ui, label: &str, dir: &mut String) {
    ui.horizontal(|ui| {
        ui.label(label);
        ui.text_edit_singleline(dir);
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
