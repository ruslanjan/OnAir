// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The audio clean-up pop-up of the volume bar (port of the C++
//! `audio_cleanup_ui.cpp`): Basic and Advanced, "Settings for" (automatic
//! from the mode, or a kind of sound), the switches of the chain, and the
//! meters of the engine. The pop-up edits the bank of the settings and puts
//! the engine commands in `out`; it never talks to the engine itself.

use egui::{RichText, Ui};
use onair_core::ModeId;
use onair_engine::{AudioProfile, CleanupBank, CleanupChoice, CleanupSettings, CleanupStats, Command};

/// The id of the pop-up (open it with `egui::Popup::open_id`).
pub fn popup_id() -> egui::Id {
    egui::Id::unique("audio-cleanup-popup")
}

/// The tooltip of the button by the volume bar.
pub const BUTTON_TIP: &str = "Audio cleanup: noise reduction, notch, leveller ...";

const NEURAL_TIP: &str = "Removes steady background noise from speech with a small neural network (RNNoise). For voice only: it treats music and data tones as noise, so leave it off for those. Adds about 20 ms of delay.";

/// The pop-up. `advanced`: the Advanced tab is open (kept in the
/// settings). `stats`: the meters of the engine (None: not running).
pub fn cleanup_popup(
    ui: &mut Ui,
    bank: &mut CleanupBank,
    advanced: &mut bool,
    mode: ModeId,
    stats: Option<&CleanupStats>,
    out: &mut Vec<Command>,
) {
    ui.set_min_width(if *advanced { 400.0 } else { 330.0 });
    ui.horizontal(|ui| {
        ui.label("Audio cleanup");
        ui.add_space(8.0);
        if ui.selectable_label(!*advanced, "Basic").clicked() {
            *advanced = false;
        }
        if ui.selectable_label(*advanced, "Advanced").clicked() {
            *advanced = true;
        }
    });
    ui.separator();
    let (cur, auto) = bank.profile_for(mode.0);
    ui.horizontal(|ui| {
        let l = ui.weak("Settings for");
        let label = if auto { format!("Automatic ({})", cur.name()) } else { cur.name().to_owned() };
        let mut pick = None;
        egui::ComboBox::from_id_salt("cleanup-settings-for")
            .selected_text(label)
            .width(230.0)
            .show_ui(ui, |ui| {
                if ui.selectable_label(auto, "Automatic").clicked() && !auto {
                    pick = Some(CleanupChoice::Automatic);
                }
                for p in AudioProfile::ALL {
                    if ui.selectable_label(!auto && p == cur, p.name()).clicked() && (auto || p != cur) {
                        pick = Some(CleanupChoice::Profile(p));
                    }
                }
            })
            .response
            .labelled_by(l.id);
        if let Some(c) = pick {
            bank.choose(mode.0, c);
            out.push(Command::SetCleanupChoice { mode, choice: c });
        }
    });
    let cur = bank.profile_for(mode.0).0;
    if cur == AudioProfile::Off {
        ui.weak("A data mode: its sound is left as it is. Pick another kind above to clean it up anyway.");
    }
    let before = bank.get(cur);
    let mut s = before.clone();
    let mut reset = false;
    ui.checkbox(&mut s.master, "On").on_hover_text("Clean the sound you hear. The decoders always get the untouched sound.");
    if *advanced {
        reset = advanced_part(ui, &mut s, stats);
    } else {
        basic_part(ui, &mut s, cur);
    }
    if reset {
        bank.reset(cur);
        out.push(Command::SetCleanup { profile: cur, settings: bank.get(cur) });
    } else if s != before {
        bank.set(cur, s);
        out.push(Command::SetCleanup { profile: cur, settings: bank.get(cur) });
    }
}

/// A percent slider of a 0..1 value.
fn percent(ui: &mut Ui, v: &mut f32, text: &str, width: f32) -> egui::Response {
    let mut p = *v * 100.0;
    ui.spacing_mut().slider_width = width;
    let label = format!("{text}{p:.0} %");
    let r = ui.add(egui::Slider::new(&mut p, 0.0..=100.0).show_value(false).text(label));
    if r.changed() {
        *v = p / 100.0;
    }
    r
}

fn basic_part(ui: &mut Ui, s: &mut CleanupSettings, cur: AudioProfile) {
    let master = s.master;
    ui.add_enabled_ui(master, |ui| {
        ui.horizontal(|ui| {
            ui.weak("Strength");
            percent(ui, &mut s.nr_strength, "", 150.0);
        });
        let mut on = Vec::new();
        for (f, t) in [
            (s.nr, "noise reduction"),
            (s.auto_notch, "auto notch"),
            (s.level, "leveller"),
            (s.gate, "silence gate"),
            (s.voice, "voice emphasis"),
            (s.neural, "voice noise remover"),
        ] {
            if f {
                on.push(t);
            }
        }
        ui.weak(if on.is_empty() { "Nothing is on for this kind of mode. See Advanced.".to_owned() } else { on.join(", ") });
        // one click for speech: the neural noise remover (not for music and data)
        if matches!(cur, AudioProfile::Nfm | AudioProfile::Am | AudioProfile::Ssb | AudioProfile::DigitalVoice | AudioProfile::Generic) {
            ui.checkbox(&mut s.neural, "Voice noise remover (neural)").on_hover_text(NEURAL_TIP);
        }
    });
}

/// The Advanced tab. True when "Reset to the preset" was clicked.
fn advanced_part(ui: &mut Ui, s: &mut CleanupSettings, stats: Option<&CleanupStats>) -> bool {
    let live = stats.filter(|st| st.active && s.master);
    ui.add_enabled_ui(s.master, |ui| {
        ui.horizontal(|ui| {
            ui.checkbox(&mut s.nr, "Noise reduction").on_hover_text(
                "Takes down the steady hiss and rumble between and under the speech. More strength cleans more and costs some naturalness.",
            );
            if s.nr {
                percent(ui, &mut s.nr_strength, "", 140.0);
                if let Some(st) = live.filter(|st| st.nr_gain_db < -0.5) {
                    ui.weak(format!("{:.0} dB", st.nr_gain_db));
                }
            }
        });
        ui.horizontal(|ui| {
            ui.checkbox(&mut s.neural, "Voice noise remover (neural)").on_hover_text(NEURAL_TIP);
            if s.neural {
                percent(ui, &mut s.neural_strength, "", 140.0);
                if let Some(st) = live {
                    if st.neural_ok {
                        ui.weak(format!("voice {:.0} %", st.voice_prob * 100.0));
                    } else {
                        ui.colored_label(ui.visuals().warn_fg_color, "not at this sound rate");
                    }
                }
            }
        });
        ui.horizontal(|ui| {
            ui.checkbox(&mut s.auto_notch, "Auto notch").on_hover_text(
                "Finds a steady whistle, carrier or heterodyne in the sound and cuts it out narrowly, following it as it drifts. Lets go again when it stops.",
            );
            if s.auto_notch
                && let Some(hz) = live.and_then(|st| st.notch_hz.iter().copied().find(|h| *h > 0.0))
            {
                ui.weak(format!("cutting {hz:.0} Hz"));
            }
        });
        ui.horizontal(|ui| {
            ui.checkbox(&mut s.notch, "Manual notch")
                .on_hover_text("Cuts one frequency out of the sound, for a tone you can see in the audio spectrum.");
            if s.notch {
                ui.spacing_mut().slider_width = 130.0;
                let hz = format!("{:.0} Hz", s.notch_hz);
                ui.add(egui::Slider::new(&mut s.notch_hz, 20.0..=6000.0).show_value(false).text(hz));
                ui.add(egui::DragValue::new(&mut s.notch_hz).range(20.0..=20000.0).suffix(" Hz").max_decimals(0))
                    .on_hover_text("Type the exact frequency in Hz (20 to 20000).");
                percent(ui, &mut s.notch_width, "width ", 110.0);
            }
        });
        ui.checkbox(&mut s.sub_hp, "Remove CTCSS/DCS tone").on_hover_text(
            "Cuts the sub-audible tone (CTCSS 67 to 254 Hz, DCS) that two-way radios send under the voice, with a steep 300 Hz high-pass like the radios use. Leave it off for music.",
        );
        ui.horizontal(|ui| {
            ui.checkbox(&mut s.level, "Leveller")
                .on_hover_text("Brings quiet and loud stations to the same loudness, with a soft limiter against peaks.");
            if s.level {
                percent(ui, &mut s.level_amount, "balance ", 130.0);
                ui.spacing_mut().slider_width = 120.0;
                let t = s.level_target_db;
                ui.add(egui::Slider::new(&mut s.level_target_db, -30.0..=-10.0).show_value(false).text(format!("target {t:.0} dB")));
            }
        });
        if s.level {
            ui.indent("cleanup-level-hold", |ui| ui.checkbox(&mut s.level_hold, "Do not boost the noise between transmissions"));
        }
        ui.horizontal(|ui| {
            ui.checkbox(&mut s.gate, "Silence gate")
                .on_hover_text("Mutes the sound when only noise is left, like a squelch that follows the noise level by itself.");
            if s.gate {
                ui.spacing_mut().slider_width = 170.0;
                let g = s.gate_offset_db;
                ui.add(egui::Slider::new(&mut s.gate_offset_db, 3.0..=24.0).show_value(false).text(format!("opens {g:.0} dB above noise")));
                if live.is_some_and(|st| !st.gate_open) {
                    ui.weak("muted");
                }
            }
        });
        ui.horizontal(|ui| {
            ui.checkbox(&mut s.voice, "Voice emphasis")
                .on_hover_text("Cuts the rumble below the voice and lifts the presence, so a weak voice is easier to understand.");
            if s.voice {
                percent(ui, &mut s.voice_amount, "", 110.0);
            }
        });
        ui.horizontal(|ui| {
            ui.checkbox(&mut s.deess, "De-esser").on_hover_text("Softens sharp S sounds.");
            if s.deess {
                percent(ui, &mut s.deess_amount, "", 110.0);
            }
        });
    });
    ui.separator();
    ui.checkbox(&mut s.rec_cleaned, "Record the cleaned sound")
        .on_hover_text("Record audio saves the sound as you hear it now, cleaned, instead of the raw sound.");
    if s.rec_cleaned {
        ui.indent("cleanup-skip", |ui| {
            ui.checkbox(&mut s.skip_silence, "Skip silence in the recording")
                .on_hover_text("Nothing is recorded while the silence gate holds the sound off.");
        });
    }
    ui.small_button(RichText::new("Reset to the preset")).clicked()
}
