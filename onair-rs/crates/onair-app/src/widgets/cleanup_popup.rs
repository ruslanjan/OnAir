// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! "Audio cleanup" (port of the C++ `audio_cleanup_ui.cpp`): one small
//! button next to the volume opens a pop-up with the clean-up chain for
//! listening. Each kind of mode keeps its own settings in the
//! [`CleanupBank`] of the app settings. Basic: a switch and one strength
//! slider. Advanced: each stage. The pop-up only edits the bank; the app
//! sends the bank to the engine.

use egui::{Color32, Response, RichText, Sense, Stroke, Ui, WidgetInfo, pos2, vec2};
use onair_core::ModeId;
use onair_engine::{AudioProfile, CleanupBank, CleanupChoice, CleanupSettings, CleanupStats};

const TIP_ON: &str = "Clean the sound you hear. The decoders always get the untouched sound.";
const TIP_NR: &str = "Takes down the steady hiss and rumble between and under the speech. More strength cleans more and costs some naturalness.";
const TIP_NEURAL: &str = "Removes steady background noise from speech with a small neural network (RNNoise). For voice only: it treats music and data tones as noise, so leave it off for those. Adds about 20 ms of delay.";
const TIP_AUTO_NOTCH: &str = "Finds a steady whistle, carrier or heterodyne in the sound and cuts it out narrowly, following it as it drifts. Lets go again when it stops.";
const TIP_NOTCH: &str =
    "Cuts one frequency out of the sound, for a tone you can see in the audio spectrum.";
const TIP_SUB: &str = "Cuts the sub-audible tone (CTCSS 67 to 254 Hz, DCS) that two-way radios send under the voice, with a steep 300 Hz high-pass like the radios use. Leave it off for music.";
const TIP_LEVEL: &str =
    "Brings quiet and loud stations to the same loudness, with a soft limiter against peaks.";
const TIP_GATE: &str = "Mutes the sound when only noise is left, like a squelch that follows the noise level by itself.";
const TIP_VOICE: &str = "Cuts the rumble below the voice and lifts the presence, so a weak voice is easier to understand.";
const TIP_REC: &str =
    "Record audio saves the sound as you hear it now, cleaned, instead of the raw sound.";

/// The text of the "Settings for" box: "Automatic (Digital voice)" or the
/// name of the kind that the user chose.
pub fn choice_text(profile: AudioProfile, automatic: bool) -> String {
    if automatic {
        format!("Automatic ({})", profile.name())
    } else {
        profile.name().to_owned()
    }
}

/// The stages that are on, for the line of the Basic tab.
pub fn stages_text(s: &CleanupSettings) -> String {
    let all = [
        (s.nr, "noise reduction"),
        (s.auto_notch, "auto notch"),
        (s.level, "leveller"),
        (s.gate, "silence gate"),
        (s.voice, "voice emphasis"),
        (s.neural, "voice noise remover"),
    ];
    let on: Vec<&str> = all.iter().filter(|x| x.0).map(|x| x.1).collect();
    if on.is_empty() {
        "Nothing is on for this kind of mode. See Advanced.".to_owned()
    } else {
        on.join(", ")
    }
}

/// The kinds of sound that are speech: the Basic tab shows the neural
/// noise remover for these only (not for music or data).
fn is_speech(p: AudioProfile) -> bool {
    matches!(
        p,
        AudioProfile::Nfm
            | AudioProfile::Am
            | AudioProfile::Ssb
            | AudioProfile::DigitalVoice
            | AudioProfile::Generic
    )
}

/// The button (three small sliders) and its pop-up. True when the bank
/// changed. `stats` is the live state of the chain in the engine.
pub fn cleanup_button(
    ui: &mut Ui,
    bank: &mut CleanupBank,
    advanced: &mut bool,
    mode: ModeId,
    stats: &CleanupStats,
) -> bool {
    let active = bank.settings_for(mode.0).master;
    let resp = icon_button(ui, active)
        .on_hover_text("Audio cleanup: noise reduction, notch, leveller ...");
    let mut changed = false;
    let width = if *advanced { 400.0 } else { 330.0 };
    egui::Popup::from_toggle_button_response(&resp)
        .close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside)
        .width(width)
        .show(|ui| {
            ui.set_min_width(width);
            changed = popup_ui(ui, bank, advanced, mode, stats);
        });
    changed
}

/// A flat button with the "sliders" icon, lit while the clean-up is on.
fn icon_button(ui: &mut Ui, active: bool) -> Response {
    let size = vec2(26.0, ui.spacing().interact_size.y.max(20.0));
    let (rect, resp) = ui.allocate_exact_size(size, Sense::click());
    resp.widget_info(|| WidgetInfo::selected(egui::Role::Button, true, active, "Audio cleanup"));
    if ui.is_rect_visible(rect) {
        let v = ui.style().interact_selectable(&resp, active);
        ui.painter()
            .rect_filled(rect, v.corner_radius, v.weak_bg_fill);
        let color = if active {
            Color32::WHITE
        } else {
            v.fg_stroke.color
        };
        let stroke = Stroke::new(1.5, color);
        let (l, r) = (rect.left() + 6.0, rect.right() - 6.0);
        for (i, knob) in [0.7f32, 0.3, 0.55].iter().enumerate() {
            let y = rect.center().y + (i as f32 - 1.0) * 5.0;
            ui.painter().line_segment([pos2(l, y), pos2(r, y)], stroke);
            ui.painter()
                .circle_filled(pos2(l + (r - l) * knob, y), 2.2, color);
        }
    }
    resp
}

/// The contents of the pop-up (also used by the tests). True when the bank
/// changed.
pub fn popup_ui(
    ui: &mut Ui,
    bank: &mut CleanupBank,
    advanced: &mut bool,
    mode: ModeId,
    stats: &CleanupStats,
) -> bool {
    let before = bank.clone();
    ui.horizontal(|ui| {
        ui.label("Audio cleanup");
        ui.add_space(8.0);
        ui.selectable_value(advanced, false, "Basic");
        ui.selectable_value(advanced, true, "Advanced");
    });
    ui.separator();
    let (profile, automatic) = bank.profile_for(mode.0);
    // A list in the pop-up, not a combo box: egui keeps one pop-up open, so
    // a combo box here closed the Audio cleanup pop-up.
    let open_id = ui.scope_id().with("cleanup_profile_open");
    let mut open = ui.data(|d| d.get_temp::<bool>(open_id)).unwrap_or(false);
    ui.horizontal(|ui| {
        ui.weak("Settings for");
        let choice = choice_text(profile, automatic);
        let text = format!(
            "{choice}{}",
            if open {
                "  (close the list)"
            } else {
                "  (change)"
            }
        );
        let r = ui.add(egui::Button::new(text).min_size(vec2(230.0, 0.0)));
        r.widget_info(|| {
            let mut info = WidgetInfo::labeled(egui::Role::ComboBox, true, "Settings for");
            info.current_text_value = Some(choice.to_string());
            info
        });
        if r.clicked() {
            open = !open;
        }
    });
    if open {
        egui::Frame::group(ui.style()).show(ui, |ui| {
            egui::ScrollArea::vertical()
                .id_salt("cleanup_profile_list")
                .max_height(180.0)
                .show(ui, |ui| {
                    ui.set_min_width(260.0);
                    if ui.selectable_label(automatic, "Automatic").clicked() {
                        bank.choose(mode.0, CleanupChoice::Automatic);
                        open = false;
                    }
                    for p in AudioProfile::ALL {
                        if ui
                            .selectable_label(!automatic && p == profile, p.name())
                            .clicked()
                        {
                            bank.choose(mode.0, CleanupChoice::Profile(p));
                            open = false;
                        }
                    }
                });
        });
    }
    ui.data_mut(|d| d.insert_temp(open_id, open));
    if *bank != before {
        // the kind changed: the next frame shows its settings
        return true;
    }
    if profile == AudioProfile::Off {
        ui.label("A data mode: its sound is left as it is. Pick another kind above to clean it up anyway.");
    }
    let mut s = bank.get(profile);
    let mut reset = false;
    if *advanced {
        reset = advanced_ui(ui, &mut s, stats);
    } else {
        basic_ui(ui, &mut s, profile);
    }
    if reset {
        bank.reset(profile);
    } else if s != bank.get(profile) {
        bank.set(profile, s);
    }
    *bank != before
}

/// A slider with its value as text after it ("balance 50 %"). `name` is
/// the widget that names it for screen readers.
fn slider(
    ui: &mut Ui,
    v: &mut f32,
    range: std::ops::RangeInclusive<f32>,
    name: egui::Id,
    text: impl Fn(f32) -> String,
) -> Response {
    let r = ui
        .add(egui::Slider::new(v, range).show_value(false))
        .labelled_by(name);
    ui.weak(text(*v));
    r
}

/// A 0..1 amount shown as 0 to 100 %.
fn percent(ui: &mut Ui, v: &mut f32, prefix: &str, name: egui::Id) -> Response {
    let mut p = *v * 100.0;
    let r = slider(ui, &mut p, 0.0..=100.0, name, |p| {
        format!("{prefix}{p:.0} %")
    });
    if r.changed() {
        *v = (p / 100.0).clamp(0.0, 1.0);
    }
    r
}

fn basic_ui(ui: &mut Ui, s: &mut CleanupSettings, profile: AudioProfile) {
    ui.horizontal(|ui| {
        ui.checkbox(&mut s.master, "On").on_hover_text(TIP_ON);
        ui.add_space(8.0);
        ui.add_enabled_ui(s.master, |ui| {
            let name = ui.weak("Strength").id;
            percent(ui, &mut s.nr_strength, "", name);
        });
    });
    ui.weak(stages_text(s));
    if is_speech(profile) {
        ui.add_enabled_ui(s.master, |ui| {
            ui.checkbox(&mut s.neural, "Voice noise remover (neural)")
                .on_hover_text(TIP_NEURAL);
        });
    }
}

/// Each stage of the chain. True when the user asks for the preset.
fn advanced_ui(ui: &mut Ui, s: &mut CleanupSettings, stats: &CleanupStats) -> bool {
    ui.checkbox(&mut s.master, "On").on_hover_text(TIP_ON);
    let live = s.master && stats.active;
    ui.add_enabled_ui(s.master, |ui| {
        ui.horizontal(|ui| {
            let name = ui
                .checkbox(&mut s.nr, "Noise reduction")
                .on_hover_text(TIP_NR)
                .id;
            if s.nr {
                percent(ui, &mut s.nr_strength, "", name);
                if live && stats.nr_gain_db < -0.5 {
                    ui.weak(format!("{:.0} dB", stats.nr_gain_db));
                }
            }
        });
        ui.horizontal(|ui| {
            let name = ui
                .checkbox(&mut s.neural, "Voice noise remover (neural)")
                .on_hover_text(TIP_NEURAL)
                .id;
            if s.neural {
                percent(ui, &mut s.neural_strength, "", name);
                if live && !stats.neural_ok {
                    ui.weak("not at this sound rate").on_hover_text(
                        "The neural noise remover works at sound rates that divide 48 kHz.",
                    );
                }
            }
        });
        ui.horizontal(|ui| {
            ui.checkbox(&mut s.auto_notch, "Auto notch")
                .on_hover_text(TIP_AUTO_NOTCH);
            if s.auto_notch
                && live
                && let Some(hz) = stats.notch_hz.iter().find(|h| **h > 0.0)
            {
                ui.weak(format!("cutting {hz:.0} Hz"));
            }
        });
        ui.horizontal(|ui| {
            let name = ui
                .checkbox(&mut s.notch, "Manual notch")
                .on_hover_text(TIP_NOTCH)
                .id;
            if s.notch {
                ui.add(
                    egui::DragValue::new(&mut s.notch_hz)
                        .range(20.0..=20000.0)
                        .speed(5.0)
                        .fixed_decimals(0)
                        .suffix(" Hz"),
                )
                .on_hover_text("Drag, or type the exact frequency in Hz (20 to 20000).")
                .labelled_by(name);
                percent(ui, &mut s.notch_width, "width ", name);
            }
        });
        ui.checkbox(&mut s.sub_hp, "Remove CTCSS/DCS tone")
            .on_hover_text(TIP_SUB);
        ui.horizontal(|ui| {
            let name = ui
                .checkbox(&mut s.level, "Leveller")
                .on_hover_text(TIP_LEVEL)
                .id;
            if s.level {
                ui.spacing_mut().slider_width = 60.0;
                percent(ui, &mut s.level_amount, "balance ", name);
                slider(ui, &mut s.level_target_db, -30.0..=-10.0, name, |v| {
                    format!("target {v:.0} dB")
                });
            }
        });
        if s.level {
            ui.indent("cleanup_level_hold", |ui| {
                ui.checkbox(
                    &mut s.level_hold,
                    "Do not boost the noise between transmissions",
                );
            });
        }
        ui.horizontal(|ui| {
            let name = ui
                .checkbox(&mut s.gate, "Silence gate")
                .on_hover_text(TIP_GATE)
                .id;
            if s.gate {
                slider(ui, &mut s.gate_offset_db, 3.0..=24.0, name, |v| {
                    format!("opens {v:.0} dB above noise")
                });
                if live && !stats.gate_open {
                    ui.label(RichText::new("muted").weak());
                }
            }
        });
        ui.horizontal(|ui| {
            let name = ui
                .checkbox(&mut s.voice, "Voice emphasis")
                .on_hover_text(TIP_VOICE)
                .id;
            if s.voice {
                percent(ui, &mut s.voice_amount, "", name);
            }
        });
        ui.horizontal(|ui| {
            let name = ui
                .checkbox(&mut s.deess, "De-esser")
                .on_hover_text("Softens sharp S sounds.")
                .id;
            if s.deess {
                percent(ui, &mut s.deess_amount, "", name);
            }
        });
    });
    ui.separator();
    ui.checkbox(&mut s.rec_cleaned, "Record the cleaned sound")
        .on_hover_text(TIP_REC);
    if s.rec_cleaned {
        ui.indent("cleanup_skip_silence", |ui| {
            ui.checkbox(&mut s.skip_silence, "Skip silence in the recording")
                .on_hover_text("Nothing is recorded while the silence gate holds the sound off.");
        });
    }
    ui.small_button("Reset to the preset")
        .on_hover_text("The preset of this kind of mode. The On switch stays as it is.")
        .clicked()
}
