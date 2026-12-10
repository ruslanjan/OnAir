// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! "Radio settings" of the left panel (port of `radioSettingsUi` and
//! `converterUi` of the C++ `radio_ui.cpp`, with the RTL-SDR settings of
//! `source_rtlsdr.cpp`): frequency correction, direct sampling, the AGCs,
//! offset tuning, the model overrides, the converter, decimation, the
//! calibration, the dBm offset and the radio presets. The section edits the
//! settings, puts the engine commands in `out` and asks the app to start or
//! stop the calibration tap (it has no engine).

use crate::settings::{Settings, SourceType};
use egui::Ui;
use onair_core::{CONVERTER_PRESETS, Converter, ConverterMode, DirectSampling, RadioSettings};
use onair_engine::{Command, Snapshot, TapId};
use onair_store::preset;
use onair_tools::selfcal::{CalibrateHandle, LiveKind, Stage};

/// State of the section between frames.
pub struct RadioUi {
    /// The calibration part is open.
    pub cal_open: bool,
    /// The reference is an FM station (else a steady carrier).
    pub cal_fm: bool,
    /// The frequency of the reference, MHz.
    pub cal_ref_mhz: f64,
    /// The running calibration: its tap (None: no engine) and its handle.
    pub cal: Option<(Option<TapId>, CalibrateHandle)>,
    /// Name for "Save" of the radio presets.
    pub preset_name: String,
    /// The last message of the presets.
    pub preset_msg: String,
}

impl Default for RadioUi {
    fn default() -> Self {
        RadioUi {
            cal_open: false,
            cal_fm: true,
            cal_ref_mhz: 0.0,
            cal: None,
            preset_name: String::new(),
            preset_msg: String::new(),
        }
    }
}

/// What the section asks the app to do.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct RadioReq {
    /// Start a calibration: the kind of reference, its frequency (Hz) and
    /// quick (a short check).
    pub start_cal: Option<(LiveKind, f64, bool)>,
    /// Stop the calibration (remove its tap).
    pub stop_cal: bool,
}

const AMBER_NOT_RTL: &str =
    "Direct sampling, RTL AGC, offset tuning and the model settings are for an RTL-SDR.";

/// The section. Changes of `s.radio` go out as `Command::SetRadioSettings`;
/// the ppm and the tuner AGC are sent by the app's `sync`.
pub fn radio_settings(
    ui: &mut Ui,
    s: &mut Settings,
    snap: &Snapshot,
    r: &mut RadioUi,
    out: &mut Vec<Command>,
) -> RadioReq {
    let mut req = RadioReq::default();
    let before = s.radio.clone();
    let controls = snap.controls;
    ui.weak("Frequency correction");
    ui.add_enabled_ui(controls.is_none_or(|c| c.ppm), |ui| {
        ui.horizontal(|ui| {
            ui.add(egui::DragValue::new(&mut s.ppm).range(-1000.0..=1000.0).speed(0.1).max_decimals(2).suffix(" ppm")).on_hover_text(
                "The radio's clock error in ppm (parts per million): positive when its clock runs fast, so that every signal shows up a little below its real frequency. 0 = no correction.",
            );
            if ui.small_button("-").clicked() {
                s.ppm = (s.ppm - 1.0).max(-1000.0);
            }
            if ui.small_button("+").clicked() {
                s.ppm = (s.ppm + 1.0).min(1000.0);
            }
        });
    });
    let rtl = matches!(s.source.kind, SourceType::RtlUsb | SourceType::RtlTcp)
        || controls.is_some_and(|c| c.rtl);
    if rtl {
        rtl_part(ui, &mut s.radio, controls.is_some_and(|c| c.offset_tuning));
    } else {
        ui.weak(AMBER_NOT_RTL);
    }
    ui.checkbox(&mut s.gain_auto, "Tuner AGC")
        .on_hover_text("The tuner sets its own gain (the Gain section shows it as Radio AGC). Off: the gain of the Gain section.");
    ui.separator();
    converter_part(ui, &mut s.radio.converter, s.center + s.offset);
    ui.horizontal(|ui| {
        let d = s.radio.decimation();
        let name = |v: u32| if v > 1 { format!("{v} x") } else { "Off".to_owned() };
        let c = egui::ComboBox::from_id_salt("radio-decim").selected_text(name(d)).width(110.0).show_ui(ui, |ui| {
            for v in [1u32, 2, 4, 8, 16] {
                ui.selectable_value(&mut s.radio.decimation, v, name(v));
            }
        });
        let l = ui.label("Decimate in OnAir");
        c.response.labelled_by(l.id);
        l.on_hover_text(
            "The radio runs this many times faster than the mode asks, and OnAir filters the samples down to the mode's rate itself.\nFor radios that are poor at low sample rates (images, a weak anti-alias filter). Costs CPU and USB bandwidth;\nthe radio's highest rate still applies. Off: the radio runs at the mode's rate.",
        );
    });
    if ui
        .small_button("Calibrate...")
        .on_hover_text("Measure this radio's frequency error against an FM station or a carrier of known frequency")
        .clicked()
    {
        r.cal_open = !r.cal_open;
    }
    if r.cal_open {
        calibrate_part(ui, s, snap, r, &mut req);
    }
    ui.horizontal(|ui| {
        let off = &mut s.radio.dbm_offset_db;
        let d = ui.add(egui::DragValue::new(off).range(-200.0..=200.0).speed(0.1).custom_formatter(|v, _| format!("{v:+.1}")));
        if ui.small_button("-").clicked() {
            *off = (*off - 0.5).max(-200.0);
        }
        if ui.small_button("+").clicked() {
            *off = (*off + 0.5).min(200.0);
        }
        let l = ui.label("dBm offset (dB)");
        d.labelled_by(l.id);
        l.on_hover_text(
            "Added to a level in dBFS to give dBm for this radio: feed a known signal into the antenna port and set the difference. The status bar then shows the level in dBm.",
        );
    });
    presets_part(ui, s, r);
    if s.radio != before {
        out.push(Command::SetRadioSettings(s.radio.clone()));
    }
    req
}

fn rtl_part(ui: &mut Ui, radio: &mut RadioSettings, offset_capable: bool) {
    let head = ui.weak("Direct sampling (HF)");
    egui::ComboBox::from_id_salt("radio-ds").selected_text(radio.direct_sampling.label()).width(170.0).show_ui(ui, |ui| {
        for d in DirectSampling::ALL {
            ui.selectable_value(&mut radio.direct_sampling, d, d.label());
        }
    })
    .response
    .labelled_by(head.id)
    .on_hover_text(
        "Below 24 MHz the tuner cannot receive: the RTL2832U can sample an HF antenna on one of its inputs directly.\nAuto: the Q input below 24 MHz on every dongle but the RTL-SDR Blog V4 (which upconverts HF itself).\nI / Q: that input below 24 MHz, whatever the dongle (dongles modified for HF). Off: never.",
    );
    ui.checkbox(&mut radio.rtl_agc, "RTL AGC (chip gain)").on_hover_text(
        "The RTL2832U chip's own automatic gain, after the tuner. Mostly for HF with direct sampling (RTL-SDR Blog V3 Q branch),\nwhere the tuner gain has no effect and weak signals stay low. On VHF/UHF leave it off: it can overload on strong signals.",
    );
    if offset_capable {
        ui.checkbox(&mut radio.offset_tuning, "Offset tuning").on_hover_text(
            "Tunes the E4000/FC00xx tuner off the centre and shifts back digitally: no DC spike in the middle\n(not with direct sampling).",
        );
    }
    ui.checkbox(&mut radio.treat_as_v4, "Treat as RTL-SDR Blog V4 / V4L").on_hover_text(
        "For a V4 or V4 Lite that shows up under another name: HF (below 24 MHz) goes through its built-in upconverter, no direct sampling, tuning from 0.5 MHz. Takes effect on the next start.",
    );
    ui.checkbox(&mut radio.treat_as_dxpatrol, "Treat as DXpatrol SDR").on_hover_text(
        "For a DXpatrol that shows up under a generic name: use its HF input (direct sampling, Q branch) below 28 MHz and the 100 kHz lower limit.\nTakes effect on the next start.",
    );
}

fn converter_part(ui: &mut Ui, c: &mut Converter, rf: f64) {
    let head = ui.label("Converter (up-converter / LNB)");
    let cur = c.find_preset().unwrap_or(&CONVERTER_PRESETS[0]);
    egui::ComboBox::from_id_salt("radio-conv")
        .selected_text(cur.name)
        .width(ui.available_width() - 8.0)
        .show_ui(ui, |ui| {
            for p in &CONVERTER_PRESETS {
                if ui.selectable_label(p.id == cur.id, p.name).clicked() && p.id != cur.id {
                    *c = Converter::from_preset(p.id);
                }
            }
        })
        .response
        .labelled_by(head.id)
        .on_hover_text("Show and tune the frequency at the antenna while the radio is tuned to what the converter outputs.");
    let cur = c.find_preset().unwrap_or(&CONVERTER_PRESETS[0]);
    if cur.id == "hamitdown" {
        ui.weak("Ham It Down: 1500 MHz down-converter for about 1.5 to 3 GHz (2.4 GHz, 2.3/3.4 GHz). Connect it between the antenna and the radio; the radio sees RF - 1500 MHz. Below 1500 MHz is not supported.");
    }
    if cur.custom {
        ui.horizontal(|ui| {
            let mut lo = c.lo_hz / 1e6;
            let d = ui.add(
                egui::DragValue::new(&mut lo)
                    .range(0.0..=1e6)
                    .speed(0.1)
                    .max_decimals(6),
            );
            if d.changed() {
                c.lo_hz = lo * 1e6;
            }
            d.labelled_by(ui.label("LO (MHz)").id);
        });
        let names = [
            (ConverterMode::Add, "Up: radio = RF + LO"),
            (ConverterMode::Sub, "Down, LO below: radio = RF - LO"),
            (
                ConverterMode::HighLo,
                "Down, LO above: radio = LO - RF (mirrored)",
            ),
        ];
        let shown = names.iter().find(|n| n.0 == c.mode).map_or("", |n| n.1);
        egui::ComboBox::from_id_salt("radio-conv-mode")
            .selected_text(shown)
            .width(260.0)
            .show_ui(ui, |ui| {
                for (m, n) in names {
                    ui.selectable_value(&mut c.mode, m, n);
                }
            })
            .response
            .labelled_by(head.id);
    }
    if cur.has_ppm {
        ui.horizontal(|ui| {
            let d = ui.add(egui::DragValue::new(&mut c.ppm).range(-1000.0..=1000.0).speed(0.01).max_decimals(3));
            let l = ui.label("LO correction (ppm)");
            d.labelled_by(l.id);
            l.on_hover_text("How far the converter's oscillator runs fast (positive) or slow. The LO used is LO x (1 + ppm / 1e6).");
        });
    }
    if cur.id != "none" {
        ui.checkbox(&mut c.invert, "Mirror the spectrum (swap I and Q)");
        if c.active() {
            let kind = if c.rf_to_if(rf) > rf {
                "up-converter"
            } else {
                "LNB"
            };
            let mirror = if c.inverts() {
                "  (mirrored: I/Q swapped)"
            } else {
                ""
            };
            ui.label(
                egui::RichText::new(format!(
                    "antenna {:.6} MHz -> {kind} LO {:.6} -> radio {:.6} MHz{mirror}",
                    rf / 1e6,
                    c.eff_lo_hz() / 1e6,
                    c.rf_to_if(rf) / 1e6
                ))
                .color(egui::Color32::from_rgb(140, 216, 255)),
            );
            if !c.reachable(rf) {
                ui.colored_label(
                    ui.visuals().warn_fg_color,
                    "This frequency is not reachable through the converter.",
                );
            }
        } else {
            ui.weak("Set the LO above 0 MHz.");
        }
    }
}

fn calibrate_part(
    ui: &mut Ui,
    s: &mut Settings,
    snap: &Snapshot,
    r: &mut RadioUi,
    req: &mut RadioReq,
) {
    let warn = ui.visuals().warn_fg_color;
    egui::Frame::group(ui.style()).show(ui, |ui| {
        ui.label("Measure this radio's clock error").on_hover_text(
            "Measures how far this radio's clock is off against a signal of known frequency and sets the ppm correction. Let the radio warm up for about 10 minutes first.",
        );
        let conv = s.radio.converter.active();
        if conv {
            ui.colored_label(warn, "Not with a converter in front of the radio.");
        } else if !snap.running {
            ui.colored_label(warn, "Start the receiver first.");
        }
        ui.horizontal(|ui| {
            ui.selectable_value(&mut r.cal_fm, true, "FM station").on_hover_text("Its 19 kHz stereo pilot. Repeat on two or three strong stations.");
            ui.selectable_value(&mut r.cal_fm, false, "Carrier")
                .on_hover_text("A steady carrier of known frequency: a time signal, an ATSC pilot, an AM carrier, a beacon.");
        });
        if r.cal_ref_mhz <= 0.0 {
            r.cal_ref_mhz = (s.center + s.offset) / 1e6;
        }
        ui.horizontal(|ui| {
            let d = ui.add(egui::DragValue::new(&mut r.cal_ref_mhz).range(0.0..=100_000.0).speed(0.001).max_decimals(6));
            let l = ui.label("Reference (MHz)");
            d.labelled_by(l.id);
            l.on_hover_text("The frequency of the reference. It must be inside the band that the radio captures now.");
        });
        let running = r.cal.as_ref().is_some_and(|c| !matches!(c.1.status().stage, Stage::Done | Stage::Failed));
        ui.horizontal(|ui| {
            let ok = !conv && snap.running && r.cal_ref_mhz > 0.0;
            let kind = if r.cal_fm { LiveKind::FmStation } else { LiveKind::Carrier };
            if !running {
                if ui.add_enabled(ok, egui::Button::new("Start")).clicked() {
                    req.start_cal = Some((kind, r.cal_ref_mhz * 1e6, false));
                }
                if ui
                    .add_enabled(ok, egui::Button::new("Quick check"))
                    .on_hover_text("A short measurement with the present correction: does it still hold?")
                    .clicked()
                {
                    req.start_cal = Some((kind, r.cal_ref_mhz * 1e6, true));
                }
            } else if ui.button("Stop").clicked() {
                req.stop_cal = true;
            }
        });
        if let Some((_, h)) = &r.cal {
            let st = h.status();
            ui.add(egui::ProgressBar::new(st.progress as f32).desired_width(200.0).text(&st.text));
            match st.stage {
                Stage::Integrating => {
                    ui.label(format!("Measuring: {:+.2} ppm, uncertainty {:.2} ppm.", st.estimate.ppm, st.estimate.sigma_ppm));
                }
                Stage::Failed => {
                    ui.colored_label(warn, &st.text);
                }
                _ => {}
            }
            if let Some(q) = &st.quick {
                let good = q.verdict == onair_tools::selfcal::QuickVerdict::Good;
                let c = if good { ui.visuals().text_color() } else { warn };
                ui.colored_label(c, &q.text);
            }
            if let Some(np) = st.new_ppm() {
                ui.label(format!("Done: {:+.2} ppm (95 % interval +-{:.2} ppm).", st.estimate.ppm, 1.96 * st.estimate.sigma_ppm));
                if ui.button(format!("Apply {np:+.2} ppm to this radio")).clicked() {
                    s.ppm = np.clamp(-1000.0, 1000.0);
                    req.stop_cal = true;
                }
            }
        }
        ui.weak(format!("Current setting: {:.2} ppm", s.ppm));
    });
}

/// The name of a saved radio preset.
fn preset_name(text: &str) -> Option<String> {
    preset::import_text(text).ok().map(|(p, _)| p.name)
}

fn presets_part(ui: &mut Ui, s: &mut Settings, r: &mut RadioUi) {
    let head = ui.weak("Radio presets");
    ui.horizontal(|ui| {
        ui.add(
            egui::TextEdit::singleline(&mut r.preset_name)
                .hint_text("preset name")
                .desired_width(110.0),
        );
        let name = r.preset_name.trim().to_owned();
        if ui
            .add_enabled(!name.is_empty(), egui::Button::new("Save"))
            .on_hover_text("Keep these radio settings and the frequency correction under this name")
            .clicked()
        {
            let mut p = preset::Preset {
                name: name.clone(),
                mode: s.mode.0.to_owned(),
                ..Default::default()
            };
            preset::put_radio(&mut p, &s.radio, s.ppm);
            s.radio_presets
                .retain(|t| preset_name(t).as_deref() != Some(name.as_str()));
            s.radio_presets.push(preset::export_text(&p, false));
            r.preset_msg = format!("saved \"{name}\"");
        }
        let mut load = None;
        let mut remove = None;
        egui::ComboBox::from_id_salt("radio-presets")
            .selected_text(format!("Load ({})", s.radio_presets.len()))
            .width(90.0)
            .show_ui(ui, |ui| {
                if s.radio_presets.is_empty() {
                    ui.weak("No radio presets yet");
                }
                for (i, t) in s.radio_presets.iter().enumerate() {
                    let n = preset_name(t).unwrap_or_else(|| "(bad preset)".to_owned());
                    ui.horizontal(|ui| {
                        if ui.selectable_label(false, &n).clicked() {
                            load = Some(i);
                        }
                        if ui
                            .small_button("x")
                            .on_hover_text("Delete this preset")
                            .clicked()
                        {
                            remove = Some(i);
                        }
                    });
                }
            })
            .response
            .labelled_by(head.id);
        if let Some(i) = load {
            match preset::import_text(&s.radio_presets[i]) {
                Ok((p, _)) => {
                    let a = preset::apply_preset(&p, &preset::RadioCaps::default());
                    let (radio, ppm) = preset::radio_from(&a.apply, &s.radio);
                    s.radio = radio;
                    if let Some(v) = ppm {
                        s.ppm = v.clamp(-1000.0, 1000.0);
                    }
                    r.preset_msg = format!("loaded \"{}\"", p.name);
                }
                Err(e) => r.preset_msg = e,
            }
        }
        if let Some(i) = remove {
            s.radio_presets.remove(i);
        }
    });
    if !r.preset_msg.is_empty() {
        ui.weak(&r.preset_msg);
    }
}
