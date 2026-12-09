// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The "Radio settings" section of the left panel (port of the C++
//! `radio_ui.cpp`): frequency correction, the RTL-SDR settings, the
//! converter, "Decimate in OnAir", Calibrate and the dBm offset. It edits
//! the saved settings; the app sends them to the engine.

use crate::radio_saved::RadioSaved;
use egui::{Color32, Response, RichText, Ui};
use onair_core::{CONVERTER_PRESETS, Converter, ConverterMode, DirectSampling, Hz};
use onair_engine::Snapshot;

/// The reason a control is off when the open radio does not have it.
pub const NOT_THIS_RADIO: &str = "The radio that is open now does not have this setting.";

const TIP_PPM: &str = "Frequency correction of the radio's clock, in parts per million. Calibrate... measures it.";
const TIP_DIRECT: &str = "HF below 24 MHz on an RTL-SDR without the tuner. Auto: the Q input below 24 MHz (28 MHz on a DXpatrol), but not on a Blog V4 or an R828D, which convert HF themselves.";
const TIP_AGC: &str = "The RTL2832U's own digital AGC. Mostly for HF with direct sampling.";
const TIP_V4: &str = "For a Blog V4 / V4L that shows another name: no direct sampling, HF through its own up-converter. Applies when the radio opens again.";
const TIP_DXP: &str = "For a DXpatrol under a generic name: the HF input is on the Q branch below 28 MHz. Applies when the radio opens again.";
const TIP_CONV: &str = "Show and tune the frequency at the antenna while the radio is tuned to what the converter outputs.";
const TIP_DECIM: &str = "The radio runs this many times faster than the mode asks, and OnAir filters the samples down to the mode's rate itself. For radios that are poor at low sample rates (images, a weak anti-alias filter). Costs CPU and USB bandwidth; the radio's highest rate still applies. Off: the radio runs at the mode's rate.";
const TIP_DBM: &str = "Added to a level in dBFS to give dBm for this radio: feed a known signal into the antenna port and set the difference. Only the picture changes.";
const TIP_CAL: &str = "Measure this radio's frequency error against an FM station or a carrier of known frequency";

const MODES: [(ConverterMode, &str); 3] = [
    (ConverterMode::Add, "Up: radio = RF + LO"),
    (ConverterMode::Sub, "Down, LO below: radio = RF - LO"),
    (ConverterMode::HighLo, "Down, LO above: radio = LO - RF (mirrored)"),
];

/// What the section asks the app to do.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct RadioOut {
    /// Open the Calibrate window.
    pub calibrate: bool,
}

/// The title of the section: "Radio settings" or "Radio settings (2 changed)".
pub fn title(changed: usize) -> String {
    if changed > 0 { format!("Radio settings ({changed} changed)") } else { "Radio settings".to_owned() }
}

/// The line under the converter: what the radio is tuned to.
pub fn converter_text(c: &Converter, rf: Hz) -> String {
    let mode = c.find_preset().map_or(c.mode, |p| if p.custom { c.mode } else { p.mode });
    let kind = if mode == ConverterMode::Add { "up-converter" } else { "LNB" };
    let mirrored = if c.inverts() { "  (mirrored: I/Q swapped)" } else { "" };
    format!("antenna {:.6} MHz -> {kind} LO {:.6} -> radio {:.6} MHz{mirrored}", rf / 1e6, c.eff_lo_hz() / 1e6, c.rf_to_if(rf) / 1e6)
}

/// A number with "-" and "+" buttons, as the C++ input boxes.
/// Returns the number box (the caller names it for screen readers).
fn stepper(ui: &mut Ui, v: &mut f64, step: f64, range: std::ops::RangeInclusive<f64>, suffix: &str, what: &str) -> Response {
    let r = ui.add(egui::DragValue::new(v).range(range.clone()).speed(step / 5.0).fixed_decimals(1).suffix(suffix));
    if ui.small_button("-").on_hover_text(format!("{what}: down")).clicked() {
        *v = (*v - step).max(*range.start());
    }
    if ui.small_button("+").on_hover_text(format!("{what}: up")).clicked() {
        *v = (*v + step).min(*range.end());
    }
    r
}

/// `listen`: the tuned antenna frequency (for the converter line).
pub fn radio_section(ui: &mut Ui, saved: &mut RadioSaved, ppm: &mut f64, snap: &Snapshot, listen: Hz) -> RadioOut {
    let mut out = RadioOut::default();
    let controls = snap.controls;
    let has_ppm = controls.is_none_or(|c| c.ppm);
    let rtl = controls.is_none_or(|c| c.rtl);
    let r = &mut saved.radio;

    let name = ui.weak("Frequency correction").id;
    ui.add_enabled_ui(has_ppm, |ui| {
        ui.horizontal(|ui| {
            stepper(ui, ppm, 1.0, -1000.0..=1000.0, " ppm", "Frequency correction")
                .labelled_by(name)
                .on_hover_text(TIP_PPM)
                .on_disabled_hover_text(NOT_THIS_RADIO);
        });
    });

    let name = ui.weak("Direct sampling (HF)").id;
    ui.add_enabled_ui(rtl, |ui| {
        egui::ComboBox::from_id_salt("side-direct")
            .selected_text(r.direct_sampling.label())
            .width(150.0)
            .show_ui(ui, |ui| {
                for d in DirectSampling::ALL {
                    ui.selectable_value(&mut r.direct_sampling, d, d.label());
                }
            })
            .response
            .labelled_by(name)
            .on_hover_text(TIP_DIRECT)
            .on_disabled_hover_text(NOT_THIS_RADIO);
        ui.checkbox(&mut r.rtl_agc, "RTL AGC (chip gain)").on_hover_text(TIP_AGC).on_disabled_hover_text(NOT_THIS_RADIO);
        if controls.is_some_and(|c| c.offset_tuning) {
            ui.checkbox(&mut r.offset_tuning, "Offset tuning").on_hover_text("Tune beside the channel, so the DC spike is not on it (E4000 and FC00xx tuners).");
        }
        ui.checkbox(&mut r.treat_as_v4, "Treat as RTL-SDR Blog V4 / V4L").on_hover_text(TIP_V4).on_disabled_hover_text(NOT_THIS_RADIO);
        ui.checkbox(&mut r.treat_as_dxpatrol, "Treat as DXpatrol SDR").on_hover_text(TIP_DXP).on_disabled_hover_text(NOT_THIS_RADIO);
    });

    ui.separator();
    converter_ui(ui, &mut r.converter, listen);

    ui.horizontal(|ui| {
        let text = |d: u32| if d > 1 { format!("{d} x") } else { "Off".to_owned() };
        let cur = r.decimation();
        let combo = egui::ComboBox::from_id_salt("side-decim").selected_text(text(cur)).width(90.0).show_ui(ui, |ui| {
            for d in [1, 2, 4, 8, 16] {
                ui.selectable_value(&mut r.decimation, d, text(d));
            }
        });
        let name = ui.label("Decimate in OnAir").id;
        combo.response.labelled_by(name).on_hover_text(TIP_DECIM);
    });

    if ui.add_enabled(has_ppm, egui::Button::new("Calibrate...")).on_hover_text(TIP_CAL).on_disabled_hover_text(NOT_THIS_RADIO).clicked() {
        out.calibrate = true;
    }

    ui.horizontal(|ui| {
        let mut v = f64::from(r.dbm_offset());
        let box_ = stepper(ui, &mut v, 0.5, -200.0..=200.0, "", "dBm offset");
        r.dbm_offset_db = v as f32;
        let name = ui.label("dBm offset (dB)").id;
        box_.labelled_by(name).on_hover_text(TIP_DBM);
    });

    for note in &snap.source_notes {
        ui.label(RichText::new(note).weak().small());
    }
    out
}

fn converter_ui(ui: &mut Ui, c: &mut Converter, listen: Hz) {
    let name = ui.label("Converter (up-converter / LNB)").id;
    let cur = c.find_preset().unwrap_or(&CONVERTER_PRESETS[0]);
    let mut pick = None;
    egui::ComboBox::from_id_salt("side-conv")
        .selected_text(cur.name)
        .width((ui.available_width() - 8.0).clamp(120.0, 300.0))
        .show_ui(ui, |ui| {
            for p in &CONVERTER_PRESETS {
                if ui.selectable_label(p.id == cur.id, p.name).clicked() && p.id != cur.id {
                    pick = Some(p.id);
                }
            }
        })
        .response
        .labelled_by(name)
        .on_hover_text(TIP_CONV);
    if let Some(id) = pick {
        *c = Converter::from_preset(id);
        return;
    }
    if cur.id == "hamitdown" {
        ui.label(
            RichText::new("Ham It Down: 1500 MHz down-converter for about 1.5 to 3 GHz. Connect it between the antenna and the radio; the radio sees RF - 1500 MHz. Below 1500 MHz is not supported.")
                .weak()
                .small(),
        );
    }
    if cur.custom {
        ui.horizontal(|ui| {
            let mut mhz = c.lo_hz / 1e6;
            let box_ = ui.add(egui::DragValue::new(&mut mhz).range(0.0..=1e6).speed(0.1).max_decimals(6));
            let name = ui.label("LO (MHz)").id;
            if box_.labelled_by(name).changed() {
                c.lo_hz = mhz * 1e6;
            }
        });
        let text = |m: ConverterMode| MODES.iter().find(|x| x.0 == m).map_or("", |x| x.1);
        egui::ComboBox::from_id_salt("side-conv-mode")
            .selected_text(text(c.mode))
            .width((ui.available_width() - 8.0).clamp(120.0, 300.0))
            .show_ui(ui, |ui| {
                for (m, t) in MODES {
                    ui.selectable_value(&mut c.mode, m, t);
                }
            })
            .response
            .labelled_by(name);
    }
    if cur.has_ppm {
        ui.horizontal(|ui| {
            let box_ = ui.add(egui::DragValue::new(&mut c.ppm).range(-1000.0..=1000.0).speed(0.01).fixed_decimals(3));
            let name = ui.label("LO correction (ppm)").id;
            box_.labelled_by(name).on_hover_text("How far the converter's oscillator runs fast (positive) or slow. The LO used is LO x (1 + ppm / 1e6).");
        });
    }
    if cur.id != "none" {
        ui.checkbox(&mut c.invert, "Mirror the spectrum (swap I and Q)");
        if c.active() {
            ui.label(RichText::new(converter_text(c, listen)).color(Color32::from_rgb(140, 215, 255)).small());
            if !c.reachable(listen) {
                ui.colored_label(Color32::from_rgb(255, 155, 80), "This frequency is not reachable through the converter.");
            }
        } else {
            ui.weak("Set the LO above 0 MHz.");
        }
    }
}
