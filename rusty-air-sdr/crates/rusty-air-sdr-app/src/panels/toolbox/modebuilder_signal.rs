// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Signal view of the Mode Builder window (port of `signalHistogram`,
//! `signalConstellation`, `signalTab` and `applyMeasured` of
//! `app/panels/modebuilder_ui.cpp`): the histogram of the symbol values
//! (OOK, ASK, FSK, GFSK, GMSK) or the constellation (PSK) of the last test,
//! and the measured deviation and carrier offset.

use egui::{Color32, RichText, Ui};
use egui_plot::{Bar, BarChart, MarkerShape, Plot, PlotPoints, Points, VLine};
use rusty_air_sdr_mode_modebuilder::Definition;
use rusty_air_sdr_mode_modebuilder::def::Mod;
use rusty_air_sdr_mode_modebuilder::rx::{BINS, SignalView};

const ACCENT: Color32 = Color32::from_rgb(90, 160, 230);
const ORANGE: Color32 = Color32::from_rgb(242, 140, 64);
const GREEN: Color32 = Color32::from_rgb(115, 217, 128);

/// The measured values can go into the definition.
pub(super) fn can_apply(v: &SignalView) -> bool {
    v.resolved && matches!(v.modulation, Mod::Fsk | Mod::Gfsk | Mod::Gmsk | Mod::Psk)
}

/// Write the measured values into the definition. FSK: the deviation and
/// the offset. GFSK, GMSK and PSK: the offset only, because the Gaussian
/// filter makes the frequency at the symbol time smaller than the deviation.
pub(super) fn apply_measured(d: &mut Definition, v: &SignalView) {
    if !can_apply(v) {
        return;
    }
    if v.modulation == Mod::Fsk {
        d.deviation_hz = v.deviation_hz.round();
    }
    d.offset_hz += v.offset_hz.round();
}

fn histogram(ui: &mut Ui, v: &SignalView) {
    let fsk = v.unit == "Hz";
    let bw = (v.hist_max - v.hist_min) / BINS as f64;
    let bars: Vec<Bar> = v.hist.iter().enumerate().map(|(i, h)| Bar::new(v.hist_min + (i as f64 + 0.5) * bw, f64::from(*h)).width(bw)).collect();
    Plot::new("mb_sig_hist")
        .height(200.0)
        .allow_scroll(false)
        .allow_zoom(false)
        .allow_drag(false)
        .x_axis_label(if fsk { "instantaneous frequency (Hz)" } else { "envelope (1 = full scale)" })
        .y_axis_label("symbols")
        .show(ui, |p| {
            p.bar_chart(BarChart::new("symbols", bars).color(ACCENT));
            for t in &v.thresholds {
                p.vline(VLine::new("threshold", *t).color(ORANGE).width(1.6));
            }
            for c in &v.centres {
                p.vline(VLine::new("centre", *c).color(GREEN).width(1.2));
            }
        });
    ui.weak("Orange: the slicer thresholds. Green: the measured level centres.");
}

fn constellation(ui: &mut Ui, v: &SignalView) {
    let side = ui.available_width().min(280.0);
    let pts: PlotPoints = v.points.iter().map(|p| [f64::from(p[0]), f64::from(p[1])]).collect();
    let ideal: PlotPoints = (0..v.levels)
        .map(|k| {
            let a = std::f64::consts::TAU * k as f64 / v.levels.max(1) as f64;
            [a.cos(), a.sin()]
        })
        .collect();
    Plot::new("mb_sig_const")
        .width(side)
        .height(side)
        .data_aspect(1.0)
        .include_x(-1.6)
        .include_x(1.6)
        .include_y(-1.6)
        .include_y(1.6)
        .allow_scroll(false)
        .allow_zoom(false)
        .allow_drag(false)
        .show_axes(false)
        .show(ui, |p| {
            p.points(Points::new("symbols", pts).radius(1.6).color(ACCENT));
            p.points(Points::new("ideal", ideal).shape(MarkerShape::Cross).radius(5.0).color(Color32::WHITE));
        });
    ui.weak("Crosses: the ideal points. Dots: the symbols after carrier recovery.");
}

/// The measurement lines below the plot.
pub(super) fn lines(v: &SignalView) -> Vec<String> {
    let psk = v.modulation == Mod::Psk;
    let mut o = vec![format!(
        "{} of {} level clusters found    separation {:.1}    {} {:.1} dB",
        v.clusters,
        v.levels,
        v.separation,
        if psk { "Es/N0" } else { "eye SNR" },
        v.snr_db
    )];
    if psk {
        o.push(format!("EVM {:.1} %    Eb/N0 {:.1} dB    carrier offset {:+.0} Hz", v.evm_pct, v.ebn0_db, v.offset_hz));
    } else {
        for (i, t) in v.thresholds.iter().take(3).enumerate() {
            let m = v.measured_thresholds.get(i).copied().unwrap_or(0.0);
            o.push(format!("threshold {}: {:.4} {} (measured {:.4})", i + 1, t, v.unit, m));
        }
        if v.resolved && !v.unit.is_empty() {
            o.push(format!("measured deviation {:.0} Hz    offset {:+.0} Hz", v.deviation_hz, v.offset_hz));
        }
    }
    o
}

/// Show the view. True: the person wants the measured values in the definition.
pub(super) fn show(ui: &mut Ui, v: &SignalView) -> bool {
    if !v.have {
        ui.weak("No signal view: the test found fewer than 64 symbols with the squelch open.");
        return false;
    }
    let psk = v.modulation == Mod::Psk;
    if psk { constellation(ui, v) } else { histogram(ui, v) }
    for l in lines(v) {
        ui.label(l);
    }
    if !v.resolved {
        ui.label(
            RichText::new("The clusters are not separate: weak signal, incorrect symbol rate or deviation, or only noise.")
                .color(Color32::from_rgb(230, 80, 70)),
        );
    }
    let hint = match v.modulation {
        Mod::Fsk => "Writes the measured deviation and the carrier offset into the definition.",
        Mod::Gfsk | Mod::Gmsk | Mod::Psk => "Writes the measured carrier offset into the definition.",
        _ => "The slicer thresholds follow the signal automatically. There is nothing to write.",
    };
    ui.add_enabled(can_apply(v), egui::Button::new("Use measured deviation / offset")).on_hover_text(hint).on_disabled_hover_text(hint).clicked()
}
