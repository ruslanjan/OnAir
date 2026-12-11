// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The form of Tools > Mode Builder (port of `formView` of
//! `app/panels/modebuilder_ui.cpp`): each value of a definition has its own
//! control. The window writes the changed definition back as JSON. The
//! frame, check value, fields and display parts are in
//! `modebuilder_form_frame.rs`.

use egui::{DragValue, Ui};
use rusty_air_sdr_mode_modebuilder::def::{
    BitPattern, Definition, Line, Mod, Polarity, Pulse, Scrambler, min_cycle_symbols, parse_pattern_text, pattern_text,
};

pub(super) const W: f32 = 150.0;
pub(super) const WIDE: f32 = 340.0;

/// A number with a label. True when it changed.
pub(super) fn num(ui: &mut Ui, label: &str, v: &mut f64, speed: f64) -> bool {
    ui.horizontal(|ui| {
        let ch = ui.add_sized([W, 18.0], DragValue::new(v).speed(speed).max_decimals(6)).changed();
        ui.label(label);
        ch
    })
    .inner
}

/// A whole number with a label, kept in `range`. True when it changed.
pub(super) fn int<T: egui::emath::Numeric>(ui: &mut Ui, label: &str, v: &mut T, range: std::ops::RangeInclusive<T>) -> bool {
    ui.horizontal(|ui| {
        let ch = ui.add_sized([W, 18.0], DragValue::new(v).range(range)).changed();
        ui.label(label);
        ch
    })
    .inner
}

pub(super) fn text(ui: &mut Ui, label: &str, v: &mut String, width: f32) -> bool {
    ui.horizontal(|ui| {
        let ch = ui.add(egui::TextEdit::singleline(v).desired_width(width)).changed();
        ui.label(label);
        ch
    })
    .inner
}

/// A choice from named values. True when it changed.
pub(super) fn combo<T: Copy + PartialEq>(ui: &mut Ui, label: &str, v: &mut T, items: &[(T, &str)]) -> bool {
    let before = *v;
    let cur = items.iter().find(|i| i.0 == *v).map_or("", |i| i.1);
    ui.horizontal(|ui| {
        egui::ComboBox::from_id_salt(("mbf", label)).width(W).selected_text(cur).show_ui(ui, |ui| {
            for (val, name) in items {
                ui.selectable_value(v, *val, *name);
            }
        });
        ui.label(label);
    });
    *v != before
}

/// A text field that shows a value which the user edits as text. While the
/// field has the focus, the text stays as typed. Gives the text when it
/// changed.
pub(super) fn live_text(ui: &mut Ui, salt: impl std::hash::Hash + std::fmt::Debug, cur: &str, width: f32) -> Option<String> {
    let id = ui.make_persistent_id(("mbf_live", salt));
    let mut buf = ui.data(|d| d.get_temp::<String>(id)).unwrap_or_else(|| cur.to_string());
    let r = ui.add(egui::TextEdit::singleline(&mut buf).desired_width(width));
    if r.has_focus() {
        ui.data_mut(|d| d.insert_temp(id, buf.clone()));
    } else {
        ui.data_mut(|d| d.remove::<String>(id));
    }
    r.changed().then_some(buf)
}

/// A bit pattern as text. True when a valid pattern was typed. An empty
/// text removes the pattern when `may_be_empty`.
pub(super) fn pattern(ui: &mut Ui, label: &str, p: &mut BitPattern, may_be_empty: bool) -> bool {
    ui.horizontal(|ui| {
        let typed = live_text(ui, label, &pattern_text(p), W);
        ui.label(label).on_hover_text("\"0x2DD4\" (hex, 4 bits per digit), \"0b1011\" or \"1011\" (bits)");
        match typed {
            Some(t) if t.trim().is_empty() && may_be_empty => {
                *p = BitPattern::default();
                true
            }
            Some(t) => parse_pattern_text(&t).map(|np| *p = np).is_ok(),
            None => false,
        }
    })
    .inner
}

/// "9,5" -> [9, 5]: whole numbers 1 to 32, largest first.
pub(super) fn parse_taps(s: &str) -> Vec<u32> {
    let mut v: Vec<u32> =
        s.split(|c: char| !c.is_ascii_digit()).filter_map(|x| x.parse().ok()).filter(|x| (1..=32).contains(x)).collect();
    v.sort_by(|a, b| b.cmp(a));
    v.dedup();
    v
}

/// "0=off, 1=on" -> [(0, "off"), (1, "on")]. Keys can be hex ("0x10").
pub(super) fn parse_table(s: &str) -> Vec<(i64, String)> {
    s.split(',')
        .filter_map(|item| {
            let (k, n) = item.split_once('=')?;
            let (k, n) = (k.trim(), n.trim());
            let key = match k.strip_prefix("0x").or(k.strip_prefix("0X")) {
                Some(h) => i64::from_str_radix(h, 16).ok()?,
                None => k.parse().ok()?,
            };
            (!n.is_empty()).then(|| (key, n.to_string()))
        })
        .collect()
}

pub(super) fn table_text<K: std::fmt::Display>(t: &[(K, String)]) -> String {
    t.iter().map(|(k, n)| format!("{k}={n}")).collect::<Vec<_>>().join(", ")
}

/// A hex number with a label. True when a valid number was typed.
pub(super) fn hex(ui: &mut Ui, label: &str, v: &mut u32) -> bool {
    ui.horizontal(|ui| {
        let typed = live_text(ui, label, &format!("{v:X}"), W);
        ui.label(label);
        match typed.and_then(|t| u32::from_str_radix(t.trim().trim_start_matches("0x"), 16).ok()) {
            Some(x) => {
                *v = x;
                true
            }
            None => false,
        }
    })
    .inner
}

fn section(ui: &mut Ui, name: &str, body: impl FnOnce(&mut Ui) -> bool) -> bool {
    egui::CollapsingHeader::new(name).id_salt(("mbf_sec", name)).default_open(true).show(ui, body).body_returned.unwrap_or(false)
}

fn mode(ui: &mut Ui, d: &mut Definition) -> bool {
    let mut ch = text(ui, "Name", &mut d.name, WIDE);
    ch |= text(ui, "Id (file name)", &mut d.id, WIDE);
    ch |= text(ui, "Description", &mut d.description, WIDE);
    ch |= num(ui, "Frequency (MHz)", &mut d.freq_mhz, 0.001);
    ch | num(ui, "Sample rate (Hz)", &mut d.sample_rate, 100.0)
}

fn modulation(ui: &mut Ui, d: &mut Definition) -> bool {
    const MODS: [(Mod, &str); 6] =
        [(Mod::Ook, "OOK"), (Mod::Ask, "ASK"), (Mod::Fsk, "FSK"), (Mod::Gfsk, "GFSK"), (Mod::Gmsk, "GMSK"), (Mod::Psk, "PSK")];
    let mut ch = combo(ui, "Type", &mut d.modulation, &MODS);
    if matches!(d.modulation, Mod::Fsk | Mod::Gfsk | Mod::Psk | Mod::Ask) {
        let mut order = if d.order >= 8 { 8 } else if d.order >= 4 { 4 } else { 2 };
        if combo(ui, "Levels", &mut order, &[(2, "2"), (4, "4"), (8, "8")]) {
            d.order = order;
            ch = true;
        }
    }
    ch |= ui
        .scope(|ui| num(ui, "Symbol rate (Bd)", &mut d.symbol_rate, 10.0))
        .response
        .on_hover_text("Symbols on the air in one second. With Manchester and the other line codes, this counts the chips.")
        .changed();
    if matches!(d.modulation, Mod::Fsk | Mod::Gfsk) {
        ch |= num(ui, "Deviation (Hz, 0 = symbol rate / 2)", &mut d.deviation_hz, 10.0);
    }
    if matches!(d.modulation, Mod::Gfsk | Mod::Gmsk) {
        ch |= num(ui, "Gaussian BT", &mut d.bt, 0.01);
    }
    if d.modulation == Mod::Psk {
        ch |= ui.checkbox(&mut d.differential, "Differential (DPSK)").changed();
    }
    if d.levels() > 2 {
        ch |= ui.checkbox(&mut d.gray, "Gray-coded symbols").changed();
    }
    ch |= num(ui, "Offset from the tuned frequency (Hz)", &mut d.offset_hz, 10.0);
    ch |= num(ui, "Filter bandwidth (Hz, 0 = automatic)", &mut d.bandwidth_hz, 100.0);
    let mut p = d.pulse_shape();
    if combo(ui, "Pulse shape", &mut p, &[(Pulse::None, "none"), (Pulse::Rrc, "rrc"), (Pulse::Rc, "rc"), (Pulse::Gaussian, "gaussian")]) {
        d.pulse = p;
        d.pulse_set = true;
        ch = true;
    }
    if matches!(p, Pulse::Rrc | Pulse::Rc) {
        ch |= num(ui, "Roll-off", &mut d.rolloff, 0.01);
    }
    ch
}

fn bits(ui: &mut Ui, d: &mut Definition, keep_cycle_min: &mut bool) -> bool {
    const LINES: [(Line, &str); 8] = [
        (Line::Nrz, "NRZ"),
        (Line::Nrzi, "NRZI"),
        (Line::Manchester, "Manchester"),
        (Line::ManchesterThomas, "Manchester-Thomas"),
        (Line::DiffManchester, "Differential-Manchester"),
        (Line::Miller, "Miller"),
        (Line::B4b5, "4b5b"),
        (Line::B8b10, "8b10b"),
    ];
    let mut ch = combo(ui, "Line code", &mut d.line, &LINES);
    if d.line == Line::Nrzi {
        let mut m = d.nrzi_toggle_on == 1;
        if ui.checkbox(&mut m, "A 1 changes the level (NRZ-M)").changed() {
            d.nrzi_toggle_on = u8::from(m);
            ch = true;
        }
    }
    ch |= combo(ui, "Polarity", &mut d.polarity, &[(Polarity::Normal, "normal"), (Polarity::Inverted, "inverted"), (Polarity::Auto, "auto")]);
    ch |= combo(ui, "Bit order", &mut d.lsb_first, &[(false, "MSB first"), (true, "LSB first")]);
    ch |= pattern(ui, "Preamble", &mut d.preamble, true);
    ch |= pattern(ui, "Sync word", &mut d.sync, false);
    ch |= int(ui, "Sync bit errors allowed", &mut d.sync_max_errors, 0..=16);
    let mut wk = d.walsh_k;
    if int(ui, "Walsh coding k (0 = off, 2 to 6)", &mut wk, 0..=6) {
        d.walsh_k = if wk < 2 { 0 } else { wk };
        ch = true;
    }
    ui.horizontal(|ui| {
        ch |= ui
            .add_sized([W, 18.0], DragValue::new(&mut d.cycle_symbols).range(0..=1_000_000))
            .on_hover_text("A frame repeats each N symbols with the sync word at the start. The receiver keeps sync across cycles.")
            .changed();
        ui.label("Cycle length (symbols, 0 = off)");
        if ui.small_button("Minimum").on_hover_text("Sets the shortest cycle that holds the sync word and the longest frame").clicked() {
            let mn = min_cycle_symbols(d);
            if mn > 0 {
                d.cycle_symbols = mn;
                ch = true;
            }
        }
        ui.checkbox(keep_cycle_min, "Keep at minimum")
            .on_hover_text("While this is on, each change to the signal sets the cycle length back to the shortest one that fits");
    });
    if d.cycle_symbols > 0 {
        ch |= int(ui, "Cycles it may miss", &mut d.flywheel_misses, 0..=100);
    }
    ch |= combo(
        ui,
        "Scrambler",
        &mut d.scrambler,
        &[(Scrambler::None, "none"), (Scrambler::Additive, "additive"), (Scrambler::Multiplicative, "multiplicative")],
    );
    if d.scrambler != Scrambler::None {
        ui.horizontal(|ui| {
            let cur = d.taps.iter().map(u32::to_string).collect::<Vec<_>>().join(",");
            if let Some(t) = live_text(ui, "taps", &cur, W) {
                d.taps = parse_taps(&t);
                ch = true;
            }
            ui.label("Taps (e.g. 9,5)");
        });
        ch |= hex(ui, "Seed (hex)", &mut d.seed);
    }
    ch
}

/// The whole form. True when the definition changed.
pub(super) fn form(ui: &mut Ui, d: &mut Definition, keep_cycle_min: &mut bool) -> bool {
    let mut ch = section(ui, "Mode", |ui| mode(ui, d));
    ch |= section(ui, "Modulation", |ui| modulation(ui, d));
    ch |= section(ui, "Bits", |ui| bits(ui, d, keep_cycle_min));
    ch |= section(ui, "Frame", |ui| super::modebuilder_form_frame::frame(ui, d));
    ch |= section(ui, "Check value", |ui| super::modebuilder_form_frame::check_value(ui, d));
    ch |= section(ui, "Fields", |ui| super::modebuilder_form_frame::fields(ui, d));
    ch |= section(ui, "Display", |ui| super::modebuilder_form_frame::display(ui, d));
    if ch && *keep_cycle_min && d.cycle_symbols > 0 {
        let mn = min_cycle_symbols(d);
        if mn > 0 {
            d.cycle_symbols = mn;
        }
    }
    ch
}
