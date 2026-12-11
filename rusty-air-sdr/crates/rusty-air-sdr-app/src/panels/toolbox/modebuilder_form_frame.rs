// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The frame, check value, fields and display parts of the Mode Builder
//! form (port of the second half of `formView` of
//! `app/panels/modebuilder_ui.cpp`).

use super::modebuilder_form::{W, WIDE, combo, hex, int, live_text, num, parse_table, pattern, table_text, text};
use egui::{DragValue, Ui};
use rusty_air_sdr_mode_modebuilder::def::{
    CrcKind, Definition, DisplayRule, Fec, Field, FieldType, LenMode, PayloadKind, crc_preset, crc_preset_names,
};

/// The Hamming codes: (n, k, extended).
const HAMMING: [(usize, usize, bool); 5] = [(7, 4, false), (15, 11, false), (31, 26, false), (8, 4, true), (16, 11, true)];

fn fec(ui: &mut Ui, d: &mut Definition) -> bool {
    const FECS: [(Fec, &str); 5] = [
        (Fec::None, "none"),
        (Fec::Repetition, "repetition"),
        (Fec::Hamming, "Hamming"),
        (Fec::Convolutional, "convolutional"),
        (Fec::ReedSolomon, "Reed-Solomon"),
    ];
    let mut ch = combo(ui, "FEC", &mut d.fec, &FECS);
    match d.fec {
        Fec::None => {}
        Fec::Repetition => ch |= int(ui, "Repeats", &mut d.rep_n, 2..=15),
        Fec::Hamming => {
            let mut code = HAMMING.iter().position(|c| c.0 == d.ham_n && c.1 == d.ham_k).unwrap_or(0);
            if combo(ui, "Code", &mut code, &[(0, "7,4"), (1, "15,11"), (2, "31,26"), (3, "8,4"), (4, "16,11")]) {
                (d.ham_n, d.ham_k, d.ham_extended) = HAMMING[code];
                ch = true;
            }
        }
        Fec::Convolutional => {
            ch |= int(ui, "Constraint length K", &mut d.conv_k, 3..=9);
            ui.horizontal(|ui| {
                let cur = d.conv_polys.iter().map(|g| format!("0{g:o}")).collect::<Vec<_>>().join(",");
                if let Some(t) = live_text(ui, "polys", &cur, W) {
                    let g: Vec<u32> = t.split(',').filter_map(|x| u32::from_str_radix(x.trim(), 8).ok()).filter(|x| *x != 0).collect();
                    if g.len() == 2 || g.len() == 3 {
                        d.conv_polys = g;
                        ch = true;
                    }
                }
                ui.label("Polynomials (octal, e.g. 0171,0133)");
            });
            ch |= ui.checkbox(&mut d.conv_tail, "Tail bits").changed();
        }
        Fec::ReedSolomon => {
            ch |= int(ui, "n", &mut d.rs_n, 3..=255);
            ch |= int(ui, "k", &mut d.rs_k, 1..=253);
            ch |= int(ui, "Symbol bits", &mut d.rs_m, 3..=8);
            ch |= hex(ui, "Field polynomial (hex)", &mut d.rs_poly);
            ch |= int(ui, "First root", &mut d.rs_fcr, 0..=255);
            ch |= int(ui, "Root spacing", &mut d.rs_prim, 1..=255);
        }
    }
    ch |= int(ui, "Interleaver rows", &mut d.il_rows, 0..=1024);
    ch | int(ui, "Interleaver columns", &mut d.il_cols, 0..=1024)
}

pub(super) fn frame(ui: &mut Ui, d: &mut Definition) -> bool {
    const MODES: [(LenMode, &str); 3] = [(LenMode::Fixed, "fixed length"), (LenMode::LengthField, "length field"), (LenMode::EndFlag, "end flag")];
    let mut ch = combo(ui, "Length", &mut d.len_mode, &MODES);
    match d.len_mode {
        LenMode::Fixed => ch |= int(ui, "Bytes", &mut d.fixed_bytes, 1..=4096),
        LenMode::LengthField => {
            ch |= int(ui, "Field offset (bits)", &mut d.len_offset_bits, 0..=4096);
            ch |= int(ui, "Field width (bits)", &mut d.len_width_bits, 1..=16);
            ch |= num(ui, "Multiplier", &mut d.len_multiplier, 0.1);
            ch |= int(ui, "Adjust (bytes)", &mut d.len_adjust, -4096..=4096);
        }
        LenMode::EndFlag => {
            ch |= pattern(ui, "End flag", &mut d.flag, false);
            ch |= ui.checkbox(&mut d.bit_stuffing, "HDLC bit stuffing").changed();
        }
    }
    if d.len_mode != LenMode::Fixed {
        ch |= int(ui, "Shortest (bytes)", &mut d.min_bytes, 1..=4096);
        ch |= int(ui, "Longest (bytes)", &mut d.max_bytes, 1..=4096);
    }
    const PAYLOADS: [(PayloadKind, &str); 3] = [(PayloadKind::None, "none (random)"), (PayloadKind::Text, "text"), (PayloadKind::Hex, "hex")];
    ch |= combo(ui, "Payload", &mut d.payload_kind, &PAYLOADS);
    if d.payload_kind != PayloadKind::None {
        ch |= text(ui, "Payload data", &mut d.payload_data, WIDE);
        ch |= int(ui, "Payload offset (bytes)", &mut d.payload_offset, 0..=4096);
    }
    ch | fec(ui, d)
}

/// The name of the check value model in the list.
fn crc_name(d: &Definition) -> String {
    match d.crc_kind {
        CrcKind::None => "none".into(),
        CrcKind::Sum8 => "SUM8".into(),
        CrcKind::Xor8 => "XOR8".into(),
        CrcKind::Crc if d.crc.name.is_empty() => "custom".into(),
        CrcKind::Crc => d.crc.name.clone(),
    }
}

/// Set the check value model from its name in the list.
pub(super) fn set_crc(d: &mut Definition, name: &str) {
    match name {
        "none" => d.crc_kind = CrcKind::None,
        "SUM8" => d.crc_kind = CrcKind::Sum8,
        "XOR8" => d.crc_kind = CrcKind::Xor8,
        "custom" => {
            d.crc_kind = CrcKind::Crc;
            d.crc.name.clear();
        }
        n => {
            if let Some(m) = crc_preset(n) {
                d.crc_kind = CrcKind::Crc;
                d.crc = m;
            }
        }
    }
}

pub(super) fn check_value(ui: &mut Ui, d: &mut Definition) -> bool {
    let mut ch = false;
    let cur = crc_name(d);
    ui.horizontal(|ui| {
        egui::ComboBox::from_id_salt("mbf_crc").width(W * 1.4).selected_text(&cur).show_ui(ui, |ui| {
            let presets = crc_preset_names();
            let names = ["none"].into_iter().chain(presets.iter().copied().filter(|n| !matches!(*n, "SUM8" | "XOR8")));
            for n in names.chain(["SUM8", "XOR8", "custom"]) {
                if ui.selectable_label(n == cur, n).clicked() {
                    set_crc(d, n);
                    ch = true;
                }
            }
        });
        ui.label("Model");
    });
    if d.crc_kind == CrcKind::Crc {
        let mut model = false;
        model |= int(ui, "Width (bits)", &mut d.crc.width, 1..=32);
        model |= hex(ui, "Polynomial (hex)", &mut d.crc.poly);
        model |= hex(ui, "Init (hex)", &mut d.crc.init);
        model |= hex(ui, "XOR out (hex)", &mut d.crc.xorout);
        ui.horizontal(|ui| {
            model |= ui.checkbox(&mut d.crc.refin, "Reflect in").changed();
            model |= ui.checkbox(&mut d.crc.refout, "Reflect out").changed();
        });
        if model {
            // a changed model is not the named model
            d.crc.name.clear();
            ch = true;
        }
    }
    if d.crc_kind != CrcKind::None {
        ch |= int(ui, "First byte covered", &mut d.crc_from, 0..=4096);
        ch |= combo(ui, "Byte order", &mut d.crc_little, &[(false, "big endian"), (true, "little endian")]);
        ch |= ui.checkbox(&mut d.show_bad_frames, "List frames with a wrong check value").changed();
    }
    ch
}

/// A new field after the last one.
pub(super) fn new_field(d: &Definition) -> Field {
    Field {
        name: format!("field{}", d.fields.len() + 1),
        offset_bits: d.fields.iter().map(|g| g.offset_bits + g.width_bits).max().unwrap_or(0),
        width_bits: 8,
        ty: FieldType::Uint,
        little: false,
        scale: 1.0,
        offset: 0.0,
        units: String::new(),
        format: String::new(),
        enum_table: Vec::new(),
        flags: Vec::new(),
    }
}

fn field_row(ui: &mut Ui, i: usize, f: &mut Field) -> (bool, bool) {
    let mut ch = ui.add(egui::TextEdit::singleline(&mut f.name).desired_width(110.0)).changed();
    ch |= ui.add(DragValue::new(&mut f.offset_bits).range(0..=65535)).changed();
    ch |= ui.add(DragValue::new(&mut f.width_bits).range(1..=4096)).changed();
    let before = f.ty;
    egui::ComboBox::from_id_salt(("mbf_ft", i)).width(80.0).selected_text(f.ty.name()).show_ui(ui, |ui| {
        for t in FieldType::ALL {
            ui.selectable_value(&mut f.ty, t, t.name());
        }
    });
    ch |= f.ty != before;
    ch |= ui.add(DragValue::new(&mut f.scale).speed(0.001).max_decimals(6)).changed();
    ch |= ui.add(DragValue::new(&mut f.offset).speed(0.1).max_decimals(6)).changed();
    ch |= ui.add(egui::TextEdit::singleline(&mut f.units).desired_width(50.0)).changed();
    match f.ty {
        FieldType::Enum => {
            if let Some(t) = live_text(ui, ("enum", i), &table_text(&f.enum_table), 200.0) {
                f.enum_table = parse_table(&t);
                ch = true;
            }
        }
        FieldType::Bitflags => {
            if let Some(t) = live_text(ui, ("flags", i), &table_text(&f.flags), 200.0) {
                f.flags = parse_table(&t).into_iter().filter_map(|(k, n)| Some((u32::try_from(k).ok()?, n))).collect();
                ch = true;
            }
        }
        _ => ch |= ui.add(egui::TextEdit::singleline(&mut f.format).desired_width(60.0).hint_text("%.2f")).changed(),
    }
    (ch, ui.small_button("x").on_hover_text("Remove this field").clicked())
}

pub(super) fn fields(ui: &mut Ui, d: &mut Definition) -> bool {
    let (mut ch, mut remove) = (false, None);
    egui::ScrollArea::horizontal().id_salt("mbf_fields").show(ui, |ui| {
        egui::Grid::new("mbf_fields_g").striped(true).num_columns(9).show(ui, |ui| {
            for h in ["Name", "Offset", "Width", "Type", "Scale", "Add", "Units", "Names (0=off, 1=on) or format", ""] {
                ui.strong(h);
            }
            ui.end_row();
            for (i, f) in d.fields.iter_mut().enumerate() {
                let (c, rm) = field_row(ui, i, f);
                ch |= c;
                if rm {
                    remove = Some(i);
                }
                ui.end_row();
            }
        });
    });
    if let Some(i) = remove {
        d.fields.remove(i);
        ch = true;
    }
    if ui.button("Add a field").clicked() && d.fields.len() < 256 {
        d.fields.push(new_field(d));
        ch = true;
    }
    ui.weak("Offsets count bits from the first bit after the sync word (after FEC and descrambling).");
    ch
}

pub(super) fn display(ui: &mut Ui, d: &mut Definition) -> bool {
    if d.display.is_empty() {
        d.display.push(DisplayRule { when_field: String::new(), equals: 0.0, tmpl: String::new() });
    }
    let mut ch = false;
    for r in &mut d.display {
        ui.horizontal(|ui| {
            if !r.when_field.is_empty() {
                ui.weak(format!("when {} = {}:", r.when_field, r.equals));
            }
            ch |= ui.add(egui::TextEdit::singleline(&mut r.tmpl).desired_width(f32::INFINITY)).changed();
        });
    }
    ui.weak("{name} is the value of a field, {name.units} its units, {name.raw} the raw number; {_crc}, {_len}, {_hex}.");
    ch
}
