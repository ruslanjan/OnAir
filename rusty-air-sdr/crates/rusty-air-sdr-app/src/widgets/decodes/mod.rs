// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The decode table: a bounded log (oldest rows drop first), a text filter,
//! the detail view of the selected row and the JSON-lines export.

use crate::format::{iso_utc, time_of_day_utc, unix_seconds};
use egui::{Align2, Color32, FontId, Rect, Sense, TextStyle, Ui, pos2, vec2};
use rusty_air_sdr_core::Decode;
use serde_json::{Map, Value, json};
use std::collections::VecDeque;
use std::io::Write;

#[cfg(test)]
mod tests;

/// Most rows the table keeps.
pub const MAX_ROWS: usize = 5000;

/// One row of the table. `id` stays the same while the row lives, so the
/// selection survives rows dropping off the front.
#[derive(Debug, Clone)]
pub struct DecodeRow {
    pub id: u64,
    pub decode: Decode,
    pub time: String,
    /// Lower-case text that the filter searches.
    search: String,
}

#[derive(Debug)]
pub struct DecodeLog {
    rows: VecDeque<DecodeRow>,
    cap: usize,
    next_id: u64,
    /// Rows dropped because the log was full.
    pub dropped: u64,
    /// Changes whenever the rows change (for caches).
    version: u64,
}

impl DecodeLog {
    pub fn new(cap: usize) -> Self {
        DecodeLog {
            rows: VecDeque::new(),
            cap: cap.max(1),
            next_id: 1,
            dropped: 0,
            version: 0,
        }
    }

    pub fn push(&mut self, decode: Decode) {
        if self.rows.len() == self.cap {
            self.rows.pop_front();
            self.dropped += 1;
        }
        let mut search = format!(
            "{} {}",
            rusty_air_sdr_modes::registry::name(decode.mode),
            decode.summary
        );
        for (k, v) in &decode.fields {
            search.push(' ');
            search.push_str(k);
            search.push('=');
            search.push_str(v);
        }
        let row = DecodeRow {
            id: self.next_id,
            time: time_of_day_utc(decode.time),
            search: search.to_lowercase(),
            decode,
        };
        self.next_id += 1;
        self.rows.push_back(row);
        self.version += 1;
    }

    pub fn extend(&mut self, decodes: impl IntoIterator<Item = Decode>) {
        for d in decodes {
            self.push(d);
        }
    }

    pub fn clear(&mut self) {
        self.rows.clear();
        self.dropped = 0;
        self.version += 1;
    }

    pub fn len(&self) -> usize {
        self.rows.len()
    }

    pub fn is_empty(&self) -> bool {
        self.rows.is_empty()
    }

    pub fn version(&self) -> u64 {
        self.version
    }

    pub fn row(&self, index: usize) -> Option<&DecodeRow> {
        self.rows.get(index)
    }

    pub fn find(&self, id: u64) -> Option<&DecodeRow> {
        // ids grow with the index, so a binary search works
        let i = self.rows.binary_search_by_key(&id, |r| r.id).ok()?;
        self.rows.get(i)
    }

    /// Indices of the rows that match `filter`, oldest first.
    pub fn filtered(&self, filter: &str) -> Vec<usize> {
        let tokens = filter_tokens(filter);
        (0..self.rows.len())
            .filter(|&i| matches(&self.rows[i].search, &tokens))
            .collect()
    }
}

/// Split a filter into lower-case words; every word must match.
pub fn filter_tokens(filter: &str) -> Vec<String> {
    filter.split_whitespace().map(str::to_lowercase).collect()
}

pub fn matches(search: &str, tokens: &[String]) -> bool {
    tokens.iter().all(|t| search.contains(t.as_str()))
}

/// One decode as a JSON object (one line of the export).
pub fn to_json(d: &Decode) -> Value {
    let fields: Map<String, Value> = d
        .fields
        .iter()
        .map(|(k, v)| (k.clone(), Value::String(v.clone())))
        .collect();
    let mut o = json!({
        "time": iso_utc(d.time),
        "unix": unix_seconds(d.time),
        "mode": rusty_air_sdr_modes::registry::name(d.mode),
        "summary": d.summary,
        "fields": fields,
    });
    if let Some((lat, lon)) = d.position {
        o["position"] = json!({ "lat": lat, "lon": lon });
    }
    o
}

/// Write rows as JSON lines. Returns the count written.
pub fn write_json_lines<'a>(
    out: &mut impl Write,
    rows: impl IntoIterator<Item = &'a Decode>,
) -> std::io::Result<usize> {
    let mut n = 0;
    for d in rows {
        serde_json::to_writer(&mut *out, &to_json(d))?;
        out.write_all(b"\n")?;
        n += 1;
    }
    Ok(n)
}

/// The panel state: the log, the filter and the selection.
pub struct DecodePanel {
    pub log: DecodeLog,
    pub filter: String,
    pub selected: Option<u64>,
    /// (filter, log version) -> matching indices.
    cache: Option<(String, u64, Vec<usize>)>,
    /// Last export result, shown under the buttons.
    pub message: Option<(String, bool)>,
}

impl Default for DecodePanel {
    fn default() -> Self {
        DecodePanel {
            log: DecodeLog::new(MAX_ROWS),
            filter: String::new(),
            selected: None,
            cache: None,
            message: None,
        }
    }
}

impl DecodePanel {
    fn visible(&mut self) -> &[usize] {
        let fresh =
            matches!(&self.cache, Some((f, v, _)) if *f == self.filter && *v == self.log.version());
        if !fresh {
            self.cache = Some((
                self.filter.clone(),
                self.log.version(),
                self.log.filtered(&self.filter),
            ));
        }
        self.cache.as_ref().map(|c| c.2.as_slice()).unwrap_or(&[])
    }

    pub fn export(&mut self) {
        let Some(path) = crate::filedlg::FileDialog::new()
            .set_title("Export decodes")
            .set_file_name("rusty-air-sdr-decodes.jsonl")
            .add_filter("JSON lines", &["jsonl", "json"])
            .save_file()
        else {
            return;
        };
        let idx = self.visible().to_vec();
        let result = std::fs::File::create(&path).and_then(|f| {
            let mut w = std::io::BufWriter::new(f);
            let n = write_json_lines(
                &mut w,
                idx.iter()
                    .filter_map(|&i| self.log.row(i))
                    .map(|r| &r.decode),
            )?;
            w.flush()?;
            Ok(n)
        });
        self.message = Some(match result {
            Ok(n) => (format!("Exported {n} rows to {}", path.display()), false),
            Err(e) => (format!("Export failed: {e}"), true),
        });
    }

    pub fn ui(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            ui.heading("Decodes");
            ui.label(format!("{}", self.log.len()));
        });
        ui.horizontal(|ui| {
            ui.add(
                egui::TextEdit::singleline(&mut self.filter)
                    .id_salt("decode-filter")
                    .hint_text("filter")
                    .desired_width(ui.available_width() - 120.0),
            );
            if ui.add_enabled(!self.log.is_empty(), egui::Button::new("Clear")).clicked() {
                self.log.clear();
                self.selected = None;
                self.message = None;
            }
            if ui
                .add_enabled(!self.log.is_empty(), egui::Button::new("Export"))
                .on_hover_text("Save the shown rows as JSON lines")
                .clicked()
            {
                self.export();
            }
        });
        if let Some((m, err)) = &self.message {
            let c = if *err {
                ui.visuals().error_fg_color
            } else {
                ui.visuals().weak_text_color()
            };
            ui.colored_label(c, m);
        }
        ui.separator();

        let detail_h = if self.selected.is_some() {
            (ui.available_height() * 0.4).max(120.0)
        } else {
            0.0
        };
        let table_h = (ui.available_height() - detail_h).max(60.0);
        let selected = self.selected;
        let mut clicked = None;
        {
            let idx = self.visible().to_vec();
            let log = &self.log;
            ui.allocate_ui(vec2(ui.available_width(), table_h), |ui| {
                table(ui, log, &idx, selected, &mut clicked)
            });
        }
        if let Some(id) = clicked {
            self.selected = if self.selected == Some(id) {
                None
            } else {
                Some(id)
            };
        }

        if let Some(id) = self.selected {
            ui.separator();
            match self.log.find(id) {
                Some(row) => details(ui, row),
                None => {
                    ui.weak("The selected row has dropped off the log.");
                }
            }
        }
    }
}

const COL_TIME: f32 = 92.0;
const COL_MODE: f32 = 100.0;

fn table(
    ui: &mut Ui,
    log: &DecodeLog,
    idx: &[usize],
    selected: Option<u64>,
    clicked: &mut Option<u64>,
) {
    let font = TextStyle::Monospace.resolve(ui.style());
    let row_h = ui.text_style_height(&TextStyle::Monospace) + 4.0;
    let header = ui.visuals().strong_text_color();
    let text = ui.visuals().text_color();
    let weak = ui.visuals().weak_text_color();
    let dark = ui.visuals().dark_mode;

    let (hrect, _) = ui.allocate_exact_size(vec2(ui.available_width(), row_h), Sense::hover());
    let p = ui.painter();
    for (x, t) in [
        (0.0, "time (UTC)"),
        (COL_TIME, "mode"),
        (COL_TIME + COL_MODE, "summary"),
    ] {
        p.text(
            pos2(hrect.left() + x + 2.0, hrect.center().y),
            Align2::LEFT_CENTER,
            t,
            font.clone(),
            header,
        );
    }

    if idx.is_empty() {
        ui.weak(if log.is_empty() {
            "No decodes yet."
        } else {
            "No row matches the filter."
        });
        return;
    }
    let n = idx.len();
    let spacing = ui.spacing().item_spacing.y;
    ui.spacing_mut().item_spacing.y = 0.0;
    egui::ScrollArea::vertical()
        .id_salt("decode-table")
        .auto_shrink([false, false])
        .show_rows(ui, row_h, n, |ui, range| {
            for k in range {
                // newest first
                let Some(row) = log.row(idx[n - 1 - k]) else {
                    continue;
                };
                let (rect, _) =
                    ui.allocate_exact_size(vec2(ui.available_width(), row_h), Sense::hover());
                let resp = ui.interact(
                    rect,
                    ui.make_persistent_id(("decode-row", row.id)),
                    Sense::click(),
                );
                let p = ui.painter_at(rect);
                if selected == Some(row.id) {
                    p.rect_filled(rect, 2.0, ui.visuals().selection.bg_fill);
                } else if resp.hovered() {
                    p.rect_filled(rect, 2.0, ui.visuals().widgets.hovered.weak_bg_fill);
                } else if k % 2 == 1 {
                    p.rect_filled(rect, 0.0, ui.visuals().faint_bg_color);
                }
                cell(&p, rect, 0.0, COL_TIME, &row.time, &font, weak);
                cell(
                    &p,
                    rect,
                    COL_TIME,
                    COL_MODE,
                    rusty_air_sdr_modes::registry::name(row.decode.mode),
                    &font,
                    mode_color(row.decode.mode, dark),
                );
                cell(
                    &p,
                    rect,
                    COL_TIME + COL_MODE,
                    rect.width(),
                    &row.decode.summary,
                    &font,
                    text,
                );
                if resp.clicked() {
                    *clicked = Some(row.id);
                }
            }
        });
    ui.spacing_mut().item_spacing.y = spacing;
}

fn cell(p: &egui::Painter, row: Rect, x: f32, w: f32, t: &str, font: &FontId, c: Color32) {
    let r = Rect::from_min_size(pos2(row.left() + x, row.top()), vec2(w - 4.0, row.height()));
    p.with_clip_rect(r).text(
        pos2(r.left() + 2.0, r.center().y),
        Align2::LEFT_CENTER,
        t,
        font.clone(),
        c,
    );
}

/// The accent of each group of the mode list, in `rusty_air_sdr_core::GROUPS` order
/// (`kGroupCols` of the C++ app's `app/ui/mode_table.cpp`).
const GROUP_COLORS: [(u8, u8, u8); 36] = [
    (95, 196, 221),
    (115, 201, 163),
    (152, 179, 245),
    (135, 176, 237),
    (237, 155, 151),
    (170, 181, 251),
    (119, 189, 238),
    (207, 160, 222),
    (203, 170, 237),
    (209, 151, 205),
    (231, 161, 205),
    (182, 168, 239),
    (163, 166, 236),
    (200, 170, 239),
    (201, 157, 221),
    (149, 196, 133),
    (236, 157, 136),
    (180, 187, 111),
    (99, 200, 194),
    (99, 194, 175),
    (104, 205, 212),
    (118, 203, 172),
    (96, 193, 213),
    (226, 154, 196),
    (226, 162, 214),
    (225, 147, 177),
    (236, 153, 166),
    (204, 177, 116),
    (205, 167, 112),
    (201, 187, 123),
    (175, 181, 188),
    (168, 175, 181),
    (182, 187, 195),
    (169, 178, 219),
    (233, 163, 101),
    (147, 191, 179),
];

/// The colour of a group heading, darker on the light theme.
pub fn group_color(group: &str, dark: bool) -> Color32 {
    let i = rusty_air_sdr_modes::registry::group_index(group);
    let (r, g, b) = GROUP_COLORS.get(i).copied().unwrap_or((170, 170, 170));
    if dark {
        Color32::from_rgb(r, g, b)
    } else {
        Color32::from_rgb(r / 2, g / 2, b / 2)
    }
}

/// A colour per mode: the colour of its group (like the C++ app's mode list).
pub fn mode_color(m: rusty_air_sdr_core::ModeId, dark: bool) -> Color32 {
    group_color(rusty_air_sdr_modes::registry::info(m).map_or("", |i| i.group), dark)
}

fn details(ui: &mut Ui, row: &DecodeRow) {
    let d = &row.decode;
    egui::ScrollArea::vertical()
        .id_salt("decode-details")
        .auto_shrink([false, false])
        .show(ui, |ui| {
            ui.label(egui::RichText::new(&d.summary).strong());
            egui::Grid::new(("decode-fields", row.id))
                .num_columns(2)
                .striped(true)
                .show(ui, |ui| {
                    ui.weak("time");
                    ui.monospace(iso_utc(d.time));
                    ui.end_row();
                    ui.weak("mode");
                    ui.label(rusty_air_sdr_modes::registry::name(d.mode));
                    ui.end_row();
                    if let Some((lat, lon)) = d.position {
                        ui.weak("position");
                        ui.monospace(format!("{lat:.5}, {lon:.5}"));
                        ui.end_row();
                    }
                    for (k, v) in &d.fields {
                        ui.weak(k);
                        ui.add(egui::Label::new(egui::RichText::new(v).monospace()).wrap());
                        ui.end_row();
                    }
                });
        });
}
