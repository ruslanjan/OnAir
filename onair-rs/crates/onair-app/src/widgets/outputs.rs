// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The tabs beside the decode table for what a receiver makes besides
//! decodes: its settings (`Snapshot::params`), running text, images and
//! tables. Every widget id comes from (mode id, key), never from a label.

use egui::{ColorImage, RichText, TextureHandle, TextureOptions, Ui};
use onair_core::{ImageOut, ModeId, Param, ParamKind, TableOut, TextOut};
use std::collections::HashMap;
use std::hash::Hash;
use std::sync::Arc;

/// Most text kept per channel (bytes); the oldest text goes first.
pub const TEXT_CAP: usize = 200 * 1024;
/// Most text channels kept; the oldest channel goes first.
pub const MAX_CHANNELS: usize = 32;

// ---------------------------------------------------------------- settings

/// The settings tab. Shows the values the engine reports; an edit is kept
/// here until the engine reports a new value.
#[derive(Default)]
pub struct ParamsPanel {
    mode: Option<ModeId>,
    /// The value last seen in the snapshot, per key.
    seen: HashMap<String, String>,
    /// The value in the widget, per key.
    local: HashMap<String, String>,
}

impl ParamsPanel {
    /// Draw the settings of `mode`. Returns the settings the user changed
    /// this frame, as (key, value).
    /// With `limit`, only the first settings are shown (the Simple view).
    pub fn ui(
        &mut self,
        ui: &mut Ui,
        mode: ModeId,
        params: &[Param],
        limit: Option<usize>,
    ) -> Vec<(String, String)> {
        if self.mode != Some(mode) {
            self.mode = Some(mode);
            self.seen.clear();
            self.local.clear();
        }
        let mut changed = Vec::new();
        if params.is_empty() {
            ui.weak("This mode has no settings.");
            return changed;
        }
        egui::ScrollArea::vertical()
            .id_salt("params-scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                egui::Grid::new(("params", mode.0))
                    .num_columns(2)
                    .striped(true)
                    .show(ui, |ui| {
                        let shown = limit.unwrap_or(params.len()).min(params.len());
                        for p in &params[..shown] {
                            if self.seen.get(&p.key) != Some(&p.value) {
                                self.seen.insert(p.key.clone(), p.value.clone());
                                self.local.insert(p.key.clone(), p.value.clone());
                            }
                            let value = self
                                .local
                                .entry(p.key.clone())
                                .or_insert_with(|| p.value.clone());
                            ui.label(&p.label).on_hover_text(&p.key);
                            let salt = ("param", mode.0, p.key.as_str());
                            if param_widget(ui, salt, &p.kind, value) {
                                changed.push((p.key.clone(), value.clone()));
                            }
                            ui.end_row();
                        }
                    });
                if let Some(l) = limit
                    && params.len() > l
                {
                    ui.weak(format!(
                        "{} more settings in the Advanced view.",
                        params.len() - l
                    ));
                }
            });
        changed
    }
}

/// A slider suits a number with this span; a wider one gets a drag value.
fn slider_span(min: f64, max: f64) -> bool {
    min.is_finite() && max.is_finite() && max > min && max - min <= 1e6
}

/// The tables as CSV text: one block per table, the title first.
pub fn tables_csv(tables: &[Arc<TableOut>]) -> String {
    fn cell(t: &str) -> String {
        if t.contains([',', '"', '\n', '\r']) {
            format!("\"{}\"", t.replace('"', "\"\""))
        } else {
            t.to_owned()
        }
    }
    let mut out = String::new();
    for t in tables {
        if !out.is_empty() {
            out.push('\n');
        }
        out.push_str(&cell(&t.title));
        out.push('\n');
        let row = |r: &[String]| r.iter().map(|c| cell(c)).collect::<Vec<_>>().join(",");
        out.push_str(&row(&t.columns));
        out.push('\n');
        for r in &t.rows {
            out.push_str(&row(r));
            out.push('\n');
        }
    }
    out
}

/// One typed widget. Returns true when the value is to be sent.
fn param_widget(
    ui: &mut Ui,
    id: impl Hash + Copy + std::fmt::Debug,
    kind: &ParamKind,
    value: &mut String,
) -> bool {
    match kind {
        ParamKind::Bool => {
            let mut b = value == "true";
            let r = ui.push_id(id, |ui| ui.checkbox(&mut b, "")).inner;
            if r.changed() {
                *value = b.to_string();
                return true;
            }
            false
        }
        ParamKind::Int { min, max } => {
            let mut v: i64 = value.trim().parse().unwrap_or(*min);
            let r = ui
                .push_id(id, |ui| {
                    if slider_span(*min as f64, *max as f64) {
                        ui.add(egui::Slider::new(&mut v, *min..=*max))
                    } else {
                        ui.add(egui::DragValue::new(&mut v).range(*min..=*max))
                    }
                })
                .inner;
            if r.changed() {
                *value = v.to_string();
            }
            (r.changed() && !r.dragged()) || r.drag_stopped()
        }
        ParamKind::Float { min, max } => {
            let mut v: f64 = value.trim().parse().unwrap_or(*min);
            let speed = ((max - min).abs() / 500.0).clamp(1e-6, 1e6);
            let r = ui
                .push_id(id, |ui| {
                    if slider_span(*min, *max) {
                        ui.add(egui::Slider::new(&mut v, *min..=*max))
                    } else {
                        ui.add(egui::DragValue::new(&mut v).range(*min..=*max).speed(speed))
                    }
                })
                .inner;
            if r.changed() {
                *value = v.to_string();
            }
            (r.changed() && !r.dragged()) || r.drag_stopped()
        }
        // a few short choices are buttons (as the C++ "6.25 k / 12.5 k / 25 k")
        ParamKind::Choice(options)
            if options.len() <= 4 && options.iter().map(String::len).sum::<usize>() <= 36 =>
        {
            let before = value.clone();
            ui.push_id(id, |ui| {
                ui.horizontal(|ui| {
                    for o in options {
                        ui.selectable_value(value, o.clone(), o);
                    }
                })
            });
            *value != before
        }
        ParamKind::Choice(options) => {
            let before = value.clone();
            egui::ComboBox::from_id_salt(id)
                .selected_text(value.as_str())
                .show_ui(ui, |ui| {
                    for o in options {
                        ui.selectable_value(value, o.clone(), o);
                    }
                });
            *value != before
        }
        ParamKind::Text => {
            let r = ui.add(
                egui::TextEdit::singleline(value)
                    .id_salt(id)
                    .desired_width(160.0),
            );
            r.lost_focus()
        }
    }
}

// ---------------------------------------------------------------- text

/// Running text per channel, each capped at [`TEXT_CAP`] bytes.
#[derive(Default)]
pub struct TextPanel {
    channels: Vec<(String, String)>,
    selected: Option<String>,
}

impl TextPanel {
    pub fn push(&mut self, items: Vec<TextOut>) {
        for t in items {
            let i = match self.channels.iter().position(|c| c.0 == t.channel) {
                Some(i) => i,
                None => {
                    if self.channels.len() >= MAX_CHANNELS {
                        self.channels.remove(0);
                    }
                    self.channels.push((t.channel.clone(), String::new()));
                    self.channels.len() - 1
                }
            };
            let buf = &mut self.channels[i].1;
            buf.push_str(&t.text);
            cap_front(buf, TEXT_CAP);
        }
    }

    pub fn is_empty(&self) -> bool {
        self.channels.iter().all(|c| c.1.is_empty())
    }

    pub fn clear(&mut self) {
        self.channels.clear();
        self.selected = None;
    }

    #[cfg(test)]
    pub fn text(&self, channel: &str) -> Option<&str> {
        self.channels
            .iter()
            .find(|c| c.0 == channel)
            .map(|c| c.1.as_str())
    }

    pub fn ui(&mut self, ui: &mut Ui) {
        if self.channels.is_empty() {
            ui.weak("No text yet. Modes such as RTTY, CW or teletext write here.");
            return;
        }
        let sel = match &self.selected {
            Some(s) if self.channels.iter().any(|c| &c.0 == s) => s.clone(),
            _ => self.channels[0].0.clone(),
        };
        ui.horizontal_wrapped(|ui| {
            for (name, _) in &self.channels {
                if ui.selectable_label(*name == sel, name).clicked() {
                    self.selected = Some(name.clone());
                }
            }
            if ui.button("Clear").clicked() {
                for c in &mut self.channels {
                    c.1.clear();
                }
            }
        });
        ui.separator();
        let Some((_, text)) = self.channels.iter().find(|c| c.0 == sel) else {
            return;
        };
        egui::ScrollArea::vertical()
            .id_salt(("text-scroll", sel.as_str()))
            .auto_shrink([false, false])
            .stick_to_bottom(true)
            .show(ui, |ui| {
                ui.add(egui::Label::new(RichText::new(text.as_str()).monospace()).wrap());
            });
    }
}

/// Drop text from the front so that `s` is at most `cap` bytes, at a line
/// start when there is one near.
fn cap_front(s: &mut String, cap: usize) {
    if s.len() <= cap {
        return;
    }
    let mut cut = s.len() - cap;
    while !s.is_char_boundary(cut) {
        cut += 1;
    }
    if let Some(nl) = s[cut..].find('\n').filter(|n| *n < 4096) {
        cut += nl + 1;
    }
    s.drain(..cut);
}

// ---------------------------------------------------------------- images

/// The latest image of each key, as textures.
#[derive(Default)]
pub struct ImagesPanel {
    textures: HashMap<String, (Arc<ImageOut>, TextureHandle)>,
}

impl ImagesPanel {
    pub fn ui(&mut self, ui: &mut Ui, images: &[Arc<ImageOut>]) {
        self.textures
            .retain(|k, _| images.iter().any(|i| &i.key == k));
        if images.is_empty() {
            ui.weak(
                "No images yet. Weather satellites, SSTV and TV modes show their pictures here.",
            );
            return;
        }
        let max_side = ui.ctx().input(|i| i.max_texture_side).max(64);
        egui::ScrollArea::vertical()
            .id_salt("images-scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                for img in images {
                    if !img.is_valid() {
                        continue;
                    }
                    let fresh = self
                        .textures
                        .get(&img.key)
                        .is_some_and(|(a, _)| Arc::ptr_eq(a, img));
                    if !fresh {
                        let color = color_image(img, max_side);
                        let opts = TextureOptions::LINEAR;
                        match self.textures.get_mut(&img.key) {
                            Some((a, tex)) => {
                                tex.set(color, opts);
                                *a = img.clone();
                            }
                            None => {
                                let tex = ui.ctx().load_texture(
                                    format!("rx-image-{}", img.key),
                                    color,
                                    opts,
                                );
                                self.textures.insert(img.key.clone(), (img.clone(), tex));
                            }
                        }
                    }
                    let Some((_, tex)) = self.textures.get(&img.key) else {
                        continue;
                    };
                    let mut title = RichText::new(&img.title).strong();
                    if img.partial {
                        title = title.italics();
                    }
                    ui.horizontal(|ui| {
                        ui.label(title);
                        ui.weak(format!(
                            "{} x {}{}",
                            img.width,
                            img.height,
                            if img.partial { ", receiving" } else { "" }
                        ));
                    });
                    let w = ui.available_width().max(32.0);
                    let size = tex.resolution_vec2();
                    let scale = (w / size.x.max(1.0)).min(4.0);
                    ui.image((tex.id(), size * scale));
                    ui.add_space(6.0);
                }
            });
    }
}

/// The image as an egui image, shrunk (nearest pixel) to fit `max_side`.
fn color_image(img: &ImageOut, max_side: usize) -> ColorImage {
    let (w, h) = (img.width as usize, img.height as usize);
    let step = w.max(h).div_ceil(max_side).max(1);
    if step == 1 {
        return ColorImage::from_rgba_unmultiplied([w, h], &img.rgba);
    }
    let (ow, oh) = (w.div_ceil(step), h.div_ceil(step));
    let mut px = Vec::with_capacity(ow * oh * 4);
    for y in (0..h).step_by(step) {
        for x in (0..w).step_by(step) {
            let i = (y * w + x) * 4;
            px.extend_from_slice(&img.rgba[i..i + 4]);
        }
    }
    ColorImage::from_rgba_unmultiplied([ow, oh], &px)
}

// ---------------------------------------------------------------- tables

/// The latest table of each key; one shown at a time.
#[derive(Default)]
pub struct TablesPanel {
    selected: Option<String>,
}

impl TablesPanel {
    pub fn ui(&mut self, ui: &mut Ui, tables: &[Arc<TableOut>]) {
        if tables.is_empty() {
            ui.weak(
                "No tables yet. Modes with lists (aircraft, services, stations) show them here.",
            );
            return;
        }
        let sel = match &self.selected {
            Some(s) if tables.iter().any(|t| &t.key == s) => s.clone(),
            _ => tables[0].key.clone(),
        };
        ui.horizontal_wrapped(|ui| {
            for t in tables {
                let label = format!("{} ({})", t.title, t.rows.len());
                if ui.selectable_label(t.key == sel, label).clicked() {
                    self.selected = Some(t.key.clone());
                }
            }
        });
        ui.separator();
        let Some(t) = tables.iter().find(|t| t.key == sel) else {
            return;
        };
        let row_h = ui.text_style_height(&egui::TextStyle::Body) + 4.0;
        let cols = t
            .columns
            .len()
            .max(t.rows.iter().map(Vec::len).max().unwrap_or(0));
        egui::ScrollArea::both()
            .id_salt(("table-scroll", t.key.as_str()))
            .auto_shrink([false, false])
            .show_rows(ui, row_h, t.rows.len() + 1, |ui, range| {
                egui::Grid::new(("table", t.key.as_str()))
                    .num_columns(cols)
                    .striped(true)
                    .min_row_height(row_h - 4.0)
                    .show(ui, |ui| {
                        for r in range {
                            if r == 0 {
                                for c in &t.columns {
                                    ui.label(RichText::new(c).strong());
                                }
                            } else if let Some(row) = t.rows.get(r - 1) {
                                for cell in row {
                                    ui.label(cell);
                                }
                            }
                            ui.end_row();
                        }
                    });
            });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn csv_of_tables() {
        let t = Arc::new(TableOut {
            key: "k".into(),
            title: "Cells".into(),
            columns: vec!["a".into(), "b".into()],
            rows: vec![
                vec!["1".into(), "x,y".into()],
                vec!["say \"hi\"".into(), String::new()],
            ],
        });
        assert_eq!(
            tables_csv(&[t]),
            "Cells\na,b\n1,\"x,y\"\n\"say \"\"hi\"\"\",\n"
        );
        assert!(
            slider_span(0.0, 100.0) && !slider_span(0.0, f64::INFINITY) && !slider_span(0.0, 1e9)
        );
    }

    #[test]
    fn text_is_capped_per_channel() {
        let mut t = TextPanel::default();
        let piece = "é".repeat(5000) + "\n"; // 10 001 bytes
        for _ in 0..50 {
            t.push(vec![TextOut {
                channel: "rx".into(),
                text: piece.clone(),
            }]);
        }
        let s = t.text("rx").unwrap();
        assert!(s.len() <= TEXT_CAP, "{}", s.len());
        assert!(s.starts_with('é'));
        for i in 0..40 {
            t.push(vec![TextOut {
                channel: format!("c{i}"),
                text: "x".into(),
            }]);
        }
        assert!(t.channels.len() <= MAX_CHANNELS);
        assert!(t.text("rx").is_none(), "the oldest channel went first");
    }

    #[test]
    fn big_images_shrink_to_the_texture_limit() {
        let img = ImageOut {
            key: "k".into(),
            title: "t".into(),
            width: 1000,
            height: 10,
            rgba: vec![255; 1000 * 10 * 4],
            partial: false,
        };
        let c = color_image(&img, 256);
        assert!(
            c.resolution()[0] <= 256 && c.resolution()[1] >= 1,
            "{:?}",
            c.resolution()
        );
        assert_eq!(color_image(&img, 4096).resolution(), [1000, 10]);
    }
}
