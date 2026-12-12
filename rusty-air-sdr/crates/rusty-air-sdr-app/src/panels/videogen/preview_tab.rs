// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The tab "Preview": the picture with its overlay, and the blocks of the
//! overlay (logo, free text, rolling text, the value of a setting) to place
//! on it. Stopped, the picture is a grey card with the overlay; while the
//! generator runs it is the generator's own picture.
use super::VideoGenPanel;
use egui::{
    Color32, ColorImage, DragValue, Rect, Sense, Stroke, StrokeKind, TextureOptions, Ui, pos2, vec2,
};
use rusty_air_sdr_videogen::media::PICTURE_EXTENSIONS;
use rusty_air_sdr_videogen::output::Output;
use rusty_air_sdr_videogen::overlay::{Block, BlockKind, Rect as BlockRect, save_layout, snap_rect};
use rusty_air_sdr_videogen::params::{PARAMS, param_label, save_settings};

const HANDLE: f32 = 10.0;

fn kind_name(b: &Block) -> String {
    match b.kind {
        BlockKind::Logo => "Logo".into(),
        BlockKind::Text => "Free text".into(),
        BlockKind::Rolling => "Rolling text".into(),
        BlockKind::Param => param_label(b.param).to_string(),
    }
}

impl VideoGenPanel {
    /// The grey card with the overlay, drawn again only when the overlay or the settings changed.
    fn card(&mut self, ui: &Ui) {
        let key = format!(
            "{}\n{}",
            save_settings(&self.cfg.enc),
            save_layout(&self.cfg.overlay)
        );
        if self.tex.is_some() && key == self.card_key && self.tex_serial == 0 {
            return;
        }
        let (w, h) = (
            self.cfg.enc.width.max(16) as usize,
            self.cfg.enc.height.max(16) as usize,
        );
        let mut ovl = Vec::new();
        self.renderer
            .render(&self.cfg.overlay, &self.cfg.enc, 0.0, w, h, &mut ovl);
        for p in ovl.chunks_exact_mut(4) {
            let a = p[3] as u32;
            for c in &mut p[..3] {
                *c = ((*c as u32 * a + 0x58 * (255 - a)) / 255) as u8;
            }
            p[3] = 255;
        }
        let img = ColorImage::from_rgba_unmultiplied([w, h], &ovl);
        self.tex = Some(
            ui.ctx()
                .load_texture("videogen-preview", img, TextureOptions::LINEAR),
        );
        self.card_key = key;
        self.tex_serial = 0;
    }

    pub(super) fn preview_tab(&mut self, ui: &mut Ui) {
        if self.generator.running() {
            if let Some(p) = self.generator.preview(self.tex_serial) {
                let img = ColorImage::from_rgba_unmultiplied([p.w, p.h], &p.rgba);
                self.tex = Some(ui.ctx().load_texture(
                    "videogen-preview",
                    img,
                    TextureOptions::LINEAR,
                ));
                self.tex_serial = p.serial.max(1);
            }
        } else {
            self.card(ui);
        }
        ui.horizontal_top(|ui| {
            // the picture takes the width that the block list (260 points) leaves
            let width = (ui.available_width() - 280.0).clamp(240.0, 960.0);
            ui.vertical(|ui| {
                ui.set_width(width);
                self.canvas(ui, width);
            });
            ui.separator();
            ui.vertical(|ui| {
                ui.set_width(260.0);
                egui::ScrollArea::vertical()
                    .id_salt("vg-blocks")
                    .show(ui, |ui| self.block_editor(ui));
            });
        });
    }

    fn canvas(&mut self, ui: &mut Ui, width: f32) {
        let (pw, ph) = (
            self.cfg.enc.width.max(16) as f32,
            self.cfg.enc.height.max(16) as f32,
        );
        let scale = (width / pw).min(width * 0.75 / ph).max(0.05);
        let (resp, painter) = ui.allocate_painter(vec2(pw, ph) * scale, Sense::click_and_drag());
        let area = resp.rect;
        if let Some(t) = &self.tex {
            painter.image(
                t.id(),
                area,
                Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)),
                Color32::WHITE,
            );
        }
        // the title-safe area (90 %): some television sets cut the edges
        painter.rect_stroke(
            Rect::from_center_size(area.center(), area.size() * 0.9),
            0.0,
            Stroke::new(1.0, Color32::from_white_alpha(40)),
            StrokeKind::Inside,
        );
        let encoding = self.encoding();
        if !encoding {
            let red = Stroke::new(2.0, Color32::from_rgb(220, 50, 50));
            painter.line_segment([area.left_top(), area.right_bottom()], red);
            painter.line_segment([area.right_top(), area.left_bottom()], red);
        }
        // the rectangles of the blocks in picture pixels, and on the screen
        let (w, h) = (pw as usize, ph as usize);
        let rects: Vec<BlockRect> = self
            .cfg
            .overlay
            .blocks
            .iter()
            .map(|b| self.renderer.block_rect(b, &self.cfg.enc, w, h))
            .collect();
        let on_screen = |r: &BlockRect| {
            Rect::from_min_size(area.min + vec2(r.x, r.y) * scale, vec2(r.w, r.h) * scale)
        };
        let sized = |b: &Block| matches!(b.kind, BlockKind::Logo | BlockKind::Rolling);
        if resp.drag_started() || resp.clicked() {
            let at = resp.interact_pointer_pos();
            self.selected = at.and_then(|p| rects.iter().rposition(|r| on_screen(r).contains(p)));
            // a drag that starts on the corner of a logo or a band changes its size
            self.resizing = match (self.selected, at) {
                (Some(i), Some(p)) => {
                    sized(&self.cfg.overlay.blocks[i])
                        && (on_screen(&rects[i]).right_bottom() - p).length() < HANDLE * 1.5
                }
                _ => false,
            };
        }
        if resp.dragged()
            && let Some(i) = self.selected.filter(|i| *i < rects.len())
        {
            let d = resp.drag_delta() / scale;
            let b = &mut self.cfg.overlay.blocks[i];
            if self.resizing {
                b.w = (b.w + d.x / pw).clamp(0.01, 1.0);
                b.h = (b.h + d.y / ph).clamp(0.01, 1.0);
            } else {
                let r = BlockRect {
                    x: rects[i].x + d.x,
                    y: rects[i].y + d.y,
                    ..rects[i]
                };
                (b.x, b.y) = ((r.x / pw).clamp(-1.0, 2.0), (r.y / ph).clamp(-1.0, 2.0));
            }
        } else if resp.drag_stopped()
            // magnetic: at the end of a drag the block snaps to the other blocks, the picture edges and its
            // centre lines (Alt places it freely)
            && self.magnetic
            && !self.resizing
            && !ui.input(|i| i.modifiers.alt)
            && let Some(i) = self.selected.filter(|i| *i < rects.len())
        {
            let others: Vec<BlockRect> = rects
                .iter()
                .enumerate()
                .filter(|(k, _)| *k != i)
                .map(|(_, r)| *r)
                .collect();
            let r = snap_rect(rects[i], &others, pw, ph, 8.0 / scale);
            let b = &mut self.cfg.overlay.blocks[i];
            (b.x, b.y) = (r.x / pw, r.y / ph);
        }
        for (i, r) in rects.iter().enumerate() {
            let on = on_screen(r);
            let selected = self.selected == Some(i);
            let col = if selected {
                Color32::from_rgb(90, 170, 255)
            } else {
                Color32::from_white_alpha(70)
            };
            painter.rect_stroke(
                on,
                0.0,
                Stroke::new(if selected { 2.0 } else { 1.0 }, col),
                StrokeKind::Outside,
            );
            if selected && sized(&self.cfg.overlay.blocks[i]) {
                painter.rect_filled(
                    Rect::from_min_max(on.right_bottom() - vec2(HANDLE, HANDLE), on.right_bottom()),
                    0.0,
                    col,
                );
            }
        }
        let file = self.cfg.output == Output::File;
        if encoding {
            ui.weak("The picture of the encoder. A change of the overlay goes out with the next picture.");
        } else {
            ui.colored_label(
                Color32::from_rgb(220, 80, 80),
                if file {
                    "Not encoding"
                } else {
                    "Not streaming"
                },
            );
        }
    }

    fn block_editor(&mut self, ui: &mut Ui) {
        ui.strong("Blocks");
        ui.horizontal_wrapped(|ui| {
            let mut add = |kind: BlockKind, text: &str| {
                self.cfg.overlay.blocks.push(Block {
                    kind,
                    text: text.into(),
                    x: 0.4,
                    y: 0.45,
                    w: if kind == BlockKind::Rolling { 0.8 } else { 0.2 },
                    ..Default::default()
                });
                self.selected = Some(self.cfg.overlay.blocks.len() - 1);
            };
            if ui
                .button("+ Logo")
                .on_hover_text(
                    "A PNG (transparency is kept), JPEG or BMP file, scaled into its box.",
                )
                .clicked()
            {
                add(BlockKind::Logo, "");
            }
            if ui.button("+ Free text").clicked() {
                add(BlockKind::Text, "Text");
            }
            if ui
                .button("+ Rolling text")
                .on_hover_text("A band with text that runs through it.")
                .clicked()
            {
                add(BlockKind::Rolling, "Rolling text");
            }
        });
        ui.horizontal(|ui| {
            egui::ComboBox::from_id_salt("vg-newparam")
                .selected_text(param_label(PARAMS[self.new_param]))
                .show_ui(ui, |ui| {
                    for (i, p) in PARAMS.iter().enumerate() {
                        ui.selectable_value(&mut self.new_param, i, param_label(*p));
                    }
                });
            if ui
                .button("+ Parameter")
                .on_hover_text(
                    "A block that shows the value of a setting of the first tab and follows it.",
                )
                .clicked()
            {
                let p = PARAMS[self.new_param];
                self.cfg.overlay.blocks.push(Block {
                    kind: BlockKind::Param,
                    param: p,
                    text: param_label(p).into(),
                    x: 0.4,
                    y: 0.45,
                    ..Default::default()
                });
                self.selected = Some(self.cfg.overlay.blocks.len() - 1);
            }
        });
        ui.checkbox(&mut self.magnetic, "Magnetic").on_hover_text("A block that you drag snaps to the edges of the other blocks, to the edges of the picture and to its centre lines. Hold Alt to place it freely.");
        ui.separator();
        for i in 0..self.cfg.overlay.blocks.len() {
            let b = &self.cfg.overlay.blocks[i];
            let first: String = b
                .text
                .lines()
                .next()
                .unwrap_or("")
                .chars()
                .take(24)
                .collect();
            let label = if b.kind == BlockKind::Param || first.is_empty() {
                kind_name(b)
            } else {
                format!("{}: {first}", kind_name(b))
            };
            if ui
                .selectable_label(self.selected == Some(i), label)
                .clicked()
            {
                self.selected = Some(i);
            }
        }
        let Some(i) = self.selected.filter(|i| *i < self.cfg.overlay.blocks.len()) else {
            if self.cfg.overlay.blocks.is_empty() {
                ui.weak("Add a block, then drag it on the picture.");
            }
            return;
        };
        ui.separator();
        let b = &mut self.cfg.overlay.blocks[i];
        ui.strong(kind_name(b));
        match b.kind {
            BlockKind::Logo => {
                ui.horizontal(|ui| {
                    ui.add(
                        egui::TextEdit::singleline(&mut b.text)
                            .hint_text("picture file")
                            .desired_width(150.0),
                    );
                    if ui.button("File...").clicked()
                        && let Some(p) = crate::filedlg::FileDialog::new()
                            .add_filter("Pictures", &PICTURE_EXTENSIONS)
                            .pick_file()
                    {
                        b.text = p.to_string_lossy().to_string();
                    }
                });
            }
            BlockKind::Param => {
                ui.horizontal(|ui| {
                    let name_lbl = ui.label("Label");
                    ui.add(egui::TextEdit::singleline(&mut b.text).desired_width(150.0)).labelled_by(name_lbl.id);
                });
            }
            BlockKind::Text => {
                ui.add(
                    egui::TextEdit::multiline(&mut b.text)
                        .desired_rows(2)
                        .desired_width(220.0),
                );
            }
            BlockKind::Rolling => {
                ui.add(egui::TextEdit::singleline(&mut b.text).desired_width(220.0));
            }
        }
        egui::Grid::new("vg-block").num_columns(2).show(ui, |ui| {
            if b.kind != BlockKind::Logo {
                ui.label("Font size");
                ui.add(
                    DragValue::new(&mut b.font_px)
                        .range(6.0..=200.0)
                        .suffix(" px"),
                )
                .on_hover_text("In pixels of the encoded picture.");
                ui.end_row();
                ui.label("Colour");
                let [r, g, bl, a] = [
                    b.color as u8,
                    (b.color >> 8) as u8,
                    (b.color >> 16) as u8,
                    (b.color >> 24) as u8,
                ];
                let mut col = Color32::from_rgba_unmultiplied(r, g, bl, a);
                if ui.color_edit_button_srgba(&mut col).changed() {
                    let [r, g, bl, a] = col.to_srgba_unmultiplied();
                    b.color = r as u32 | (g as u32) << 8 | (bl as u32) << 16 | (a as u32) << 24;
                }
                ui.end_row();
                ui.label("Background");
                ui.checkbox(&mut b.background, "A dark box behind the text");
                ui.end_row();
            }
            ui.label("Position");
            ui.horizontal(|ui| {
                ui.add(
                    DragValue::new(&mut b.x)
                        .range(-1.0..=2.0)
                        .speed(0.005)
                        .fixed_decimals(3),
                );
                ui.add(
                    DragValue::new(&mut b.y)
                        .range(-1.0..=2.0)
                        .speed(0.005)
                        .fixed_decimals(3),
                );
            })
            .response
            .on_hover_text("The top-left corner as a part of the picture width and height.");
            ui.end_row();
            if matches!(b.kind, BlockKind::Logo | BlockKind::Rolling) {
                ui.label("Size");
                ui.horizontal(|ui| {
                    ui.add(
                        DragValue::new(&mut b.w)
                            .range(0.01..=1.0)
                            .speed(0.005)
                            .fixed_decimals(3),
                    );
                    if b.kind == BlockKind::Logo {
                        ui.add(
                            DragValue::new(&mut b.h)
                                .range(0.01..=1.0)
                                .speed(0.005)
                                .fixed_decimals(3),
                        );
                    }
                });
                ui.end_row();
            }
            if b.kind == BlockKind::Rolling {
                ui.label("Direction");
                egui::ComboBox::from_id_salt("vg-dir")
                    .selected_text(if b.direction == 0 {
                        "Left to right"
                    } else {
                        "Right to left"
                    })
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut b.direction, 0, "Left to right");
                        ui.selectable_value(&mut b.direction, 1, "Right to left");
                    });
                ui.end_row();
                ui.label("Speed");
                ui.add(
                    DragValue::new(&mut b.chars_per_sec)
                        .range(0.1..=100.0)
                        .speed(0.1)
                        .suffix(" characters/s"),
                );
                ui.end_row();
            }
        });
        if ui.button("Delete").clicked() {
            self.cfg.overlay.blocks.remove(i);
            self.selected = None;
        }
    }
}
