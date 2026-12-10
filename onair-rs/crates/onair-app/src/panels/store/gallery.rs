// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `store_gallery`: the Images window, as the C++ picture gallery
//! (app/panels/gallery_ui.cpp). Each picture that a receiver finishes
//! (weather satellite, fax, SSTV, HamDRM ...) goes to `<data folder>/images/`
//! with an index, and the oldest pictures go when the folder is larger than
//! the limit. The window shows the list with thumbnails and one picture
//! with simple corrections.
//!
//! All file work is on one thread (`gallery_io`). The check for finished
//! pictures runs two times per second and compares pointers only.

use super::gallery_io::{Done, Job, Pixels, Worker};
use super::*;
use egui::{TextureHandle, TextureOptions, vec2};
use onair_core::ImageOut;
use onair_store::gallery::{self, Enhance, Index, Item, Keep, Tracker};
use std::collections::{HashMap, HashSet};

/// A deleted picture can come back for this long.
const UNDO: Duration = Duration::from_secs(8);
const CHECK: Duration = Duration::from_millis(500);
/// The smallest picture that the gallery keeps.
const MIN_SIDE: u32 = 32;
const ROW_H: f32 = 52.0;
const MAX_THUMBS: usize = 200;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub(super) struct Saved {
    /// Keep the new pictures of the receivers.
    pub(super) collect: bool,
    enhance: Enhance,
}

impl Default for Saved {
    fn default() -> Self {
        Saved {
            collect: true,
            enhance: Enhance::default(),
        }
    }
}

/// The picture of the viewer.
struct View {
    id: String,
    px: Pixels,
    tex: Option<TextureHandle>,
    /// The corrections changed: make the texture again.
    dirty: bool,
}

pub(super) struct GalleryPanel {
    sh: Sh,
    pub(super) index: Option<Index>,
    tracker: Tracker,
    last_check: Option<Instant>,
    pub(super) worker: Worker,
    pub(super) saved: Saved,
    thumbs: HashMap<String, TextureHandle>,
    thumb_asked: HashSet<String>,
    new_thumbs: Vec<(String, Pixels)>,
    pub(super) selected: Option<String>,
    view: Option<View>,
    view_asked: Option<String>,
    zoom: f32,
    fit: bool,
    pub(super) undo: Option<(Item, usize, Instant)>,
    pub(super) status: String,
}

impl GalleryPanel {
    pub(super) fn new(sh: Sh) -> Self {
        GalleryPanel {
            sh,
            index: None,
            tracker: Tracker::default(),
            last_check: None,
            worker: Worker::default(),
            saved: Saved::default(),
            thumbs: HashMap::new(),
            thumb_asked: HashSet::new(),
            new_thumbs: Vec::new(),
            selected: None,
            view: None,
            view_asked: None,
            zoom: 1.0,
            fit: true,
            undo: None,
            status: String::new(),
        }
    }

    fn dir(&self) -> PathBuf {
        self.sh.borrow_mut().root().join("images")
    }

    pub(super) fn index(&mut self) -> &mut Index {
        if self.index.is_none() {
            self.index = Some(Index::load(&self.dir()));
        }
        self.index.get_or_insert_with(Index::default)
    }

    fn save_index(&mut self) {
        let (dir, index) = (self.dir(), self.index().clone());
        self.worker.send(Job::Index { dir, index });
    }

    /// Keep a finished picture of a receiver.
    pub(super) fn keep(&mut self, img: &Arc<ImageOut>, how: Keep, source: &str, now_ms: i64) {
        let dir = self.dir();
        let ix = self.index();
        let old = match &how {
            Keep::Replace(id) => ix.find(id).cloned(),
            Keep::New => None,
        };
        let mut item = old.unwrap_or_else(|| Item {
            id: ix.new_id(now_ms, source),
            key: img.key.clone(),
            source: source.to_string(),
            time_ms: now_ms,
            ..Item::default()
        });
        (item.title, item.width, item.height) = (img.title.clone(), img.width, img.height);
        // the item is in the index at once, so the next picture gets another id
        ix.put(item.clone());
        self.tracker.set_id(&img.key, &item.id);
        self.worker.send(Job::Keep {
            dir,
            item,
            img: img.clone(),
        });
    }

    /// Look at the pictures of the snapshot (see [`Tracker`]).
    pub(super) fn check(&mut self, images: &[Arc<ImageOut>], source: &str, now_ms: i64) {
        for img in images {
            if !img.is_valid() || img.width < MIN_SIDE || img.height < MIN_SIDE {
                continue;
            }
            if let Some(how) =
                self.tracker
                    .note(&img.key, Arc::as_ptr(img) as usize, img.partial, now_ms)
            {
                self.keep(img, how, source, now_ms);
            }
        }
    }

    /// Take what the thread finished.
    pub(super) fn take(&mut self, d: Done) {
        match d {
            Done::Kept(item) => {
                self.thumbs.remove(&item.id);
                self.thumb_asked.remove(&item.id);
                if self.view.as_ref().is_some_and(|v| v.id == item.id) {
                    (self.view, self.view_asked) = (None, None);
                }
                let dir = self.dir();
                let ix = self.index();
                // a picture deleted while the thread wrote it stays deleted
                if ix.find(&item.id).is_some() {
                    ix.put(item);
                }
                let gone = ix.enforce_cap();
                if !gone.is_empty() {
                    self.worker.send(Job::Delete { dir, items: gone });
                }
                self.save_index();
            }
            Done::KeepFailed(id, why) => {
                self.index().remove(&id);
                self.status = why;
            }
            Done::Thumb(id, px) => self.new_thumbs.push((id, px)),
            Done::View(id, px) => {
                if self.selected.as_deref() == Some(id.as_str()) {
                    self.view = Some(View {
                        id,
                        px,
                        tex: None,
                        dirty: true,
                    });
                }
            }
            Done::Note(s) => self.status = s,
        }
    }

    pub(super) fn delete(&mut self, id: &str) {
        self.finish_undo();
        let ix = self.index();
        let Some(pos) = ix.items.iter().position(|i| i.id == id) else {
            return;
        };
        let item = ix.items.remove(pos);
        self.selected = ix
            .items
            .get(pos.min(ix.items.len().saturating_sub(1)))
            .map(|i| i.id.clone());
        self.undo = Some((item, pos, Instant::now()));
    }

    pub(super) fn undo_delete(&mut self) {
        if let Some((item, pos, _)) = self.undo.take() {
            self.selected = Some(item.id.clone());
            let ix = self.index();
            let pos = pos.min(ix.items.len());
            ix.items.insert(pos, item);
        }
    }

    /// Delete the files of the picture that waits for Undo.
    pub(super) fn finish_undo(&mut self) {
        if let Some((item, _, _)) = self.undo.take() {
            self.thumbs.remove(&item.id);
            let dir = self.dir();
            self.worker.send(Job::Delete {
                dir,
                items: vec![item],
            });
            self.save_index();
        }
    }

    fn textures(&mut self, ctx: &egui::Context) {
        if self.thumbs.len() > MAX_THUMBS {
            self.thumbs.clear();
            self.thumb_asked.clear();
        }
        for (id, px) in self.new_thumbs.drain(..) {
            let tex = ctx.load_texture(
                format!("gallery-thumb-{id}"),
                px.color_image(),
                TextureOptions::LINEAR,
            );
            self.thumbs.insert(id, tex);
        }
        if let Some(v) = &mut self.view
            && v.dirty
        {
            v.dirty = false;
            let mut px = v.px.clone();
            self.saved.enhance.apply(&mut px.rgba);
            match &mut v.tex {
                Some(t) => t.set(px.color_image(), TextureOptions::LINEAR),
                None => {
                    v.tex = Some(ctx.load_texture(
                        "gallery-view",
                        px.color_image(),
                        TextureOptions::LINEAR,
                    ))
                }
            }
        }
    }

    fn header_ui(&mut self, ui: &mut Ui) {
        ui.horizontal_wrapped(|ui| {
            let (n, total, cap) = {
                let ix = self.index();
                (ix.items.len(), ix.total_bytes(), ix.cap_mb)
            };
            ui.label(format!("{n} pictures, {:.1} MB", total as f64 / 1_048_576.0));
            if ui.small_button("Open folder").clicked()
                && let Err(e) = crate::widgets::codecs::open_folder(&self.dir())
            {
                self.status = e;
            }
            let mut pick = cap;
            egui::ComboBox::from_id_salt("gallery-cap").selected_text(format!("keep {cap} MB")).width(100.0).show_ui(ui, |ui| {
                for c in gallery::CAPS_MB {
                    ui.selectable_value(&mut pick, c, format!("{c} MB"));
                }
            })
            .response
            .on_hover_text("The oldest pictures are deleted when the folder gets larger than this");
            if pick != cap {
                self.index().cap_mb = pick;
                let gone = self.index().enforce_cap();
                if !gone.is_empty() {
                    let dir = self.dir();
                    self.worker.send(Job::Delete { dir, items: gone });
                }
                self.save_index();
            }
            ui.checkbox(&mut self.saved.collect, "Keep new pictures").on_hover_text("Each picture that a receiver finishes (weather satellite, fax, SSTV ...) goes into this gallery");
        });
        if self.undo.is_some() {
            ui.horizontal(|ui| {
                ui.weak("Picture deleted.");
                if ui.small_button("Undo").clicked() {
                    self.undo_delete();
                }
            });
        }
    }

    fn list_ui(&mut self, ui: &mut Ui) {
        let items: Vec<Item> = self.index().items.clone();
        let dir = self.dir();
        egui::ScrollArea::vertical()
            .id_salt("gallery-list")
            .max_height(440.0)
            .auto_shrink([false, false])
            .show_rows(ui, ROW_H, items.len(), |ui, range| {
                for it in &items[range] {
                    ui.allocate_ui_with_layout(
                        vec2(ui.available_width(), ROW_H),
                        egui::Layout::left_to_right(egui::Align::Center),
                        |ui| {
                            let side = ROW_H - 4.0;
                            match self.thumbs.get(&it.id) {
                                Some(tex) => {
                                    let s = tex.resolution_vec2();
                                    let k = (side / s.x.max(s.y)).min(1.0);
                                    let (rect, _) = ui.allocate_exact_size(
                                        vec2(side, side),
                                        egui::Sense::hover(),
                                    );
                                    let at = egui::Rect::from_center_size(rect.center(), s * k);
                                    egui::Image::new(egui::load::SizedTexture::new(
                                        tex.id(),
                                        s * k,
                                    ))
                                    .paint_at(ui, at);
                                }
                                None => {
                                    ui.allocate_exact_size(vec2(side, side), egui::Sense::hover());
                                    if it.bytes > 0 && self.thumb_asked.insert(it.id.clone()) {
                                        self.worker.send(Job::Thumb {
                                            dir: dir.clone(),
                                            item: it.clone(),
                                        });
                                    }
                                }
                            }
                            let title = if it.title.is_empty() {
                                it.key.as_str()
                            } else {
                                it.title.as_str()
                            };
                            ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Truncate);
                            ui.vertical(|ui| {
                                if ui
                                    .selectable_label(
                                        self.selected.as_deref() == Some(it.id.as_str()),
                                        title,
                                    )
                                    .clicked()
                                {
                                    self.selected = Some(it.id.clone());
                                }
                                ui.label(
                                    egui::RichText::new(format!(
                                        "{}  {}",
                                        time_text(it.time_ms),
                                        it.source
                                    ))
                                    .small()
                                    .weak(),
                                );
                            });
                        },
                    );
                }
            });
    }

    fn tools_ui(&mut self, ui: &mut Ui, it: &Item) {
        let before = self.saved.enhance;
        ui.horizontal_wrapped(|ui| {
            if ui.small_button("Fit").clicked() {
                self.fit = true;
            }
            if ui.small_button("1:1").clicked() {
                (self.fit, self.zoom) = (false, 1.0);
            }
            if ui.small_button("-").clicked() {
                (self.fit, self.zoom) = (false, (self.zoom / 1.25).max(0.05));
            }
            if ui.small_button("+").clicked() {
                (self.fit, self.zoom) = (false, (self.zoom * 1.25).min(16.0));
            }
            ui.separator();
            let e = &mut self.saved.enhance;
            ui.checkbox(&mut e.stretch, "Stretch")
                .on_hover_text("Stretch the brightness between the low and the high level");
            if e.stretch {
                ui.add(
                    egui::Slider::new(&mut e.lo_pct, 0.0..=20.0)
                        .fixed_decimals(1)
                        .prefix("low ")
                        .suffix(" %"),
                );
                ui.add(
                    egui::Slider::new(&mut e.hi_pct, 80.0..=100.0)
                        .fixed_decimals(1)
                        .prefix("high ")
                        .suffix(" %"),
                );
            }
            ui.add(
                egui::Slider::new(&mut e.gamma, 0.3..=3.0)
                    .fixed_decimals(2)
                    .prefix("gamma "),
            );
            ui.checkbox(&mut e.invert, "Invert");
            if ui.small_button("Reset").clicked() {
                *e = Enhance::default();
            }
        });
        if self.saved.enhance != before
            && let Some(v) = &mut self.view
        {
            v.dirty = true;
        }
        ui.horizontal_wrapped(|ui| {
            let name = format!("{}.png", it.id);
            if ui
                .small_button("Save PNG…")
                .on_hover_text("The picture as shown, with the corrections")
                .clicked()
                && let Some(v) = &self.view
                && let Some(path) = rfd::FileDialog::new()
                    .set_title("Save the picture")
                    .set_file_name(&name)
                    .add_filter("PNG", &["png"])
                    .save_file()
            {
                let mut px = v.px.clone();
                self.saved.enhance.apply(&mut px.rgba);
                self.worker.send(Job::Export { path, px });
            }
            if ui
                .small_button("Save original…")
                .on_hover_text("The picture file as received, in full size")
                .clicked()
                && let Some(to) = rfd::FileDialog::new()
                    .set_title("Save the picture")
                    .set_file_name(&name)
                    .add_filter("PNG", &["png"])
                    .save_file()
            {
                let from = self.dir().join(it.file());
                self.worker.send(Job::Copy { from, to });
            }
            if ui
                .small_button("Delete")
                .on_hover_text("Delete this picture (Undo for a few seconds)")
                .clicked()
            {
                self.delete(&it.id);
            }
        });
    }

    fn viewer_ui(&mut self, ui: &mut Ui, max_side: usize) {
        let Some(it) = self
            .selected
            .clone()
            .and_then(|id| self.index().find(&id).cloned())
        else {
            ui.weak("Select a picture.");
            return;
        };
        if self.view.as_ref().is_none_or(|v| v.id != it.id)
            && self.view_asked.as_deref() != Some(it.id.as_str())
            && it.bytes > 0
        {
            self.view_asked = Some(it.id.clone());
            let dir = self.dir();
            self.worker.send(Job::View {
                dir,
                item: it.clone(),
                max_side,
            });
        }
        ui.horizontal_wrapped(|ui| {
            ui.strong(if it.title.is_empty() {
                &it.key
            } else {
                &it.title
            });
            ui.weak(format!(
                "{} UTC   {} x {}   {}   {:.0} kB",
                time_text(it.time_ms),
                it.width,
                it.height,
                it.source,
                it.bytes as f64 / 1024.0
            ));
        });
        self.tools_ui(ui, &it);
        let Some(tex) = self
            .view
            .as_ref()
            .filter(|v| v.id == it.id)
            .and_then(|v| v.tex.clone())
        else {
            ui.weak("Reading the picture …");
            return;
        };
        let size = tex.resolution_vec2();
        let room = ui.available_size().max(vec2(200.0, 200.0));
        if self.fit {
            self.zoom = (room.x / size.x).min(room.y / size.y).clamp(0.02, 16.0);
        }
        egui::ScrollArea::both()
            .id_salt("gallery-view")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                ui.image(egui::load::SizedTexture::new(tex.id(), size * self.zoom));
            });
    }
}

impl Panel for GalleryPanel {
    fn id(&self) -> &'static str {
        "store_gallery"
    }
    fn title(&self) -> &str {
        "Images"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Data
    }

    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        while let Some(d) = self.worker.poll() {
            self.take(d);
        }
        if self.undo.as_ref().is_some_and(|u| u.2.elapsed() > UNDO) {
            self.finish_undo();
        }
        if !self.saved.collect || cx.snapshot.images.is_empty() {
            return;
        }
        let now = Instant::now();
        if self
            .last_check
            .is_some_and(|t| now.duration_since(t) < CHECK)
        {
            return;
        }
        self.last_check = Some(now);
        let images = cx.snapshot.images.clone();
        self.check(&images, cx.mode.as_str(), util::now_ms());
    }

    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        ui.set_min_size(vec2(760.0, 480.0));
        let max_side = ui.ctx().input(|i| i.max_texture_side).clamp(64, 4096);
        self.textures(ui.ctx());
        self.header_ui(ui);
        if !self.status.is_empty() {
            ui.weak(&self.status);
        }
        if self.index().items.is_empty() {
            ui.weak("No pictures yet. The pictures that the receivers finish (weather satellites, fax, SSTV, HamDRM) come here.");
            return;
        }
        if self
            .selected
            .clone()
            .is_none_or(|id| self.index().find(&id).is_none())
        {
            self.selected = self.index().items.first().map(|i| i.id.clone());
        }
        ui.separator();
        ui.horizontal_top(|ui| {
            ui.allocate_ui_with_layout(
                vec2(250.0, 440.0),
                egui::Layout::top_down(egui::Align::Min),
                |ui| self.list_ui(ui),
            );
            ui.separator();
            ui.vertical(|ui| self.viewer_ui(ui, max_side));
        });
    }

    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.saved).ok()
    }

    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str(saved) {
            self.saved = s;
        }
    }
}
