// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `geo_map`: the map with tiles, tracks and stations.

use super::*;

#[derive(Serialize, Deserialize, Clone)]
#[serde(default)]
pub(super) struct MapSettings {
    lat: f64,
    lon: f64,
    zoom: f64,
    /// Download missing tiles from OpenStreetMap. Off by default.
    pub(super) download: bool,
    cap_mb: u64,
    pub(super) show_tracks: bool,
    pub(super) show_loose: bool,
    pub(super) show_sats: bool,
    pub(super) show_airports: bool,
    pub(super) show_labels: bool,
    /// Tracks not heard for this long are removed, minutes.
    max_age_min: f64,
    pub(super) follow_station: bool,
    /// The layers of sources that the map does not draw (`Layer::key`).
    pub(super) hidden_layers: Vec<String>,
}

impl MapSettings {
    /// True when the map draws the positions of this mode.
    pub(super) fn shows(&self, mode: &str) -> bool {
        self.hidden_layers.is_empty() || !self.hidden_layers.iter().any(|k| k == layer_of(mode).key())
    }
}

impl Default for MapSettings {
    fn default() -> Self {
        let v = MapView::default();
        MapSettings {
            lat: v.lat,
            lon: v.lon,
            zoom: v.zoom,
            download: false,
            cap_mb: rusty_air_sdr_geo::tiles::DEFAULT_CAP_BYTES / (1024 * 1024),
            show_tracks: true,
            show_loose: true,
            show_sats: true,
            show_airports: true,
            show_labels: true,
            max_age_min: 60.0,
            follow_station: false,
            hidden_layers: Vec::new(),
        }
    }
}

/// Most tile textures kept.
pub(super) const MAX_TEXTURES: usize = 600;

pub(super) struct MapPanel {
    pub(super) sh: SharedRc,
    pub(super) s: MapSettings,
    pub(super) view: MapView,
    service: Option<TileService>,
    pub(super) textures: HashMap<TileKey, (TextureHandle, u64)>,
    pub(super) pending: HashSet<TileKey>,
    pub(super) missing: HashSet<TileKey>,
    frame: u64,
    last_purge: Option<Instant>,
    pub(super) selected: Option<String>,
    show_settings: bool,
    last_error: Option<String>,
}

impl MapPanel {
    pub(super) fn new(sh: SharedRc) -> Self {
        MapPanel {
            sh,
            s: MapSettings::default(),
            view: MapView::default(),
            service: None,
            textures: HashMap::new(),
            pending: HashSet::new(),
            missing: HashSet::new(),
            frame: 0,
            last_purge: None,
            selected: None,
            show_settings: false,
            last_error: None,
        }
    }

    pub(super) fn service(&mut self) -> &TileService {
        if self.service.is_none() {
            let mut c = TileConfig::new(default_cache_root());
            c.cap_bytes = self.s.cap_mb.saturating_mul(1024 * 1024);
            self.service = Some(TileService::start(c, self.s.download));
        }
        self.service.as_ref().expect("started above")
    }

    pub(super) fn take_tiles(&mut self, ctx: &egui::Context) {
        let Some(svc) = &self.service else { return };
        for r in svc.poll() {
            match r {
                TileResult::Ready(img) => {
                    self.pending.remove(&img.key);
                    let ci = egui::ColorImage::from_rgba_unmultiplied(
                        [img.width as usize, img.height as usize],
                        &img.rgba,
                    );
                    let k = img.key;
                    let tex = ctx.load_texture(
                        format!("geo-tile-{}-{}-{}", k.z, k.x, k.y),
                        ci,
                        TextureOptions::LINEAR,
                    );
                    self.textures.insert(k, (tex, self.frame));
                }
                TileResult::Missing(k) => {
                    self.pending.remove(&k);
                    self.missing.insert(k);
                }
                TileResult::Failed(k, e) => {
                    self.pending.remove(&k);
                    self.missing.insert(k);
                    self.last_error = Some(e);
                }
            }
        }
        if self.textures.len() > MAX_TEXTURES {
            let mut v: Vec<(TileKey, u64)> = self.textures.iter().map(|(k, t)| (*k, t.1)).collect();
            v.sort_by_key(|x| x.1);
            for (k, _) in v.iter().take(self.textures.len() - MAX_TEXTURES) {
                self.textures.remove(k);
            }
        }
    }

    /// The texture of a tile, or of a parent tile with the part of it (uv).
    pub(super) fn texture_for(&mut self, k: TileKey) -> Option<(egui::TextureId, Rect)> {
        let frame = self.frame;
        if let Some(t) = self.textures.get_mut(&k) {
            t.1 = frame;
            return Some((
                t.0.id(),
                Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)),
            ));
        }
        for up in 1..=4u8 {
            if k.z < up {
                break;
            }
            let p = TileKey {
                z: k.z - up,
                x: k.x >> up,
                y: k.y >> up,
            };
            if let Some(t) = self.textures.get_mut(&p) {
                t.1 = frame;
                let n = f32::from(1u8 << up);
                let (fx, fy) = ((k.x - (p.x << up)) as f32, (k.y - (p.y << up)) as f32);
                let uv = Rect::from_min_max(
                    Pos2::new(fx / n, fy / n),
                    Pos2::new((fx + 1.0) / n, (fy + 1.0) / n),
                );
                return Some((t.0.id(), uv));
            }
        }
        None
    }

    pub(super) fn settings_ui(&mut self, ui: &mut Ui) {
        let mut dl = self.s.download;
        if ui
            .checkbox(&mut dl, "Download missing tiles from OpenStreetMap")
            .on_hover_text("Off by default. When on, the app asks tile.openstreetmap.org for the tiles that are not in the cache (OSM tile usage policy: no bulk downloads).")
            .changed()
        {
            self.s.download = dl;
            if let Some(s) = &self.service {
                s.set_download(dl);
            }
            if dl {
                self.missing.clear();
            }
        }
        ui.horizontal(|ui| {
            ui.label("Cache size limit");
            if ui
                .add(
                    egui::DragValue::new(&mut self.s.cap_mb)
                        .range(10..=20_000)
                        .suffix(" MB"),
                )
                .changed()
            {
                // takes effect when the tile service starts again
                self.service = None;
            }
        });
        ui.label(format!("Cache: {}", default_cache_root().display()));
        ui.horizontal(|ui| {
            ui.label("Remove tracks after");
            ui.add(
                egui::DragValue::new(&mut self.s.max_age_min)
                    .range(1.0..=1440.0)
                    .suffix(" min"),
            );
        });
        if let Some(s) = &self.service {
            use std::sync::atomic::Ordering::Relaxed;
            ui.label(format!(
                "Tiles: {} from the cache, {} downloaded, {} failed, {} dropped",
                s.stats.from_cache.load(Relaxed),
                s.stats.downloaded.load(Relaxed),
                s.stats.failed.load(Relaxed),
                s.stats.dropped.load(Relaxed)
            ));
        }
        if let Some(e) = &self.last_error {
            ui.colored_label(
                Color32::from_rgb(180, 60, 0),
                format!("Last tile error: {e}"),
            );
        }
        ui.label("Map data \u{a9} OpenStreetMap contributors, ODbL. Tiles: openstreetmap.org.");
    }
}

pub(super) fn nice_length(m: f64) -> f64 {
    if !(m > 0.0 && m.is_finite()) {
        return 1.0;
    }
    let p = 10f64.powf(m.log10().floor());
    let f = m / p;
    p * if f >= 5.0 {
        5.0
    } else if f >= 2.0 {
        2.0
    } else {
        1.0
    }
}

pub(super) fn mode_colour(mode: &str) -> Color32 {
    let h = mode.bytes().fold(2166136261u32, |h, b| {
        (h ^ u32::from(b)).wrapping_mul(16777619)
    });
    let hue = (h % 360) as f32 / 360.0;
    egui::ecolor::Hsva::new(hue, 0.85, 0.75, 1.0).into()
}

/// A polyline in positions; a segment that jumps more than half the screen
/// round the world (the date line) is not drawn.
pub(super) fn draw_polyline(
    painter: &egui::Painter,
    v: &MapView,
    c: Pos2,
    pts: &[(f64, f64)],
    stroke: Stroke,
) {
    let mut run: Vec<Pos2> = Vec::new();
    let mut prev_lon: Option<f64> = None;
    let flush = |run: &mut Vec<Pos2>| {
        if run.len() > 1 {
            painter.add(egui::Shape::line(std::mem::take(run), stroke));
        }
        run.clear();
    };
    for &(la, lo) in pts {
        if prev_lon.is_some_and(|p| (p - lo).abs() > 180.0) {
            flush(&mut run);
        }
        let (x, y) = v.to_screen(la, lo);
        if x.abs() > 1e5 || y.abs() > 1e5 {
            flush(&mut run);
        } else {
            run.push(c + Vec2::new(x as f32, y as f32));
        }
        prev_lon = Some(lo);
    }
    flush(&mut run);
}

impl Panel for MapPanel {
    fn id(&self) -> &'static str {
        "geo_map"
    }
    fn title(&self) -> &str {
        "Map"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Map
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        let mut sh = self.sh.borrow_mut();
        for d in cx.new_decodes {
            sh.tracks.feed(d);
        }
        if self.last_purge.is_none_or(|t| t.elapsed().as_secs() >= 10) {
            self.last_purge = Some(Instant::now());
            sh.tracks.purge(now_unix(), self.s.max_age_min * 60.0);
        }
        if let Some((la, lo)) = sh.goto.take() {
            self.view.lat = la;
            self.view.lon = lo;
            self.view.zoom = self.view.zoom.max(8.0);
            self.s.follow_station = false;
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        self.frame += 1;
        self.take_tiles(ui.ctx());
        // a window that is too narrow made the row wrap letter by letter
        ui.set_min_width(520.0);
        ui.horizontal_wrapped(|ui| {
            ui.checkbox(&mut self.s.show_tracks, "Tracks");
            ui.checkbox(&mut self.s.show_loose, "Other positions");
            ui.checkbox(&mut self.s.show_sats, "Satellites");
            ui.checkbox(&mut self.s.show_airports, "Airports");
            ui.checkbox(&mut self.s.show_labels, "Labels");
            self.sources_menu(ui);
            ui.add_enabled(cx.station.position.is_some(), egui::Checkbox::new(&mut self.s.follow_station, "Follow station"))
                .on_disabled_hover_text("Set your position first (Settings > Station)");
            let any = { let sh = self.sh.borrow(); !sh.tracks.is_empty() || !sh.tracks.loose.is_empty() };
            if crate::widgets::act_button(ui, "Clear tracks", any, "No tracks yet").clicked() {
                self.sh.borrow_mut().tracks.clear();
                self.selected = None;
            }
            ui.toggle_value(&mut self.show_settings, "Settings");
        });
        if self.show_settings {
            ui.group(|ui| self.settings_ui(ui));
        }
        {
            let sh = self.sh.borrow();
            let sel = self.selected.as_ref().and_then(|k| sh.tracks.get(k));
            ui.horizontal(|ui| {
                ui.label(format!(
                    "{} tracks, {} other positions",
                    sh.tracks.len(),
                    sh.tracks.loose.len()
                ));
                if let Some(t) = sel {
                    ui.separator();
                    ui.strong(&t.label);
                    ui.label(&t.summary);
                }
            });
        }
        self.draw_map(ui, cx);
        self.s.lat = self.view.lat;
        self.s.lon = self.view.lon;
        self.s.zoom = self.view.zoom;
        if !self.pending.is_empty() {
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(100));
        }
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str::<MapSettings>(saved) {
            self.s = s;
            self.view = MapView {
                lat: if self.s.lat.is_finite() {
                    self.s.lat.clamp(-85.0, 85.0)
                } else {
                    0.0
                },
                lon: if self.s.lon.is_finite() {
                    rusty_air_sdr_geo::locator::wrap180(self.s.lon)
                } else {
                    0.0
                },
                zoom: if self.s.zoom.is_finite() {
                    self.s.zoom.clamp(1.0, 19.0)
                } else {
                    2.0
                },
            };
        }
    }
}
