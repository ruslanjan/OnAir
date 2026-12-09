// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The panels of the platform package `geo` (onair-geo, onair-prop); see
//! `docs/PLATFORM_PLAN.md`. Only that package edits this file.
//!
//! * Map: the positions in the decodes as tracks, the station, satellites
//!   and airports, on OpenStreetMap tiles from a disk cache. Tiles are
//!   downloaded only when the user turns that on (off by default).
//! * Passes: satellite passes from two-line elements, look angles, Doppler,
//!   and Doppler following (retunes the radio).
//! * Locator: Maidenhead locators, coordinate text, distance and bearing.
//! * Airports: search, airports near the station, tune to a channel.
//! * Propagation: HF circuit prediction, path loss, link budgets.

use super::{Panel, PanelCtx, PanelGroup};
use egui::{
    Align2, Color32, FontId, Pos2, Rect, Sense, Stroke, TextureHandle, TextureOptions, Ui, Vec2,
};
use onair_core::ModeId;
use onair_geo::airports::{AirportDb, airband_channels};
use onair_geo::locator::{great_circle, to_dms, to_locator};
use onair_geo::passes::{self, DopplerFollower, Observer, Satellite};
use onair_geo::tiles::{TileConfig, TileKey, TileResult, TileService, default_cache_root};
use onair_geo::track::{TrackStore, unix};
use onair_geo::view::MapView;
use serde::{Deserialize, Serialize};
use std::cell::RefCell;
use std::collections::{HashMap, HashSet};
use std::rc::Rc;
use std::time::{Instant, SystemTime};

/// What the panels of this package share (the UI thread only).
#[derive(Default)]
struct Shared {
    tracks: TrackStore,
    sats: Vec<Satellite>,
    /// NORAD numbers of the satellites drawn on the map.
    sats_on_map: HashSet<u64>,
    /// Airports drawn on the map (index into the built-in table).
    airports_on_map: Vec<usize>,
    /// A position another panel asks the map to show.
    goto: Option<(f64, f64)>,
}

type SharedRc = Rc<RefCell<Shared>>;

/// The panels of this package, in menu order.
pub fn panels() -> Vec<Box<dyn Panel>> {
    let sh: SharedRc = Rc::default();
    vec![
        Box::new(MapPanel::new(sh.clone())),
        Box::new(PassesPanel::new(sh.clone())),
        Box::new(LocatorPanel::default()),
        Box::new(AirportsPanel::new(sh)),
        Box::new(PropPanel::default()),
    ]
}

fn now_unix() -> f64 {
    unix(SystemTime::now())
}

fn age_text(sec: f64) -> String {
    let s = sec.max(0.0) as u64;
    if s < 60 {
        format!("{s} s")
    } else if s < 3600 {
        format!("{} min", s / 60)
    } else {
        format!("{} h {} min", s / 3600, (s % 3600) / 60)
    }
}

fn utc_hms(t: f64) -> String {
    let s = t.rem_euclid(86400.0) as u64;
    format!("{:02}:{:02}:{:02}", s / 3600, (s / 60) % 60, s % 60)
}

// ------------------------------------------------------------------ map

#[derive(Serialize, Deserialize, Clone)]
#[serde(default)]
struct MapSettings {
    lat: f64,
    lon: f64,
    zoom: f64,
    /// Download missing tiles from OpenStreetMap. Off by default.
    download: bool,
    cap_mb: u64,
    show_tracks: bool,
    show_loose: bool,
    show_sats: bool,
    show_airports: bool,
    show_labels: bool,
    /// Tracks not heard for this long are removed, minutes.
    max_age_min: f64,
    follow_station: bool,
}

impl Default for MapSettings {
    fn default() -> Self {
        let v = MapView::default();
        MapSettings {
            lat: v.lat,
            lon: v.lon,
            zoom: v.zoom,
            download: false,
            cap_mb: onair_geo::tiles::DEFAULT_CAP_BYTES / (1024 * 1024),
            show_tracks: true,
            show_loose: true,
            show_sats: true,
            show_airports: true,
            show_labels: true,
            max_age_min: 60.0,
            follow_station: false,
        }
    }
}

/// Most tile textures kept.
const MAX_TEXTURES: usize = 600;

struct MapPanel {
    sh: SharedRc,
    s: MapSettings,
    view: MapView,
    service: Option<TileService>,
    textures: HashMap<TileKey, (TextureHandle, u64)>,
    pending: HashSet<TileKey>,
    missing: HashSet<TileKey>,
    frame: u64,
    last_purge: Option<Instant>,
    selected: Option<String>,
    show_settings: bool,
    last_error: Option<String>,
}

impl MapPanel {
    fn new(sh: SharedRc) -> Self {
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

    fn service(&mut self) -> &TileService {
        if self.service.is_none() {
            let mut c = TileConfig::new(default_cache_root());
            c.cap_bytes = self.s.cap_mb.saturating_mul(1024 * 1024);
            self.service = Some(TileService::start(c, self.s.download));
        }
        self.service.as_ref().expect("started above")
    }

    fn take_tiles(&mut self, ctx: &egui::Context) {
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
    fn texture_for(&mut self, k: TileKey) -> Option<(egui::TextureId, Rect)> {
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

    fn draw_map(&mut self, ui: &mut Ui, cx: &PanelCtx<'_>) {
        let size = ui.available_size().max(Vec2::new(200.0, 150.0));
        let (resp, painter) = ui.allocate_painter(size, Sense::click_and_drag());
        let rect = resp.rect;
        let c = rect.center();
        // input: drag pans, the wheel zooms about the mouse
        if resp.dragged() {
            let d = resp.drag_delta();
            self.view.pan(f64::from(d.x), f64::from(d.y));
            self.s.follow_station = false;
        }
        if resp.hovered() {
            let (scroll, zoom) = ui.input(|i| (i.smooth_scroll_delta.y, i.zoom_delta()));
            let f = if zoom != 1.0 {
                f64::from(zoom)
            } else {
                2f64.powf(f64::from(scroll) / 200.0)
            };
            if f != 1.0 {
                let m = resp.hover_pos().unwrap_or(c) - c;
                self.view.zoom_at(f, f64::from(m.x), f64::from(m.y));
            }
        }
        if self.s.follow_station
            && let Some((la, lo)) = cx.station.position
        {
            self.view.lat = la;
            self.view.lon = lo;
        }
        let to = |v: &MapView, lat: f64, lon: f64| {
            let (x, y) = v.to_screen(lat, lon);
            c + Vec2::new(x as f32, y as f32)
        };
        painter.rect_filled(rect, 0.0, Color32::from_rgb(170, 211, 223));
        // tiles
        let tiles = self
            .view
            .tiles(f64::from(rect.width()), f64::from(rect.height()));
        let mut want = Vec::new();
        let mut drawn = 0;
        for t in &tiles {
            let r = Rect::from_min_size(
                c + Vec2::new(t.x as f32, t.y as f32),
                Vec2::splat(t.size as f32 + 0.5),
            );
            if let Some((id, uv)) = self.texture_for(t.key) {
                painter.image(id, r, uv, Color32::WHITE);
                drawn += 1;
            }
            if !self.textures.contains_key(&t.key)
                && !self.pending.contains(&t.key)
                && !self.missing.contains(&t.key)
            {
                want.push(t.key);
            }
        }
        if !want.is_empty() {
            let svc = self.service();
            let mut sent = Vec::new();
            for k in want.into_iter().take(64) {
                if svc.request(k) {
                    sent.push(k);
                } else {
                    break;
                }
            }
            self.pending.extend(sent);
        }
        if drawn == 0 {
            self.draw_graticule(&painter, rect);
        }
        let v = self.view;
        let sh = self.sh.borrow();
        let now = now_unix();
        let label_font = FontId::proportional(11.0);
        // airports
        if self.s.show_airports && !sh.airports_on_map.is_empty() {
            let db = AirportDb::builtin();
            for &i in &sh.airports_on_map {
                if let Some(a) = db.all().get(i) {
                    let p = to(&v, a.lat, a.lon);
                    if rect.contains(p) {
                        painter.rect_filled(
                            Rect::from_center_size(p, Vec2::splat(7.0)),
                            1.0,
                            Color32::from_rgb(90, 60, 150),
                        );
                        if self.s.show_labels {
                            painter.text(
                                p + Vec2::new(6.0, -6.0),
                                Align2::LEFT_BOTTOM,
                                &a.icao,
                                label_font.clone(),
                                Color32::from_rgb(60, 30, 110),
                            );
                        }
                    }
                }
            }
        }
        // satellites: footprint, ground track, sub-point
        if self.s.show_sats {
            for s in sh.sats.iter().filter(|s| sh.sats_on_map.contains(&s.norad)) {
                let Some((la, lo, alt)) = passes::sub_point(s, now) else {
                    continue;
                };
                let (tr, _) = passes::ground_track(s, now, 0.0, 90.0, 1.0);
                draw_polyline(
                    &painter,
                    &v,
                    c,
                    &tr,
                    Stroke::new(1.0, Color32::from_rgba_unmultiplied(200, 120, 0, 160)),
                );
                let fp = onair_geo::locator::circle_points(
                    la,
                    lo,
                    passes::footprint_radius_km(alt, 0.0),
                    90,
                );
                let mut ring = fp.clone();
                ring.push(fp[0]);
                draw_polyline(
                    &painter,
                    &v,
                    c,
                    &ring,
                    Stroke::new(1.0, Color32::from_rgb(230, 140, 0)),
                );
                let p = to(&v, la, lo);
                painter.circle_filled(p, 5.0, Color32::from_rgb(230, 140, 0));
                painter.text(
                    p + Vec2::new(7.0, 0.0),
                    Align2::LEFT_CENTER,
                    &s.name,
                    label_font.clone(),
                    Color32::BLACK,
                );
            }
        }
        // tracks
        let mut hover: Option<(f32, String)> = None;
        let mouse = resp.hover_pos();
        if self.s.show_loose {
            for (mode, p, summary) in sh.tracks.loose.iter() {
                let q = to(&v, p.lat, p.lon);
                if rect.contains(q) {
                    painter.circle_filled(q, 3.0, Color32::from_rgb(120, 120, 120));
                    if let Some(m) = mouse {
                        let d = m.distance(q);
                        if d < 8.0 && hover.as_ref().is_none_or(|h| d < h.0) {
                            hover = Some((
                                d,
                                format!("{mode}: {summary}\n{} ago", age_text(now - p.t)),
                            ));
                        }
                    }
                }
            }
        }
        if self.s.show_tracks {
            for t in sh.tracks.tracks() {
                let Some(last) = t.last() else { continue };
                let sel = self.selected.as_deref() == Some(t.key.as_str());
                let col = mode_colour(&t.mode);
                let pts: Vec<(f64, f64)> = t.points.iter().map(|p| (p.lat, p.lon)).collect();
                if pts.len() > 1 {
                    draw_polyline(
                        &painter,
                        &v,
                        c,
                        &pts,
                        Stroke::new(if sel { 2.5 } else { 1.2 }, col),
                    );
                }
                let q = to(&v, last.lat, last.lon);
                if !rect.expand(20.0).contains(q) {
                    continue;
                }
                let age = now - last.t;
                let fill = if age > 300.0 {
                    col.gamma_multiply(0.5)
                } else {
                    col
                };
                if let Some(course) = t.course() {
                    let a = (course as f32).to_radians();
                    let dir = Vec2::new(a.sin(), -a.cos());
                    let side = Vec2::new(dir.y, -dir.x);
                    painter.add(egui::Shape::convex_polygon(
                        vec![
                            q + dir * 9.0,
                            q - dir * 5.0 + side * 5.0,
                            q - dir * 5.0 - side * 5.0,
                        ],
                        fill,
                        Stroke::new(1.0, Color32::BLACK),
                    ));
                } else {
                    painter.circle(q, 5.0, fill, Stroke::new(1.0, Color32::BLACK));
                }
                if self.s.show_labels {
                    painter.text(
                        q + Vec2::new(8.0, -2.0),
                        Align2::LEFT_BOTTOM,
                        &t.label,
                        label_font.clone(),
                        Color32::BLACK,
                    );
                }
                if let Some(m) = mouse {
                    let d = m.distance(q);
                    if d < 10.0 && hover.as_ref().is_none_or(|h| d < h.0) {
                        let mut s = format!("{} ({})\n{}", t.label, t.mode, t.summary);
                        if let Some(a) = last.alt_m {
                            s += &format!("\nAltitude {a:.0} m");
                        }
                        if let Some(kt) = t.speed() {
                            s += &format!("\nSpeed {kt:.0} kt");
                        }
                        if let Some(cr) = t.course() {
                            s += &format!("\nCourse {cr:.0}°");
                        }
                        s += &format!(
                            "\n{}  {}\n{} ago, {} reports",
                            to_dms(last.lat, true),
                            to_dms(last.lon, false),
                            age_text(age),
                            t.count
                        );
                        hover = Some((d, s));
                        if resp.clicked() {
                            self.selected = Some(t.key.clone());
                        }
                    }
                }
            }
        }
        drop(sh);
        // the station
        if let Some((la, lo)) = cx.station.position {
            let p = to(&v, la, lo);
            painter.circle_stroke(p, 7.0, Stroke::new(2.0, Color32::RED));
            painter.line_segment(
                [p - Vec2::X * 10.0, p + Vec2::X * 10.0],
                Stroke::new(1.5, Color32::RED),
            );
            painter.line_segment(
                [p - Vec2::Y * 10.0, p + Vec2::Y * 10.0],
                Stroke::new(1.5, Color32::RED),
            );
        }
        // the credit of the map data (OSM licence), the scale, the mouse position
        let credit = "\u{a9} OpenStreetMap contributors";
        let cr = painter.text(
            rect.right_bottom() - Vec2::new(4.0, 2.0),
            Align2::RIGHT_BOTTOM,
            credit,
            FontId::proportional(11.0),
            Color32::BLACK,
        );
        painter.rect_filled(cr.expand(2.0), 2.0, Color32::from_white_alpha(200));
        painter.text(
            rect.right_bottom() - Vec2::new(4.0, 2.0),
            Align2::RIGHT_BOTTOM,
            credit,
            FontId::proportional(11.0),
            Color32::BLACK,
        );
        let mpp = v.metres_per_px();
        let bar_m = nice_length(mpp * 100.0);
        let bar_px = (bar_m / mpp) as f32;
        let b0 = rect.left_bottom() + Vec2::new(8.0, -10.0);
        painter.line_segment(
            [b0, b0 + Vec2::X * bar_px],
            Stroke::new(3.0, Color32::BLACK),
        );
        let bt = if bar_m >= 1000.0 {
            format!("{} km", bar_m / 1000.0)
        } else {
            format!("{bar_m} m")
        };
        painter.text(
            b0 + Vec2::new(0.0, -4.0),
            Align2::LEFT_BOTTOM,
            bt,
            FontId::proportional(11.0),
            Color32::BLACK,
        );
        if let Some(m) = mouse {
            let d = m - c;
            let (la, lo) = v.from_screen(f64::from(d.x), f64::from(d.y));
            let mut s = format!("{la:.4}, {lo:.4}  {}", to_locator(la, lo, 6));
            if let Some((sla, slo)) = cx.station.position {
                let (km, brg) = great_circle(sla, slo, la, lo);
                s += &format!("  {km:.1} km {brg:.0}°");
            }
            painter.text(
                rect.left_top() + Vec2::new(4.0, 4.0),
                Align2::LEFT_TOP,
                s,
                FontId::monospace(11.0),
                Color32::BLACK,
            );
        }
        if let Some((_, h)) = hover {
            resp.on_hover_text(h);
        }
    }

    fn draw_graticule(&self, painter: &egui::Painter, rect: Rect) {
        let c = rect.center();
        let step = if self.view.zoom < 4.0 {
            30.0
        } else if self.view.zoom < 7.0 {
            5.0
        } else {
            1.0
        };
        let stroke = Stroke::new(0.5, Color32::from_rgb(110, 150, 170));
        let mut lat = -80.0;
        while lat <= 80.0 {
            let pts: Vec<(f64, f64)> = (-180..=180)
                .step_by(5)
                .map(|lo| (lat, f64::from(lo)))
                .collect();
            draw_polyline(painter, &self.view, c, &pts, stroke);
            lat += step;
        }
        let mut lon = -180.0;
        while lon < 180.0 {
            let pts: Vec<(f64, f64)> = (-80..=80)
                .step_by(5)
                .map(|la| (f64::from(la), lon))
                .collect();
            draw_polyline(painter, &self.view, c, &pts, stroke);
            lon += step;
        }
        painter.text(
            rect.center_top() + Vec2::new(0.0, 22.0),
            Align2::CENTER_TOP,
            if self.s.download {
                "Loading map tiles…"
            } else {
                "No map tiles in the cache. Downloads from OpenStreetMap are off (see Settings)."
            },
            FontId::proportional(12.0),
            Color32::from_rgb(40, 60, 80),
        );
    }

    fn settings_ui(&mut self, ui: &mut Ui) {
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

fn nice_length(m: f64) -> f64 {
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

fn mode_colour(mode: &str) -> Color32 {
    let h = mode.bytes().fold(2166136261u32, |h, b| {
        (h ^ u32::from(b)).wrapping_mul(16777619)
    });
    let hue = (h % 360) as f32 / 360.0;
    egui::ecolor::Hsva::new(hue, 0.85, 0.75, 1.0).into()
}

/// A polyline in positions; a segment that jumps more than half the screen
/// round the world (the date line) is not drawn.
fn draw_polyline(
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
        ui.horizontal_wrapped(|ui| {
            ui.checkbox(&mut self.s.show_tracks, "Tracks");
            ui.checkbox(&mut self.s.show_loose, "Other positions");
            ui.checkbox(&mut self.s.show_sats, "Satellites");
            ui.checkbox(&mut self.s.show_airports, "Airports");
            ui.checkbox(&mut self.s.show_labels, "Labels");
            ui.add_enabled_ui(cx.station.position.is_some(), |ui| {
                ui.checkbox(&mut self.s.follow_station, "Follow station");
            });
            if ui.button("Clear tracks").clicked() {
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
                    onair_geo::locator::wrap180(self.s.lon)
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

// ------------------------------------------------------------------ passes

#[derive(Serialize, Deserialize, Clone)]
#[serde(default)]
struct PassSettings {
    /// The elements the user loaded (TLE text), kept with the settings.
    tle_text: String,
    min_peak_deg: f64,
    hours: f64,
    /// Downlink frequency per NORAD number, Hz.
    downlinks: Vec<(u64, f64)>,
    on_map: Vec<u64>,
    selected: Option<u64>,
}

impl Default for PassSettings {
    fn default() -> Self {
        PassSettings {
            tle_text: String::new(),
            min_peak_deg: 10.0,
            hours: 24.0,
            downlinks: passes::DOWNLINKS.iter().map(|d| (d.1, d.2)).collect(),
            on_map: Vec::new(),
            selected: None,
        }
    }
}

struct PassesPanel {
    sh: SharedRc,
    s: PassSettings,
    paste: String,
    list: Vec<passes::Pass>,
    list_for: Option<(u64, f64, f64, f64)>,
    follower: Option<DopplerFollower>,
    message: String,
    /// The one-radio plan of the satellites on the map (made on request).
    plan: Option<onair_geo::sched::SchedPlan>,
}

impl PassesPanel {
    fn new(sh: SharedRc) -> Self {
        PassesPanel {
            sh,
            s: PassSettings::default(),
            paste: String::new(),
            list: Vec::new(),
            list_for: None,
            follower: None,
            message: String::new(),
            plan: None,
        }
    }

    fn load_text(&mut self, text: &str) {
        let v = passes::parse_tle_text(text);
        self.message = format!("{} satellites read.", v.len());
        if !v.is_empty() {
            self.s.tle_text = text.chars().take(4_000_000).collect();
        }
        let mut sh = self.sh.borrow_mut();
        sh.sats = v;
        sh.sats_on_map = self.s.on_map.iter().copied().collect();
        self.list_for = None;
    }

    /// One radio for the satellites ticked for the map: which passes it
    /// can take without overlap (see `onair_geo::sched`).
    fn plan_ui(&mut self, ui: &mut Ui, o: &Observer, now: f64) {
        use onair_geo::sched;
        ui.collapsing("Plan for one radio (the satellites on the map)", |ui| {
            if ui.button("Make the plan").clicked() {
                let sh = self.sh.borrow();
                let mut v = Vec::new();
                for (i, s) in sh.sats.iter().enumerate() {
                    if !self.s.on_map.contains(&s.norad) {
                        continue;
                    }
                    let t1 = now + self.s.hours * 3600.0;
                    for pass in passes::find_passes(s, o, now, t1, 0.0) {
                        v.push(sched::SchedPass {
                            sat: i,
                            priority: 0,
                            pass,
                        });
                    }
                }
                let prm = sched::SchedParams {
                    min_el_deg: self.s.min_peak_deg,
                    ..Default::default()
                };
                self.plan = Some(sched::plan_passes(&v, &[], now, &prm));
            }
            let Some(plan) = &self.plan else { return };
            let sh = self.sh.borrow();
            let name = |i: usize| sh.sats.get(i).map(|s| s.name.as_str()).unwrap_or("?");
            egui::Grid::new("geo-plan-grid")
                .striped(true)
                .show(ui, |ui| {
                    for h in ["Satellite", "From (UTC)", "To", "Max el", "Note"] {
                        ui.strong(h);
                    }
                    ui.end_row();
                    for s in &plan.slots {
                        ui.label(name(s.sp.sat));
                        ui.label(utc_hms(s.start));
                        ui.label(utc_hms(s.end));
                        ui.label(format!("{:.0}°", s.sp.pass.max_el_deg));
                        ui.label(if s.trimmed { "part of the pass" } else { "" });
                        ui.end_row();
                    }
                    for d in &plan.dropped {
                        ui.weak(name(d.sp.sat));
                        ui.weak(utc_hms(d.sp.pass.aos));
                        ui.weak(utc_hms(d.sp.pass.los));
                        ui.weak(format!("{:.0}°", d.sp.pass.max_el_deg));
                        ui.weak(format!("not taken: {}", d.why.text()));
                        ui.end_row();
                    }
                });
        });
    }

    fn downlink(&self, norad: u64) -> Option<f64> {
        self.s.downlinks.iter().find(|d| d.0 == norad).map(|d| d.1)
    }
}

fn observer(cx: &PanelCtx<'_>) -> Option<Observer> {
    cx.station.position.map(|(la, lo)| Observer {
        lat_deg: la,
        lon_deg: lo,
        alt_km: cx.station.altitude_m / 1000.0,
    })
}

impl Panel for PassesPanel {
    fn id(&self) -> &'static str {
        "geo_passes"
    }
    fn title(&self) -> &str {
        "Satellite passes"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Map
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        // Doppler following runs also while the window is closed
        let (Some(f), Some(o), Some(sel)) = (self.follower.as_mut(), observer(cx), self.s.selected)
        else {
            return;
        };
        let sh = self.sh.borrow();
        let Some(s) = sh.sats.iter().find(|s| s.norad == sel) else {
            return;
        };
        let now = now_unix();
        if passes::look_at(s, &o, now).is_some_and(|l| l.el_deg > -1.0)
            && let Some(hz) = f.step(s, &o, now)
        {
            cx.tune(Some(hz - cx.offset), None);
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.horizontal(|ui| {
            if ui.button("Open TLE file…").clicked()
                && let Some(p) = rfd::FileDialog::new()
                    .add_filter("Elements", &["txt", "tle", "3le"])
                    .pick_file()
            {
                match std::fs::read(&p) {
                    Ok(b) if b.len() <= 8_000_000 => self.load_text(&String::from_utf8_lossy(&b)),
                    Ok(_) => self.message = "The file is too large.".into(),
                    Err(e) => self.message = e.to_string(),
                }
            }
            ui.label(&self.message);
        });
        ui.collapsing("Paste elements", |ui| {
            ui.add(
                egui::TextEdit::multiline(&mut self.paste)
                    .desired_rows(3)
                    .hint_text("Name\n1 25544U ...\n2 25544 ..."),
            );
            if ui.button("Read").clicked() {
                let t = std::mem::take(&mut self.paste);
                self.load_text(&t);
            }
        });
        let Some(o) = observer(cx) else {
            ui.label("Set the station position (Station… in the top bar) to see passes.");
            return;
        };
        let now = now_unix();
        let sats: Vec<(u64, String, f64, f64)> = {
            let sh = self.sh.borrow();
            sh.sats
                .iter()
                .map(|s| {
                    (
                        s.norad,
                        s.name.clone(),
                        passes::tle_age_days(s, now),
                        s.period_min(),
                    )
                })
                .collect()
        };
        if sats.is_empty() {
            ui.label("No elements loaded. Open a TLE file (for example from celestrak.org) or paste the lines.");
            return;
        }
        ui.horizontal(|ui| {
            ui.label("Peak at least");
            ui.add(
                egui::DragValue::new(&mut self.s.min_peak_deg)
                    .range(0.0..=90.0)
                    .suffix("°"),
            );
            ui.label("Next");
            ui.add(
                egui::DragValue::new(&mut self.s.hours)
                    .range(1.0..=240.0)
                    .suffix(" h"),
            );
        });
        egui::ScrollArea::vertical()
            .id_salt("geo-sats")
            .max_height(140.0)
            .show(ui, |ui| {
                egui::Grid::new("geo-sat-grid")
                    .striped(true)
                    .show(ui, |ui| {
                        ui.strong("Satellite");
                        ui.strong("Az");
                        ui.strong("El");
                        ui.strong("Elements");
                        ui.strong("Map");
                        ui.end_row();
                        let sh = self.sh.borrow();
                        for (norad, name, age, _) in &sats {
                            let s = sh.sats.iter().find(|s| s.norad == *norad);
                            let look = s.and_then(|s| passes::look_at(s, &o, now));
                            if ui
                                .selectable_label(self.s.selected == Some(*norad), name)
                                .clicked()
                            {
                                self.s.selected = Some(*norad);
                                self.follower = None;
                                self.list_for = None;
                            }
                            match look {
                                Some(l) => {
                                    ui.label(format!("{:.0}°", l.az_deg));
                                    ui.label(format!("{:.0}°", l.el_deg));
                                }
                                None => {
                                    ui.label("--");
                                    ui.label("--");
                                }
                            }
                            let fresh = passes::tle_freshness(*age);
                            ui.label(format!("{age:.1} d ({fresh:?})"));
                            let mut on = self.s.on_map.contains(norad);
                            if ui.checkbox(&mut on, "").changed() {
                                self.s.on_map.retain(|n| n != norad);
                                if on {
                                    self.s.on_map.push(*norad);
                                }
                            }
                            ui.end_row();
                        }
                    });
            });
        self.sh.borrow_mut().sats_on_map = self.s.on_map.iter().copied().collect();
        self.plan_ui(ui, &o, now);
        let Some(sel) = self.s.selected else { return };
        let key = (sel, self.s.min_peak_deg, self.s.hours, (now / 60.0).floor());
        if self.list_for != Some(key) {
            let sh = self.sh.borrow();
            self.list = sh
                .sats
                .iter()
                .find(|s| s.norad == sel)
                .map(|s| {
                    passes::find_passes_peak(
                        s,
                        &o,
                        now,
                        now + self.s.hours * 3600.0,
                        0.0,
                        self.s.min_peak_deg,
                    )
                })
                .unwrap_or_default();
            self.list_for = Some(key);
        }
        ui.separator();
        let mut f = self.downlink(sel).unwrap_or(0.0) / 1e6;
        ui.horizontal(|ui| {
            ui.label("Downlink");
            if ui
                .add(
                    egui::DragValue::new(&mut f)
                        .range(0.0..=100_000.0)
                        .speed(0.001)
                        .max_decimals(6)
                        .suffix(" MHz"),
                )
                .changed()
            {
                self.s.downlinks.retain(|d| d.0 != sel);
                if f > 0.0 {
                    self.s.downlinks.push((sel, f * 1e6));
                }
                self.follower = None;
            }
        });
        if f > 0.0 {
            let sh = self.sh.borrow();
            if let Some(l) = sh
                .sats
                .iter()
                .find(|s| s.norad == sel)
                .and_then(|s| passes::look_at(s, &o, now))
            {
                let d = passes::doppler_hz(f * 1e6, l.range_rate_kms);
                ui.label(format!(
                    "Now: azimuth {:.1}°, elevation {:.1}°, range {:.0} km, Doppler {:+.0} Hz",
                    l.az_deg, l.el_deg, l.range_km, d
                ));
            }
            drop(sh);
            let mut on = self.follower.is_some();
            if ui
                .checkbox(
                    &mut on,
                    "Follow the Doppler shift (retunes the radio while the satellite is up)",
                )
                .changed()
            {
                self.follower = on.then(|| DopplerFollower::new(f * 1e6, 150.0));
            }
            if ui.button("Tune to the downlink").clicked() {
                cx.tune(Some(f * 1e6), Some(0.0));
            }
        }
        ui.label("Passes (UTC):");
        egui::ScrollArea::vertical()
            .id_salt("geo-passes")
            .show(ui, |ui| {
                egui::Grid::new("geo-pass-grid")
                    .striped(true)
                    .show(ui, |ui| {
                        for h in [
                            "Rise", "Peak", "Set", "Max el", "Rise az", "Set az", "Length",
                        ] {
                            ui.strong(h);
                        }
                        ui.end_row();
                        for p in &self.list {
                            let day = ((p.aos - now) / 86400.0).floor();
                            let tag = if day >= 1.0 {
                                format!(" +{day:.0}d")
                            } else {
                                String::new()
                            };
                            ui.label(format!("{}{tag}", utc_hms(p.aos)));
                            ui.label(utc_hms(p.tca));
                            ui.label(utc_hms(p.los));
                            ui.label(format!("{:.0}°", p.max_el_deg));
                            ui.label(format!("{:.0}°", p.aos_az_deg));
                            ui.label(format!("{:.0}°", p.los_az_deg));
                            ui.label(format!("{:.0} min", p.duration() / 60.0));
                            ui.end_row();
                        }
                    });
            });
        ui.ctx()
            .request_repaint_after(std::time::Duration::from_secs(1));
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str::<PassSettings>(saved) {
            self.s = s;
            let t = self.s.tle_text.clone();
            if !t.is_empty() {
                self.load_text(&t);
            }
        }
    }
}

// ------------------------------------------------------------------ locator

#[derive(Default)]
struct LocatorPanel {
    text: String,
}

impl Panel for LocatorPanel {
    fn id(&self) -> &'static str {
        "geo_locator"
    }
    fn title(&self) -> &str {
        "Locator and distance"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Map
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.label("A locator (KO24pq) or a position (54.687 25.280, 54°41'13\"N 25°16'48\"E):");
        ui.text_edit_singleline(&mut self.text);
        match onair_geo::parse_position(&self.text) {
            Some((la, lo)) => {
                egui::Grid::new("geo-loc").num_columns(2).show(ui, |ui| {
                    ui.label("Position");
                    ui.monospace(format!("{la:.5}, {lo:.5}"));
                    ui.end_row();
                    ui.label("");
                    ui.monospace(format!("{}  {}", to_dms(la, true), to_dms(lo, false)));
                    ui.end_row();
                    ui.label("Locator");
                    ui.monospace(to_locator(la, lo, 8));
                    ui.end_row();
                    if let Some((sla, slo)) = cx.station.position {
                        let (km, brg) = great_circle(sla, slo, la, lo);
                        let (_, back) = great_circle(la, lo, sla, slo);
                        let g = onair_geo::kin::geodesic_inverse(sla, slo, la, lo);
                        ui.label("From the station");
                        ui.monospace(format!(
                            "{km:.1} km ({:.1} km on WGS-84), bearing {brg:.1}°, back {back:.1}°",
                            g.dist_m / 1000.0
                        ));
                        ui.end_row();
                        ui.label("Long path");
                        ui.monospace(format!(
                            "{:.1} km, bearing {:.1}°",
                            40_030.2 - km,
                            (brg + 180.0) % 360.0
                        ));
                        ui.end_row();
                    }
                });
                if ui.button("Set as the station position").clicked() {
                    cx.set_station(cx.station.clone().at(la, lo));
                }
            }
            None if self.text.trim().is_empty() => {}
            None => {
                ui.colored_label(
                    Color32::from_rgb(180, 60, 0),
                    "Not a locator or a position.",
                );
            }
        }
        if let Some(l) = cx.station.locator() {
            ui.separator();
            ui.label(format!("Station locator: {l}"));
        }
    }
}

// ------------------------------------------------------------------ airports

type DbSlot = std::sync::Arc<std::sync::OnceLock<&'static AirportDb>>;
/// The query, radius and home position that gave the current hits.
type HitsKey = (String, f64, Option<(f64, f64)>);

struct AirportsPanel {
    sh: SharedRc,
    query: String,
    radius_km: f64,
    hits: Vec<onair_geo::airports::AirportHit>,
    hits_for: Option<HitsKey>,
    selected: Option<usize>,
    db: DbSlot,
    loading: bool,
}

impl AirportsPanel {
    fn new(sh: SharedRc) -> Self {
        AirportsPanel {
            sh,
            query: String::new(),
            radius_km: 50.0,
            hits: Vec::new(),
            hits_for: None,
            selected: None,
            db: DbSlot::default(),
            loading: false,
        }
    }

    /// The table, read on a worker thread the first time (never on the UI thread).
    fn db(&mut self) -> Option<&'static AirportDb> {
        if let Some(d) = self.db.get() {
            return Some(d);
        }
        if !self.loading {
            self.loading = true;
            let slot = self.db.clone();
            let _ = std::thread::Builder::new()
                .name("onair-airports".into())
                .spawn(move || {
                    let _ = slot.set(AirportDb::builtin());
                });
        }
        None
    }
}

impl Panel for AirportsPanel {
    fn id(&self) -> &'static str {
        "geo_airports"
    }
    fn title(&self) -> &str {
        "Airports"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Map
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let Some(db) = self.db() else {
            ui.label("Reading the airport table…");
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(100));
            return;
        };
        ui.horizontal(|ui| {
            ui.label("Search");
            ui.text_edit_singleline(&mut self.query).on_hover_text(
                "ICAO or IATA code, name or city. Empty: airports near the station.",
            );
            ui.label("Near");
            ui.add(
                egui::DragValue::new(&mut self.radius_km)
                    .range(1.0..=1000.0)
                    .suffix(" km"),
            );
        });
        let from = cx.station.position;
        let key = (self.query.trim().to_owned(), self.radius_km, from);
        if self.hits_for.as_ref() != Some(&key) {
            self.hits = if key.0.is_empty() {
                from.map(|(la, lo)| db.nearby(la, lo, self.radius_km, 200, true))
                    .unwrap_or_default()
            } else {
                db.search(&key.0, 60, from, false)
            };
            self.hits_for = Some(key);
            self.sh.borrow_mut().airports_on_map = self.hits.iter().map(|h| h.index).collect();
        }
        if self.hits.is_empty() {
            ui.label(if from.is_none() && self.query.trim().is_empty() {
                "Type a code or a name (or set the station position to list the airports near it)."
            } else {
                "No airport found."
            });
        }
        egui::ScrollArea::vertical()
            .id_salt("geo-airports")
            .max_height(200.0)
            .show(ui, |ui| {
                for h in &self.hits {
                    let a = &db.all()[h.index];
                    let km = h.km.map(|k| format!("  {k:.0} km")).unwrap_or_default();
                    let t = format!("{}  {}  {}, {}{km}", a.icao, a.name, a.city, a.country);
                    if ui
                        .selectable_label(self.selected == Some(h.index), t)
                        .clicked()
                    {
                        self.selected = Some(h.index);
                    }
                }
            });
        let Some(a) = self.selected.and_then(|i| db.all().get(i)) else {
            return;
        };
        ui.separator();
        ui.horizontal(|ui| {
            ui.strong(format!("{} {}", a.icao, a.name));
            if ui.button("Show on the map").clicked() {
                self.sh.borrow_mut().goto = Some((a.lat, a.lon));
            }
        });
        ui.label(format!(
            "{}  {}, elevation {} ft",
            to_dms(a.lat, true),
            to_dms(a.lon, false),
            a.elev_ft
        ));
        for ch in airband_channels(a) {
            ui.horizontal(|ui| {
                ui.monospace(format!(
                    "{:.4} MHz{}",
                    ch.hz / 1e6,
                    if ch.is_833 { " (8.33)" } else { "" }
                ));
                ui.label(&ch.label);
                if ui.small_button("Tune").clicked() {
                    cx.set_mode(ModeId("airband"));
                    cx.tune(Some(ch.hz), Some(0.0));
                }
            });
        }
        let other: Vec<String> = a
            .freqs
            .iter()
            .filter(|f| !f.airband())
            .map(|f| format!("{} {:.3} MHz", f.kind, f64::from(f.khz) / 1000.0))
            .collect();
        if !other.is_empty() {
            ui.label(format!("Other: {}", other.join(", ")));
        }
        ui.small("OurAirports data (public domain). Can be out of date: not for navigation.");
    }
}

// ------------------------------------------------------------------ propagation

/// Days since 1970-01-01 to (year, month, day), proleptic Gregorian.
fn civil_from_days(z: i64) -> (i32, u32, u32) {
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    let y = (yoe + era * 400 + i64::from(m <= 2)) as i32;
    (y, m, d)
}

const NOISE_ENVS: [&str; 4] = ["Quiet rural", "Rural", "Residential", "City"];

#[derive(Clone, Serialize, Deserialize)]
#[serde(default)]
struct PropSettings {
    tab: u8,
    /// The far end: a locator or a position.
    target: String,
    /// 0: this month.
    month: u32,
    r12: f64,
    tx_power_w: f64,
    tx_gain_dbi: f64,
    rx_gain_dbi: f64,
    /// A mode id of the thresholds table, or empty for the values below.
    mode: String,
    bandwidth_hz: f64,
    required_snr_db: f64,
    noise_env: usize,
    link: onair_prop::sat::Link,
    /// Longitude of a GEO slot; None: use the elevation and range of `link`.
    geo_lon: Option<f64>,
}

impl Default for PropSettings {
    fn default() -> Self {
        PropSettings {
            tab: 0,
            target: String::new(),
            month: 0,
            r12: 80.0,
            tx_power_w: 100.0,
            tx_gain_dbi: 2.0,
            rx_gain_dbi: 2.0,
            mode: "ssb".into(),
            bandwidth_hz: 2700.0,
            required_snr_db: 20.0,
            noise_env: 2,
            link: onair_prop::sat::Link::default(),
            geo_lon: Some(19.2),
        }
    }
}

type ChartSlot = std::sync::Arc<std::sync::Mutex<Option<onair_prop::hf::Chart>>>;

#[derive(Default)]
struct PropPanel {
    s: PropSettings,
    /// The input of the shown chart.
    chart_for: Option<String>,
    chart: Option<onair_prop::hf::Chart>,
    job: Option<ChartSlot>,
}

impl PropPanel {
    fn hf_path(&self, st: (f64, f64), to: (f64, f64)) -> onair_prop::hf::Path {
        let (y, m, d) = civil_from_days((now_unix() / 86_400.0).floor() as i64);
        let (bw, snr) = match onair_prop::mode_snr::find_mode_threshold(&self.s.mode) {
            Some(t) => (
                t.bw_hz,
                t.required_snr_db(onair_prop::mode_snr::Condition::Fading),
            ),
            None => (self.s.bandwidth_hz, self.s.required_snr_db),
        };
        onair_prop::hf::Path {
            tx_lat: st.0,
            tx_lon: st.1,
            rx_lat: to.0,
            rx_lon: to.1,
            year: y,
            month: if (1..=12).contains(&self.s.month) {
                self.s.month
            } else {
                m
            },
            day: d,
            r12: self.s.r12,
            tx_power_dbw: 10.0 * self.s.tx_power_w.max(1e-3).log10(),
            tx_gain_dbi: self.s.tx_gain_dbi,
            rx_gain_dbi: self.s.rx_gain_dbi,
            bandwidth_hz: bw,
            required_snr_db: snr,
            noise_env: self.s.noise_env,
            ..onair_prop::hf::Path::default()
        }
    }

    fn hf_ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        egui::Grid::new("geo-prop-hf")
            .num_columns(2)
            .show(ui, |ui| {
                ui.label("Far end (locator or position)");
                ui.text_edit_singleline(&mut self.s.target);
                ui.end_row();
                ui.label("Month (0: this month)");
                ui.add(egui::DragValue::new(&mut self.s.month).range(0..=12));
                ui.end_row();
                ui.label("Sunspot number R12");
                ui.add(egui::DragValue::new(&mut self.s.r12).range(0.0..=250.0));
                ui.end_row();
                ui.label("Power (W)");
                ui.add(egui::DragValue::new(&mut self.s.tx_power_w).range(0.01..=100_000.0));
                ui.end_row();
                ui.label("Antenna gain TX / RX (dBi)");
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut self.s.tx_gain_dbi).range(-30.0..=30.0));
                    ui.add(egui::DragValue::new(&mut self.s.rx_gain_dbi).range(-30.0..=30.0));
                });
                ui.end_row();
                ui.label("Mode");
                egui::ComboBox::from_id_salt("geo-prop-mode")
                    .selected_text(
                        match onair_prop::mode_snr::find_mode_threshold(&self.s.mode) {
                            Some(t) => t.name,
                            None => "Custom",
                        },
                    )
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut self.s.mode, String::new(), "Custom");
                        for t in &onair_prop::mode_snr::MODE_THRESHOLDS {
                            ui.selectable_value(&mut self.s.mode, t.id.to_string(), t.name);
                        }
                    });
                ui.end_row();
                if onair_prop::mode_snr::find_mode_threshold(&self.s.mode).is_none() {
                    ui.label("Bandwidth (Hz) / required SNR (dB)");
                    ui.horizontal(|ui| {
                        ui.add(egui::DragValue::new(&mut self.s.bandwidth_hz).range(1.0..=1e7));
                        ui.add(
                            egui::DragValue::new(&mut self.s.required_snr_db).range(-40.0..=60.0),
                        );
                    });
                    ui.end_row();
                }
                ui.label("Noise at the far end");
                egui::ComboBox::from_id_salt("geo-prop-noise")
                    .selected_text(NOISE_ENVS[self.s.noise_env.min(3)])
                    .show_ui(ui, |ui| {
                        for (i, n) in NOISE_ENVS.iter().enumerate() {
                            ui.selectable_value(&mut self.s.noise_env, i, *n);
                        }
                    });
                ui.end_row();
            });
        let Some(st) = cx.station.position else {
            ui.label("Set the station position first (for example in the locator panel).");
            return;
        };
        let Some(to) = onair_geo::parse_position(&self.s.target) else {
            ui.label("Type the far end as a locator or a position.");
            return;
        };
        let path = self.hf_path(st, to);
        let key = format!("{path:?}");
        if let Some(slot) = &self.job
            && let Some(c) = slot.lock().ok().and_then(|mut g| g.take())
        {
            self.chart = Some(c);
            self.job = None;
        }
        if self.job.is_none() && self.chart_for.as_deref() != Some(key.as_str()) {
            let slot = ChartSlot::default();
            let out = slot.clone();
            let spawned = std::thread::Builder::new()
                .name("geo-prop-chart".into())
                .spawn(move || {
                    let c = onair_prop::hf::chart(path, &onair_prop::hf::HAM_BANDS_MHZ);
                    if let Ok(mut g) = out.lock() {
                        *g = Some(c);
                    }
                });
            if spawned.is_ok() {
                self.job = Some(slot);
                self.chart_for = Some(key);
            }
        }
        if self.job.is_some() {
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(100));
        }
        let (km, brg) = great_circle(st.0, st.1, to.0, to.1);
        ui.label(format!(
            "{km:.0} km, bearing {brg:.0}°, month {}, SSN {:.0}, required SNR {:.0} dB in {:.0} Hz",
            path.month, path.r12, path.required_snr_db, path.bandwidth_hz
        ));
        let Some(c) = &self.chart else {
            ui.spinner();
            return;
        };
        let now_h = ((now_unix() / 3600.0) % 24.0) as usize;
        let nf = c.freq_mhz.len();
        let cell = Vec2::new(22.0, 18.0);
        let left = 52.0;
        let size = Vec2::new(left + cell.x * 24.0, cell.y * (nf as f32 + 2.0));
        let (rect, resp) = ui.allocate_exact_size(size, Sense::hover());
        let p = ui.painter_at(rect);
        let font = FontId::monospace(10.0);
        let text = ui.visuals().text_color();
        for (i, f) in c.freq_mhz.iter().enumerate() {
            let y = rect.top() + cell.y * (nf - 1 - i) as f32;
            p.text(
                Pos2::new(rect.left() + 2.0, y + cell.y / 2.0),
                Align2::LEFT_CENTER,
                format!("{f:.2}"),
                font.clone(),
                text,
            );
            for h in 0..24 {
                let r = c.rel[h * nf + i].clamp(0.0, 1.0);
                let col =
                    Color32::from_rgb((200.0 * (1.0 - r)) as u8 + 30, (190.0 * r) as u8 + 30, 40);
                let x = rect.left() + left + cell.x * h as f32;
                p.rect_filled(
                    Rect::from_min_size(Pos2::new(x, y), cell - Vec2::splat(1.0)),
                    0.0,
                    col,
                );
            }
        }
        let yb = rect.top() + cell.y * nf as f32;
        for h in (0..24).step_by(3) {
            let x = rect.left() + left + cell.x * h as f32;
            p.text(
                Pos2::new(x, yb + 2.0),
                Align2::LEFT_TOP,
                format!("{h:02}"),
                font.clone(),
                text,
            );
        }
        let xn = rect.left() + left + cell.x * (now_h as f32 + 0.5);
        p.line_segment(
            [Pos2::new(xn, rect.top()), Pos2::new(xn, yb)],
            Stroke::new(1.5, Color32::WHITE),
        );
        p.text(
            Pos2::new(rect.left() + 2.0, yb + 2.0),
            Align2::LEFT_TOP,
            "UTC",
            font,
            text,
        );
        if let Some(pos) = resp.hover_pos() {
            let h = ((pos.x - rect.left() - left) / cell.x).floor();
            let row = ((pos.y - rect.top()) / cell.y).floor();
            if (0.0..24.0).contains(&h) && row >= 0.0 && (row as usize) < nf {
                let (h, i) = (h as usize, nf - 1 - row as usize);
                resp.on_hover_text(format!(
                    "{h:02} UTC, {:.2} MHz: reliability {:.0} %, SNR {:.0} dB, MUF {:.1} MHz",
                    c.freq_mhz[i],
                    c.rel[h * nf + i] * 100.0,
                    c.snr[h * nf + i],
                    c.muf[h]
                ));
            }
        }
        ui.label(format!(
            "Now ({now_h:02} UTC): MUF {:.1} MHz, OWF {:.1} MHz, LUF {}",
            c.muf[now_h],
            c.owf[now_h],
            if c.luf[now_h] > 0.0 {
                format!("{:.1} MHz", c.luf[now_h])
            } else {
                "none".into()
            }
        ));
        ui.small("Green: the band works on most days. ITU-R P.533 monthly median prediction.");
    }

    fn sat_ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let l = &mut self.s.link;
        let mut geo = self.s.geo_lon.is_some();
        egui::Grid::new("geo-prop-sat")
            .num_columns(2)
            .show(ui, |ui| {
                ui.label("Frequency (GHz)");
                ui.add(
                    egui::DragValue::new(&mut l.f_ghz)
                        .range(0.1..=50.0)
                        .speed(0.01),
                );
                ui.end_row();
                ui.label("Satellite EIRP (dBW)");
                ui.add(egui::DragValue::new(&mut l.eirp_dbw).range(-30.0..=80.0));
                ui.end_row();
                ui.label("Dish gain (dBi) / diameter (m)");
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut l.rx_gain_dbi).range(-10.0..=70.0));
                    ui.add(
                        egui::DragValue::new(&mut l.antenna_m)
                            .range(0.05..=20.0)
                            .speed(0.01),
                    );
                });
                ui.end_row();
                ui.label("LNB noise figure / feeder loss (dB)");
                ui.horizontal(|ui| {
                    ui.add(
                        egui::DragValue::new(&mut l.rx_noise_figure_db)
                            .range(0.0..=20.0)
                            .speed(0.05),
                    );
                    ui.add(
                        egui::DragValue::new(&mut l.rx_feeder_db)
                            .range(0.0..=30.0)
                            .speed(0.05),
                    );
                });
                ui.end_row();
                ui.label("Bandwidth (MHz) / required C/N (dB)");
                let mut mhz = l.bandwidth_hz / 1e6;
                ui.horizontal(|ui| {
                    ui.add(
                        egui::DragValue::new(&mut mhz)
                            .range(0.001..=500.0)
                            .speed(0.01),
                    );
                    ui.add(egui::DragValue::new(&mut l.required_snr_db).range(-20.0..=40.0));
                });
                l.bandwidth_hz = mhz * 1e6;
                ui.end_row();
                ui.label("Rain R0.01 (mm/h) / availability (%)");
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut l.rain_r001).range(0.0..=200.0));
                    ui.add(
                        egui::DragValue::new(&mut l.availability_pct)
                            .range(50.0..=99.999)
                            .speed(0.01),
                    );
                });
                ui.end_row();
                ui.checkbox(&mut geo, "Geostationary slot (°E)");
                if geo {
                    let mut v = self.s.geo_lon.unwrap_or(0.0);
                    ui.add(
                        egui::DragValue::new(&mut v)
                            .range(-180.0..=180.0)
                            .speed(0.1),
                    );
                    self.s.geo_lon = Some(v);
                } else {
                    self.s.geo_lon = None;
                    ui.horizontal(|ui| {
                        ui.label("elevation");
                        ui.add(egui::DragValue::new(&mut l.elev_deg).range(0.1..=90.0));
                        ui.label("range km");
                        ui.add(egui::DragValue::new(&mut l.range_km).range(100.0..=50_000.0));
                    });
                }
                ui.end_row();
            });
        let mut link = *l;
        if let (Some(slot), Some((la, lo))) = (self.s.geo_lon, cx.station.position) {
            let k =
                onair_prop::sat::look(la, lo, cx.station.altitude_m / 1000.0, 0.0, slot, 35_786.0);
            ui.label(format!(
                "Look angles: azimuth {:.1}°, elevation {:.1}°, range {:.0} km",
                k.az_deg, k.elev_deg, k.range_km
            ));
            if k.elev_deg <= 0.0 {
                ui.colored_label(
                    Color32::from_rgb(180, 60, 0),
                    "The satellite is below the horizon.",
                );
                return;
            }
            link.elev_deg = k.elev_deg;
            link.range_km = k.range_km;
            link.st_lat = la;
            link.st_h_km = cx.station.altitude_m.max(0.0) / 1000.0;
        } else if self.s.geo_lon.is_some() {
            ui.label("Set the station position to get the look angles.");
            return;
        }
        let b = onair_prop::sat::budget(&link);
        egui::Grid::new("geo-prop-budget")
            .num_columns(2)
            .striped(true)
            .show(ui, |ui| {
                for (k, v) in [
                    ("Free-space loss", format!("{:.2} dB", b.fspl_db)),
                    (
                        "Gases / rain / scintillation",
                        format!("{:.2} / {:.2} / {:.2} dB", b.gas_db, b.rain_db, b.scint_db),
                    ),
                    (
                        "Sky / system temperature",
                        format!("{:.0} K / {:.0} K", b.sky_k, b.tsys_k),
                    ),
                    ("G/T", format!("{:.1} dB/K", b.gt_db_k)),
                    ("C/N0", format!("{:.1} dBHz", b.cn0_db_hz)),
                    ("C/N clear sky", format!("{:.1} dB", b.clear_sky_cn_db)),
                    (
                        "C/N with rain",
                        format!(
                            "{:.1} dB ({:.3} % of the year)",
                            b.cn_db,
                            100.0 - link.availability_pct
                        ),
                    ),
                    ("Margin", format!("{:+.1} dB", b.margin_db)),
                ] {
                    ui.label(k);
                    ui.monospace(v);
                    ui.end_row();
                }
            });
    }

    fn modes_ui(&mut self, ui: &mut Ui) {
        ui.label("Measured decode thresholds (90 % decoded, generated signals):");
        egui::ScrollArea::vertical()
            .max_height(400.0)
            .show(ui, |ui| {
                egui::Grid::new("geo-prop-modes")
                    .num_columns(5)
                    .striped(true)
                    .show(ui, |ui| {
                        for h in ["Mode", "Bandwidth", "White noise", "Impairments", "Fading"] {
                            ui.strong(h);
                        }
                        ui.end_row();
                        let opt = |v: Option<f64>| {
                            v.map_or_else(|| "-".to_string(), |v| format!("{v:.0} dB"))
                        };
                        for t in &onair_prop::mode_snr::MODE_THRESHOLDS {
                            ui.label(t.name);
                            ui.monospace(if t.bw_hz >= 1e6 {
                                format!("{:.2} MHz", t.bw_hz / 1e6)
                            } else {
                                format!("{:.1} kHz", t.bw_hz / 1e3)
                            });
                            ui.monospace(format!("{:.0} dB", t.awgn_db));
                            ui.monospace(opt(t.combined_db));
                            ui.monospace(opt(t.fading_db));
                            ui.end_row();
                        }
                    });
            });
    }
}

impl Panel for PropPanel {
    fn id(&self) -> &'static str {
        "geo_prop"
    }
    fn title(&self) -> &str {
        "Propagation"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Map
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.horizontal(|ui| {
            ui.selectable_value(&mut self.s.tab, 0, "HF path");
            ui.selectable_value(&mut self.s.tab, 1, "Satellite link");
            ui.selectable_value(&mut self.s.tab, 2, "Mode thresholds");
        });
        ui.separator();
        match self.s.tab {
            1 => self.sat_ui(ui, cx),
            2 => self.modes_ui(ui),
            _ => self.hf_ui(ui, cx),
        }
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(mut s) = serde_json::from_str::<PropSettings>(saved) {
            s.noise_env = s.noise_env.min(3);
            s.month = s.month.min(12);
            if !s.r12.is_finite() {
                s.r12 = 80.0;
            }
            self.s = s;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ids_and_settings() {
        let p = panels();
        assert!(p.iter().all(|p| p.id().starts_with("geo_")));
        let mut m = MapPanel::new(Rc::default());
        assert!(!m.s.download, "tile downloads are off by default");
        m.load("{\"lat\": 1e400, \"download\": true}");
        m.load("not json");
        m.load("{\"lat\": 54.0, \"lon\": 25.0, \"zoom\": 99}");
        assert_eq!(m.view.zoom, 19.0);
        let s = m.save().unwrap();
        assert!(s.contains("\"download\":false"));
        let mut ps = PassesPanel::new(Rc::default());
        ps.load("{\"tle_text\": \"garbage\"}");
        assert!(ps.sh.borrow().sats.is_empty());
        assert_eq!(nice_length(1234.0), 1000.0);
        assert_eq!(nice_length(0.0), 1.0);
        assert_eq!(age_text(3725.0), "1 h 2 min");
        assert_eq!(civil_from_days(0), (1970, 1, 1));
        assert_eq!(civil_from_days(20_796), (2026, 12, 9));
        let mut pp = PropPanel::default();
        pp.load("{\"noise_env\": 9, \"month\": 40, \"target\": \"KO24\"}");
        assert_eq!(
            (pp.s.noise_env, pp.s.month, pp.s.target.as_str()),
            (3, 12, "KO24")
        );
        assert!(pp.save().unwrap().contains("KO24"));
    }
}
