// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The drawing of the map: tiles, graticule, tracks, stations and passes.

use super::*;

impl MapPanel {
    pub(super) fn draw_map(&mut self, ui: &mut Ui, cx: &PanelCtx<'_>) {
        let size = ui.available_size().max(Vec2::new(480.0, 320.0));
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
                let fp = rusty_air_sdr_geo::locator::circle_points(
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
                if !self.s.shows(mode) {
                    continue;
                }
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
            for t in sh.tracks.tracks().filter(|t| self.s.shows(&t.mode)) {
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

    pub(super) fn draw_graticule(&self, painter: &egui::Painter, rect: Rect) {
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
}
