// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The map view: centre and zoom, the web-mercator mapping between
//! positions and screen offsets, panning, zooming about a point, and the
//! tiles that cover the view. Pure maths, no drawing (the app draws).

use crate::tiles::{MAX_LAT, MAX_ZOOM, TileKey, world_to_latlon, world_xy};

/// Tile size, pixels.
pub const TILE_PX: f64 = 256.0;
/// Most tiles one view asks for.
pub const MAX_VIEW_TILES: usize = 400;

/// What the map shows.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MapView {
    pub lat: f64,
    pub lon: f64,
    /// Fractional zoom 1..=19 (tiles are drawn at its whole part, scaled).
    pub zoom: f64,
}

impl Default for MapView {
    fn default() -> Self {
        MapView {
            lat: 30.0,
            lon: 0.0,
            zoom: 2.0,
        }
    }
}

/// One tile to draw: its key and its top-left corner and size on the screen
/// (pixels from the view centre).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ViewTile {
    pub key: TileKey,
    pub x: f64,
    pub y: f64,
    pub size: f64,
}

impl MapView {
    /// The tile zoom level drawn.
    pub fn tile_zoom(&self) -> u8 {
        (self.zoom.floor().clamp(0.0, f64::from(MAX_ZOOM))) as u8
    }

    fn scale(&self) -> f64 {
        TILE_PX * 2f64.powf(self.zoom - f64::from(self.tile_zoom()))
    }

    /// Pixels from the view centre of a position (x right, y down). The
    /// longitude is taken the short way round, so a track near the date
    /// line stays on screen.
    pub fn to_screen(&self, lat: f64, lon: f64) -> (f64, f64) {
        let z = self.tile_zoom();
        let n = f64::from(1u32 << z);
        let (cx, cy) = world_xy(self.lat, self.lon, z);
        let (mut x, y) = world_xy(lat, lon, z);
        if x - cx > n / 2.0 {
            x -= n;
        } else if cx - x > n / 2.0 {
            x += n;
        }
        let s = self.scale();
        ((x - cx) * s, (y - cy) * s)
    }

    /// The position at pixels from the view centre.
    pub fn from_screen(&self, dx: f64, dy: f64) -> (f64, f64) {
        let z = self.tile_zoom();
        let (cx, cy) = world_xy(self.lat, self.lon, z);
        let s = self.scale();
        let (lat, lon) = world_to_latlon(cx + dx / s, cy + dy / s, z);
        (lat.clamp(-MAX_LAT, MAX_LAT), crate::locator::wrap180(lon))
    }

    /// Move the map by a drag of (dx, dy) pixels.
    pub fn pan(&mut self, dx: f64, dy: f64) {
        if !(dx.is_finite() && dy.is_finite()) {
            return;
        }
        let (lat, lon) = self.from_screen(-dx, -dy);
        self.lat = lat;
        self.lon = lon;
    }

    /// Zoom by `factor` (2: one level in) keeping the position under the
    /// point (px, py) (pixels from the centre) where it is.
    pub fn zoom_at(&mut self, factor: f64, px: f64, py: f64) {
        if !(factor.is_finite() && factor > 0.0 && px.is_finite() && py.is_finite()) {
            return;
        }
        let (lat, lon) = self.from_screen(px, py);
        self.zoom = (self.zoom + factor.log2()).clamp(1.0, f64::from(MAX_ZOOM));
        // put (lat, lon) back under the point
        let (nx, ny) = self.to_screen(lat, lon);
        self.pan(px - nx, py - ny);
    }

    /// The tiles covering a view of `w` x `h` pixels (x wraps round the
    /// world; at most [`MAX_VIEW_TILES`]).
    pub fn tiles(&self, w: f64, h: f64) -> Vec<ViewTile> {
        let z = self.tile_zoom();
        let n = 1i64 << z;
        let s = self.scale();
        let (cx, cy) = world_xy(self.lat, self.lon, z);
        let x0 = (cx - w / 2.0 / s).floor() as i64;
        let x1 = (cx + w / 2.0 / s).floor() as i64;
        let y0 = ((cy - h / 2.0 / s).floor() as i64).max(0);
        let y1 = ((cy + h / 2.0 / s).floor() as i64).min(n - 1);
        let mut v = Vec::new();
        for ty in y0..=y1 {
            for tx in x0..=x1 {
                if v.len() >= MAX_VIEW_TILES {
                    return v;
                }
                v.push(ViewTile {
                    key: TileKey {
                        z,
                        x: tx.rem_euclid(n) as u32,
                        y: ty as u32,
                    },
                    x: (tx as f64 - cx) * s,
                    y: (ty as f64 - cy) * s,
                    size: s,
                });
            }
        }
        v
    }

    /// Metres per pixel at the view centre.
    pub fn metres_per_px(&self) -> f64 {
        let n = 2f64.powf(self.zoom);
        40_075_016.686 * self.lat.to_radians().cos() / (TILE_PX * n)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip_pan_and_zoom() {
        let mut v = MapView {
            lat: 54.687,
            lon: 25.28,
            zoom: 10.4,
        };
        assert_eq!(v.to_screen(54.687, 25.28), (0.0, 0.0));
        let (x, y) = v.to_screen(54.7, 25.3);
        assert!(x > 0.0 && y < 0.0);
        let (la, lo) = v.from_screen(x, y);
        assert!((la - 54.7).abs() < 1e-9 && (lo - 25.3).abs() < 1e-9);
        // a drag moves what was under the mouse with it
        v.pan(100.0, -50.0);
        let (x2, y2) = v.to_screen(54.7, 25.3);
        assert!((x2 - (x + 100.0)).abs() < 1e-6 && (y2 - (y - 50.0)).abs() < 1e-6);
        // zooming about a point keeps that point
        let (pla, plo) = v.from_screen(-200.0, 120.0);
        v.zoom_at(2.0, -200.0, 120.0);
        assert!((v.zoom - 11.4).abs() < 1e-9);
        let (sx, sy) = v.to_screen(pla, plo);
        assert!((sx + 200.0).abs() < 1e-6 && (sy - 120.0).abs() < 1e-6);
        v.zoom_at(1e-9, 0.0, 0.0);
        assert_eq!(v.zoom, 1.0);
        v.zoom_at(f64::NAN, 0.0, 0.0);
        assert_eq!(v.zoom, 1.0);
        let m = MapView {
            lat: 0.0,
            lon: 0.0,
            zoom: 0.0,
        };
        assert!((m.metres_per_px() - 156_543.03).abs() < 0.1);
    }

    #[test]
    fn tiles_cover_the_view_and_wrap() {
        let v = MapView {
            lat: 0.0,
            lon: 179.0,
            zoom: 3.0,
        };
        let t = v.tiles(800.0, 600.0);
        assert!(t.iter().any(|t| t.key.x == 7) && t.iter().any(|t| t.key.x == 0));
        // the tiles cover every corner of the view
        for (px, py) in [(-400.0, -300.0), (399.0, 299.0), (0.0, 0.0)] {
            assert!(
                t.iter()
                    .any(|t| px >= t.x && px < t.x + t.size && py >= t.y && py < t.y + t.size)
            );
        }
        // the date line is the short way round
        assert!(v.to_screen(0.0, -179.0).0 > 0.0);
        let big = MapView {
            lat: 0.0,
            lon: 0.0,
            zoom: 19.0,
        };
        assert!(big.tiles(1e6, 1e6).len() <= MAX_VIEW_TILES);
    }
}
