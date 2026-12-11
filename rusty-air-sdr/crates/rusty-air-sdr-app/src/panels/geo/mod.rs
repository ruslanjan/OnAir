// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The panels of the platform package `geo` (rusty-air-sdr-geo, rusty-air-sdr-prop); see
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
use rusty_air_sdr_core::ModeId;
use rusty_air_sdr_geo::airports::{AirportDb, airband_channels};
use rusty_air_sdr_geo::layers::layer_of;
use rusty_air_sdr_geo::locator::{great_circle, to_dms, to_locator};
use rusty_air_sdr_geo::passes::{self, DopplerFollower, Observer, Satellite};
use rusty_air_sdr_geo::tiles::{TileConfig, TileKey, TileResult, TileService, default_cache_root};
use rusty_air_sdr_geo::track::{TrackStore, unix};
use rusty_air_sdr_geo::view::MapView;
use serde::{Deserialize, Serialize};
use std::cell::RefCell;
use std::collections::{HashMap, HashSet};
use std::rc::Rc;
use std::time::{Instant, SystemTime};

mod airport_panel;
mod locator_panel;
mod map;
mod map_draw;
mod map_layers;
mod pass_sky;
#[cfg(test)]
mod pass_tests;
mod passes_locator;
mod propagation;
#[cfg(test)]
mod tests;

use airport_panel::*;
use locator_panel::*;
use map::*;
use passes_locator::*;
use propagation::*;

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
