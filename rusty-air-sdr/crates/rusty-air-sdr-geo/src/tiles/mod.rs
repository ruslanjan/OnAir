// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Map tiles: web-mercator tile maths, the disk cache (`root/<source>/z/x/y.png`,
//! a size cap with least-recently-used eviction), the plan of an area
//! download, and a tile service thread that reads the cache and, only when
//! the user allows it, downloads missing tiles. Port of
//! `core/src/geo/tilecache.cpp`.
//!
//! The OpenStreetMap tile usage policy applies to the default source: tiles
//! are cached, the app sends its own User-Agent, one download runs at a
//! time, and an area download is limited to [`MAX_DOWNLOAD_TILES`]. The map
//! must show the credit [`TileSource::attribution`].

use crossbeam_channel::{Receiver, Sender, TrySendError, bounded};
use std::f64::consts::PI;
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::thread::JoinHandle;
use std::time::Duration;

mod service;

#[cfg(test)]
use service::write_atomic;
pub use service::{
    cache_usage, decode_png, default_cache_root, encode_png, enforce_cap, http_get, http_get_limited,
    plan_area,
    tile_of, world_to_latlon, world_xy,
};

/// Hard limit of one "download this area" (the OSM policy forbids bulk downloads).
pub const MAX_DOWNLOAD_TILES: usize = 4000;
/// Default size cap of the cache, bytes.
pub const DEFAULT_CAP_BYTES: u64 = 500 * 1024 * 1024;
/// For the size estimate of an area download.
pub const AVG_TILE_BYTES: u64 = 20 * 1024;
/// Deepest zoom level.
pub const MAX_ZOOM: u8 = 19;
/// Largest tile file accepted from a server, bytes.
pub const MAX_TILE_BYTES: u64 = 2 * 1024 * 1024;
/// The latitude limit of web mercator, degrees.
pub const MAX_LAT: f64 = 85.051_128_779_806_59;

/// One tile.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct TileKey {
    pub z: u8,
    pub x: u32,
    pub y: u32,
}

/// The tiles of an area download.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct AreaPlan {
    /// Empty when `too_many`.
    pub tiles: Vec<TileKey>,
    /// Tiles over all the zoom levels (counted also when too many).
    pub count: u64,
    pub est_bytes: u64,
    /// More than the limit: nothing is planned, the user must zoom in.
    pub too_many: bool,
}

/// A tile server.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TileSource {
    /// Folder name in the cache, `[a-z0-9_]`.
    pub id: String,
    pub name: String,
    /// With `{z}`, `{x}` and `{y}`.
    pub url: String,
    /// The credit the map must show.
    pub attribution: String,
    pub max_zoom: u8,
}

/// Files and bytes in the cache.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CacheUsage {
    pub files: u64,
    pub bytes: u64,
}

/// A decoded tile, RGBA 8 bits.
#[derive(Clone, PartialEq, Eq)]
pub struct TileImage {
    pub key: TileKey,
    pub width: u32,
    pub height: u32,
    pub rgba: Vec<u8>,
}

/// What the service answers for one request.
#[derive(Debug, Clone, PartialEq)]
pub enum TileResult {
    Ready(TileImage),
    /// Not in the cache and downloads are off.
    Missing(TileKey),
    Failed(TileKey, String),
}

/// Counters of the service (shared; read from any thread).
#[derive(Debug, Default)]
pub struct TileStats {
    pub from_cache: AtomicU64,
    pub downloaded: AtomicU64,
    pub failed: AtomicU64,
    /// Requests refused because the queue was full.
    pub dropped: AtomicU64,
    pub evicted: AtomicU64,
}

/// The settings of a tile service.
#[derive(Debug, Clone)]
pub struct TileConfig {
    /// The cache root; the source's tiles go under `root/<source id>/`.
    pub root: PathBuf,
    pub source: TileSource,
    pub cap_bytes: u64,
    /// The User-Agent of downloads.
    pub user_agent: String,
}

/// Most requests waiting.
pub const QUEUE: usize = 256;

/// A thread that reads tiles from the cache and, when allowed, downloads the
/// missing ones (one at a time). Dropping the service ends the thread.
pub struct TileService {
    req: Option<Sender<TileKey>>,
    res: Receiver<TileResult>,
    allow: Arc<AtomicBool>,
    pub stats: Arc<TileStats>,
    pub config: TileConfig,
    thread: Option<JoinHandle<()>>,
}

#[cfg(test)]
mod tests;
