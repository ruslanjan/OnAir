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

impl TileKey {
    /// The relative path "z/x/y.png".
    pub fn rel_path(&self) -> String {
        format!("{}/{}/{}.png", self.z, self.x, self.y)
    }

    /// The key of a relative path "z/x/y.png" (a leading "/" and
    /// backslashes are accepted). None when it is not a tile path.
    pub fn parse_path(rel: &str) -> Option<TileKey> {
        let s = rel.replace('\\', "/");
        let s = s.trim_start_matches('/');
        let mut it = s.split('/');
        let z: u8 = it.next()?.parse().ok()?;
        let x: u32 = it.next()?.parse().ok()?;
        let y: u32 = it.next()?.strip_suffix(".png")?.parse().ok()?;
        if it.next().is_some() || z > MAX_ZOOM || x >= (1 << z) || y >= (1 << z) {
            return None;
        }
        Some(TileKey { z, x, y })
    }
}

/// The world position of a point in tile units at zoom `z` (x east, y south).
pub fn world_xy(lat: f64, lon: f64, z: u8) -> (f64, f64) {
    let n = f64::from(1u32 << z.min(MAX_ZOOM));
    let lat = lat.clamp(-MAX_LAT, MAX_LAT);
    let lon = crate::locator::wrap180(lon);
    let s = (lat * PI / 180.0).sin();
    let x = (lon + 180.0) / 360.0 * n;
    let y = (0.5 - ((1.0 + s) / (1.0 - s)).ln() / (4.0 * PI)) * n;
    (x, y)
}

/// The position of a world point in tile units at zoom `z`.
pub fn world_to_latlon(x: f64, y: f64, z: u8) -> (f64, f64) {
    let n = f64::from(1u32 << z.min(MAX_ZOOM));
    let lon = x / n * 360.0 - 180.0;
    let lat = (PI * (1.0 - 2.0 * y / n)).sinh().atan() * 180.0 / PI;
    (lat, lon)
}

/// The tile of a position at a zoom level.
pub fn tile_of(lat: f64, lon: f64, z: u8) -> TileKey {
    let z = z.min(MAX_ZOOM);
    let n = 1u32 << z;
    let (x, y) = world_xy(lat, lon, z);
    let c = |v: f64| (v.floor().max(0.0) as u32).min(n - 1);
    TileKey {
        z,
        x: c(x),
        y: c(y),
    }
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

/// The tiles covering a box (south, west, north, east; west > east crosses
/// the date line) for zoom levels `min_zoom..=max_zoom`.
pub fn plan_area(
    south: f64,
    west: f64,
    north: f64,
    east: f64,
    min_zoom: u8,
    max_zoom: u8,
    limit: usize,
) -> AreaPlan {
    let min_zoom = min_zoom.min(MAX_ZOOM);
    let max_zoom = max_zoom.clamp(min_zoom, MAX_ZOOM);
    let (south, north) = if south > north {
        (north, south)
    } else {
        (south, north)
    };
    let mut ranges = Vec::new();
    let mut total: u64 = 0;
    for z in min_zoom..=max_zoom {
        let (sw, ne) = (tile_of(south, west, z), tile_of(north, east, z));
        let n = 1u32 << z;
        let xs: Vec<(u32, u32)> = if west <= east {
            vec![(sw.x, ne.x)]
        } else {
            vec![(sw.x, n - 1), (0, ne.x)]
        };
        for &(x0, x1) in &xs {
            total += u64::from(x1 - x0 + 1) * u64::from(sw.y - ne.y + 1);
            ranges.push((z, x0, x1, ne.y, sw.y));
        }
        if total > 10_000_000 {
            break;
        }
    }
    let mut p = AreaPlan {
        count: total,
        est_bytes: total * AVG_TILE_BYTES,
        ..AreaPlan::default()
    };
    if total > limit as u64 {
        p.too_many = true;
        return p;
    }
    for (z, x0, x1, y0, y1) in ranges {
        for y in y0..=y1 {
            for x in x0..=x1 {
                p.tiles.push(TileKey { z, x, y });
            }
        }
    }
    p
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

impl TileSource {
    /// The OpenStreetMap standard tiles.
    pub fn osm() -> TileSource {
        TileSource {
            id: "osm".into(),
            name: "OpenStreetMap".into(),
            url: "https://tile.openstreetmap.org/{z}/{x}/{y}.png".into(),
            attribution: "\u{a9} OpenStreetMap contributors".into(),
            max_zoom: 19,
        }
    }

    pub fn url_of(&self, k: TileKey) -> String {
        self.url
            .replace("{z}", &k.z.to_string())
            .replace("{x}", &k.x.to_string())
            .replace("{y}", &k.y.to_string())
    }
}

/// Files and bytes in the cache.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CacheUsage {
    pub files: u64,
    pub bytes: u64,
}

fn walk_png(root: &Path, out: &mut Vec<(PathBuf, u64, std::time::SystemTime)>, depth: u32) {
    let Ok(rd) = std::fs::read_dir(root) else {
        return;
    };
    for e in rd.flatten() {
        let Ok(ft) = e.file_type() else { continue };
        let p = e.path();
        if ft.is_dir() && depth < 4 {
            walk_png(&p, out, depth + 1);
        } else if ft.is_file()
            && p.extension().is_some_and(|x| x == "png")
            && let Ok(m) = e.metadata()
        {
            let t = m.modified().unwrap_or(std::time::UNIX_EPOCH);
            out.push((p, m.len(), t));
        }
    }
}

/// Count the tile files under a folder.
pub fn cache_usage(root: &Path) -> CacheUsage {
    let mut v = Vec::new();
    walk_png(root, &mut v, 0);
    CacheUsage {
        files: v.len() as u64,
        bytes: v.iter().map(|f| f.1).sum(),
    }
}

/// Delete the least recently used tile files until the folder holds at most
/// `cap_bytes` (0: no cap), then the empty folders. The count deleted.
pub fn enforce_cap(root: &Path, cap_bytes: u64) -> u64 {
    if cap_bytes == 0 {
        return 0;
    }
    let mut v = Vec::new();
    walk_png(root, &mut v, 0);
    let mut total: u64 = v.iter().map(|f| f.1).sum();
    if total <= cap_bytes {
        return 0;
    }
    v.sort_by_key(|f| f.2);
    let mut removed = 0;
    for (p, sz, _) in v {
        if total <= cap_bytes {
            break;
        }
        if std::fs::remove_file(&p).is_ok() {
            total -= sz;
            removed += 1;
            // the x and z folders when they became empty (remove_dir refuses a full one)
            if let Some(x) = p.parent()
                && std::fs::remove_dir(x).is_ok()
                && let Some(z) = x.parent()
            {
                let _ = std::fs::remove_dir(z);
            }
        }
    }
    removed
}

/// A decoded tile, RGBA 8 bits.
#[derive(Clone, PartialEq, Eq)]
pub struct TileImage {
    pub key: TileKey,
    pub width: u32,
    pub height: u32,
    pub rgba: Vec<u8>,
}

impl std::fmt::Debug for TileImage {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "TileImage({:?} {}x{})",
            self.key, self.width, self.height
        )
    }
}

/// Decode a PNG into RGBA. None for anything that is not a sane PNG tile.
pub fn decode_png(bytes: &[u8]) -> Option<(u32, u32, Vec<u8>)> {
    let mut d = png::Decoder::new_with_limits(
        std::io::Cursor::new(bytes),
        png::Limits {
            bytes: 16 * 1024 * 1024,
        },
    );
    d.set_transformations(png::Transformations::ALPHA | png::Transformations::STRIP_16);
    let mut r = d.read_info().ok()?;
    let (w, h) = (r.info().width, r.info().height);
    if w == 0 || h == 0 || w > 1024 || h > 1024 {
        return None;
    }
    let mut buf = vec![0; r.output_buffer_size()?];
    let info = r.next_frame(&mut buf).ok()?;
    buf.truncate(info.buffer_size());
    let rgba = match info.color_type {
        png::ColorType::Rgba => buf,
        png::ColorType::GrayscaleAlpha => buf
            .chunks_exact(2)
            .flat_map(|p| [p[0], p[0], p[0], p[1]])
            .collect(),
        png::ColorType::Rgb => buf
            .chunks_exact(3)
            .flat_map(|p| [p[0], p[1], p[2], 255])
            .collect(),
        png::ColorType::Grayscale => buf.iter().flat_map(|&g| [g, g, g, 255]).collect(),
        png::ColorType::Indexed => return None,
    };
    (rgba.len() == (w * h * 4) as usize).then_some((w, h, rgba))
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

impl TileConfig {
    pub fn new(root: PathBuf) -> Self {
        TileConfig {
            root,
            source: TileSource::osm(),
            cap_bytes: DEFAULT_CAP_BYTES,
            user_agent: format!("OnAir/{} (+https://on-air.dev)", env!("CARGO_PKG_VERSION")),
        }
    }

    pub fn dir(&self) -> PathBuf {
        let id: String = self
            .source
            .id
            .chars()
            .filter(|c| c.is_ascii_alphanumeric() || *c == '_')
            .collect();
        self.root
            .join(if id.is_empty() { "tiles".into() } else { id })
    }
}

/// The usual cache folder of the platform for map tiles:
/// `$XDG_CACHE_HOME/onair/tiles` or `~/.cache/onair/tiles` (Linux),
/// `~/Library/Caches/onair/tiles` (macOS), `%LOCALAPPDATA%\onair\tiles`
/// (Windows); the temporary folder when none is known.
pub fn default_cache_root() -> PathBuf {
    let env = |k: &str| {
        std::env::var_os(k)
            .filter(|v| !v.is_empty())
            .map(PathBuf::from)
    };
    let base = if cfg!(windows) {
        env("LOCALAPPDATA")
    } else if cfg!(target_os = "macos") {
        env("HOME").map(|h| h.join("Library").join("Caches"))
    } else {
        env("XDG_CACHE_HOME").or_else(|| env("HOME").map(|h| h.join(".cache")))
    };
    base.unwrap_or_else(std::env::temp_dir)
        .join("onair")
        .join("tiles")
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

impl TileService {
    /// Start the thread. Downloads start off whatever `allow_download` says
    /// later; pass the user's setting.
    pub fn start(config: TileConfig, allow_download: bool) -> TileService {
        let (req_tx, req_rx) = bounded::<TileKey>(QUEUE);
        let (res_tx, res_rx) = bounded::<TileResult>(QUEUE);
        let allow = Arc::new(AtomicBool::new(allow_download));
        let stats = Arc::new(TileStats::default());
        let (c, a, s) = (config.clone(), allow.clone(), stats.clone());
        let thread = std::thread::Builder::new()
            .name("onair-tiles".into())
            .spawn(move || worker(c, a, s, req_rx, res_tx))
            .ok();
        TileService {
            req: Some(req_tx),
            res: res_rx,
            allow,
            stats,
            config,
            thread,
        }
    }

    /// Ask for a tile. False when the queue is full (ask again later).
    pub fn request(&self, k: TileKey) -> bool {
        match self.req.as_ref().map(|r| r.try_send(k)) {
            Some(Ok(())) => true,
            Some(Err(TrySendError::Full(_))) | Some(Err(TrySendError::Disconnected(_))) | None => {
                self.stats.dropped.fetch_add(1, Ordering::Relaxed);
                false
            }
        }
    }

    /// The answers that are ready (never waits).
    pub fn poll(&self) -> Vec<TileResult> {
        self.res.try_iter().collect()
    }

    pub fn set_download(&self, on: bool) {
        self.allow.store(on, Ordering::Relaxed);
    }

    pub fn download_allowed(&self) -> bool {
        self.allow.load(Ordering::Relaxed)
    }

    /// Requests waiting.
    pub fn pending(&self) -> usize {
        self.req.as_ref().map_or(0, |r| r.len())
    }
}

impl Drop for TileService {
    fn drop(&mut self) {
        self.req = None;
        // the worker may be inside a download (bounded by its timeouts): do not wait for it
        drop(self.thread.take());
    }
}

/// HTTP(S) GET of one tile with rustls (ring), bounded in size and time.
// ring's provider is marked deprecated only for the post-quantum key
// exchange; it is the provider without C build tools (as in modes/tvcore).
#[allow(deprecated)]
pub fn http_get(url: &str, user_agent: &str, timeout: Duration) -> Result<Vec<u8>, String> {
    use ureq::tls::{TlsConfig, TlsProvider};
    let tls = TlsConfig::builder()
        .provider(TlsProvider::Rustls)
        .unversioned_rustls_crypto_provider(Arc::new(rustls::crypto::ring::default_provider()))
        .build();
    let agent: ureq::Agent = ureq::Agent::config_builder()
        .tls_config(tls)
        .timeout_global(Some(timeout))
        .max_redirects(3)
        .user_agent(user_agent)
        .http_status_as_error(false)
        .build()
        .new_agent();
    let resp = agent.get(url).call().map_err(|e| e.to_string())?;
    let st = resp.status().as_u16();
    if st != 200 {
        return Err(format!("HTTP {st}"));
    }
    let mut body = Vec::new();
    resp.into_body()
        .into_reader()
        .take(MAX_TILE_BYTES + 1)
        .read_to_end(&mut body)
        .map_err(|e| e.to_string())?;
    if body.len() as u64 > MAX_TILE_BYTES {
        return Err("tile too large".into());
    }
    Ok(body)
}

fn write_atomic(path: &Path, data: &[u8]) -> std::io::Result<()> {
    if let Some(d) = path.parent() {
        std::fs::create_dir_all(d)?;
    }
    let tmp = path.with_extension("part");
    {
        let mut f = std::fs::File::create(&tmp)?;
        f.write_all(data)?;
    }
    std::fs::rename(&tmp, path)
}

fn worker(
    c: TileConfig,
    allow: Arc<AtomicBool>,
    stats: Arc<TileStats>,
    rx: Receiver<TileKey>,
    tx: Sender<TileResult>,
) {
    let dir = c.dir();
    let mut since_cap = 0u32;
    if c.cap_bytes > 0 {
        let n = enforce_cap(&dir, c.cap_bytes);
        stats.evicted.fetch_add(n, Ordering::Relaxed);
    }
    while let Ok(k) = rx.recv() {
        let path = dir.join(k.rel_path());
        let r = if let Ok(bytes) = std::fs::read(&path) {
            // mark as used just now, for the cap
            if let Ok(f) = std::fs::File::options().write(true).open(&path) {
                let _ = f.set_modified(std::time::SystemTime::now());
            }
            match decode_png(&bytes) {
                Some((width, height, rgba)) => {
                    stats.from_cache.fetch_add(1, Ordering::Relaxed);
                    TileResult::Ready(TileImage {
                        key: k,
                        width,
                        height,
                        rgba,
                    })
                }
                None => {
                    let _ = std::fs::remove_file(&path);
                    stats.failed.fetch_add(1, Ordering::Relaxed);
                    TileResult::Failed(k, "bad file in the cache".into())
                }
            }
        } else if !allow.load(Ordering::Relaxed) || k.z > c.source.max_zoom {
            TileResult::Missing(k)
        } else {
            match http_get(&c.source.url_of(k), &c.user_agent, Duration::from_secs(15)) {
                Ok(body) => match decode_png(&body) {
                    Some((width, height, rgba)) => {
                        let _ = write_atomic(&path, &body);
                        stats.downloaded.fetch_add(1, Ordering::Relaxed);
                        since_cap += 1;
                        if since_cap >= 200 && c.cap_bytes > 0 {
                            since_cap = 0;
                            let n = enforce_cap(&dir, c.cap_bytes);
                            stats.evicted.fetch_add(n, Ordering::Relaxed);
                        }
                        TileResult::Ready(TileImage {
                            key: k,
                            width,
                            height,
                            rgba,
                        })
                    }
                    None => {
                        stats.failed.fetch_add(1, Ordering::Relaxed);
                        TileResult::Failed(k, "not a PNG tile".into())
                    }
                },
                Err(e) => {
                    stats.failed.fetch_add(1, Ordering::Relaxed);
                    TileResult::Failed(k, e)
                }
            }
        };
        if tx.send(r).is_err() {
            return;
        }
    }
}

/// A PNG of one colour (tests and the placeholder tile).
pub fn encode_png(w: u32, h: u32, rgba: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    {
        let mut e = png::Encoder::new(&mut out, w, h);
        e.set_color(png::ColorType::Rgba);
        e.set_depth(png::BitDepth::Eight);
        if let Ok(mut wr) = e.write_header() {
            let _ = wr.write_image_data(rgba);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;

    fn tmp(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("onair-geo-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    #[test]
    fn tile_maths() {
        assert_eq!(tile_of(0.0, 0.0, 0), TileKey { z: 0, x: 0, y: 0 });
        assert_eq!(
            tile_of(54.687, 25.28, 10),
            TileKey {
                z: 10,
                x: 583,
                y: 325
            }
        );
        // 180 E is 180 W
        assert_eq!(tile_of(90.0, 180.0, 3), TileKey { z: 3, x: 0, y: 0 });
        assert_eq!(tile_of(90.0, 179.9, 3), TileKey { z: 3, x: 7, y: 0 });
        assert_eq!(tile_of(-90.0, -180.0, 3), TileKey { z: 3, x: 0, y: 7 });
        let (x, y) = world_xy(54.687, 25.28, 12);
        let (la, lo) = world_to_latlon(x, y, 12);
        assert!((la - 54.687).abs() < 1e-9 && (lo - 25.28).abs() < 1e-9);
        let k = TileKey {
            z: 12,
            x: 2334,
            y: 1290,
        };
        assert_eq!(k.rel_path(), "12/2334/1290.png");
        assert_eq!(TileKey::parse_path("/12/2334/1290.png"), Some(k));
        assert_eq!(TileKey::parse_path("12\\2334\\1290.png"), Some(k));
        for bad in [
            "1/2/0.png",
            "12/2334/1290.jpg",
            "x/1/1.png",
            "20/0/0.png",
            "1/0/0/0.png",
        ] {
            assert_eq!(TileKey::parse_path(bad), None, "{bad}");
        }
    }

    #[test]
    fn area_plans() {
        let p = plan_area(54.6, 25.2, 54.8, 25.4, 0, 12, MAX_DOWNLOAD_TILES);
        assert!(!p.too_many && p.tiles.len() as u64 == p.count && p.count > 13);
        assert_eq!(p.est_bytes, p.count * AVG_TILE_BYTES);
        let w = plan_area(-80.0, -180.0, 80.0, 180.0, 0, 19, MAX_DOWNLOAD_TILES);
        assert!(w.too_many && w.tiles.is_empty());
        // across the date line: both sides
        let d = plan_area(-10.0, 170.0, 10.0, -170.0, 4, 4, 1000);
        assert!(d.tiles.iter().any(|t| t.x == 0) && d.tiles.iter().any(|t| t.x == 15));
    }

    #[test]
    fn png_round_trip_and_cap() {
        let px: Vec<u8> = (0..256 * 256).flat_map(|i| [i as u8, 2, 3, 255]).collect();
        let png = encode_png(256, 256, &px);
        let (w, h, back) = decode_png(&png).unwrap();
        assert_eq!((w, h), (256, 256));
        assert_eq!(back, px);
        assert!(decode_png(b"not a png").is_none());
        assert!(decode_png(&[]).is_none());
        let d = tmp("cap");
        for i in 0..10u32 {
            let p = d.join(TileKey { z: 5, x: i, y: 1 }.rel_path());
            write_atomic(&p, &vec![0u8; 1000]).unwrap();
            let f = std::fs::File::options().write(true).open(&p).unwrap();
            f.set_modified(std::time::UNIX_EPOCH + Duration::from_secs(1_000_000 + u64::from(i)))
                .unwrap();
        }
        assert_eq!(
            cache_usage(&d),
            CacheUsage {
                files: 10,
                bytes: 10_000
            }
        );
        assert_eq!(enforce_cap(&d, 4500), 6);
        assert_eq!(cache_usage(&d).files, 4);
        // the oldest went first
        assert!(!d.join("5/0/1.png").exists() && d.join("5/9/1.png").exists());
        let _ = std::fs::remove_dir_all(&d);
    }

    fn wait(s: &TileService, n: usize) -> Vec<TileResult> {
        let mut v = Vec::new();
        for _ in 0..500 {
            v.extend(s.poll());
            if v.len() >= n {
                break;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        v
    }

    #[test]
    fn service_reads_the_cache_and_downloads_only_when_allowed() {
        // a loopback tile server that counts its requests
        let l = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = l.local_addr().unwrap().port();
        let hits = Arc::new(AtomicU64::new(0));
        let h2 = hits.clone();
        let body = encode_png(4, 4, &[10u8; 64]);
        std::thread::spawn(move || {
            for s in l.incoming().flatten() {
                let mut s = s;
                let mut buf = [0u8; 2048];
                let n = s.read(&mut buf).unwrap_or(0);
                let req = String::from_utf8_lossy(&buf[..n]).to_string();
                h2.fetch_add(1, Ordering::Relaxed);
                assert!(req.contains("OnAir/"), "User-Agent: {req}");
                let (code, b): (&str, &[u8]) = if req.starts_with("GET /3/") {
                    ("200 OK", &body)
                } else {
                    ("404 Not Found", b"no")
                };
                let _ = write!(
                    s,
                    "HTTP/1.1 {code}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                    b.len()
                );
                let _ = s.write_all(b);
            }
        });
        let d = tmp("svc");
        let mut c = TileConfig::new(d.clone());
        c.source.url = format!("http://127.0.0.1:{port}/{{z}}/{{x}}/{{y}}.png");
        c.source.id = "test".into();
        // a tile already in the cache
        write_atomic(&c.dir().join("2/1/1.png"), &encode_png(2, 2, &[7u8; 16])).unwrap();
        let s = TileService::start(c.clone(), false);
        assert!(s.request(TileKey { z: 2, x: 1, y: 1 }));
        assert!(s.request(TileKey { z: 3, x: 1, y: 1 }));
        let r = wait(&s, 2);
        assert!(matches!(&r[0], TileResult::Ready(t) if t.width == 2));
        assert_eq!(r[1], TileResult::Missing(TileKey { z: 3, x: 1, y: 1 }));
        assert_eq!(
            hits.load(Ordering::Relaxed),
            0,
            "no network while downloads are off"
        );
        s.set_download(true);
        assert!(s.request(TileKey { z: 3, x: 1, y: 1 }));
        assert!(s.request(TileKey { z: 4, x: 1, y: 1 }));
        let r = wait(&s, 2);
        assert!(matches!(&r[0], TileResult::Ready(t) if t.width == 4));
        assert!(matches!(&r[1], TileResult::Failed(_, e) if e.contains("404")));
        assert!(c.dir().join("3/1/1.png").exists());
        assert_eq!(s.stats.downloaded.load(Ordering::Relaxed), 1);
        // now from the cache: no new request to the server
        let before = hits.load(Ordering::Relaxed);
        assert!(s.request(TileKey { z: 3, x: 1, y: 1 }));
        assert!(matches!(&wait(&s, 1)[0], TileResult::Ready(_)));
        assert_eq!(hits.load(Ordering::Relaxed), before);
        drop(s);
        let _ = std::fs::remove_dir_all(&d);
    }
}
