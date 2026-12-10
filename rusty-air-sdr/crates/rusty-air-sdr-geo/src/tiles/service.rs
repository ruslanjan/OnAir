// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

impl TileConfig {
    pub fn new(root: PathBuf) -> Self {
        TileConfig {
            root,
            source: TileSource::osm(),
            cap_bytes: DEFAULT_CAP_BYTES,
            user_agent: format!(
                "{}/{} (+{})",
                rusty_air_sdr_core::FORK_NAME,
                env!("CARGO_PKG_VERSION"),
                rusty_air_sdr_core::FORK_URL
            ),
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
/// `$XDG_CACHE_HOME/rustyairsdr/tiles` or `~/.cache/rustyairsdr/tiles` (Linux),
/// `~/Library/Caches/rustyairsdr/tiles` (macOS), `%LOCALAPPDATA%\rustyairsdr\tiles`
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
        .join("rustyairsdr")
        .join("tiles")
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
            .name("rusty-air-sdr-tiles".into())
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
    http_get_limited(url, user_agent, timeout, MAX_TILE_BYTES)
}

/// HTTP(S) GET with rustls (ring) of a body of at most `max_bytes`, bounded in time.
#[allow(deprecated)]
pub fn http_get_limited(url: &str, user_agent: &str, timeout: Duration, max_bytes: u64) -> Result<Vec<u8>, String> {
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
        .take(max_bytes.saturating_add(1))
        .read_to_end(&mut body)
        .map_err(|e| e.to_string())?;
    if body.len() as u64 > max_bytes {
        return Err("the answer is too large".into());
    }
    Ok(body)
}

pub(super) fn write_atomic(path: &Path, data: &[u8]) -> std::io::Result<()> {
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
