// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The stream reader of Internet TV (port of `core/src/tv/iptv_stream.cpp`): a background thread opens the address
//! (MPEG-TS over HTTP(S), HLS, UDP / RTP unicast or multicast, a local file, or `demo:` for the built-in test
//! multiplex) and sends whole transport packets through a bounded channel, each chunk with the stream time it covers.
//! The receiver plays the chunks at that pace against its sample clock, so no second pacing thread is needed.
//! A failed connection is retried with a growing pause; DRM, DASH, fragmented MP4 and RTSP are refused at once.
use super::http::{HttpClient, HttpOptions};
use super::parse::{
    HlsSegment, HlsVariant, Playlist, aes128_cbc_decrypt, parse_hls, parse_m3u, parse_url,
    parse_xmltv, pick_variant, redact_url,
};
use crate::ts::{TS_PACKET, TsAligner, pcr_seconds, pid_of, rtp_payload};
use crate::tsgen::{TsGen, TsGenConfig};
use std::io::Read;
use std::net::{Ipv4Addr, SocketAddr, ToSocketAddrs, UdpSocket};
use std::sync::atomic::{AtomicBool, AtomicI64, Ordering};
use std::sync::mpsc::{Receiver, SyncSender, TrySendError, sync_channel};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

/// Packets in a chunk at most.
pub const CHUNK_PACKETS: usize = 348;
/// Chunks waiting in the channel at most (with [`CHUNK_PACKETS`]: about 16 MB).
pub const CHANNEL_CHUNKS: usize = 256;
/// Largest playlist, key or guide read.
const MAX_TEXT: usize = 16 << 20;
/// Largest HLS segment.
const MAX_SEGMENT: usize = 64 << 20;

/// Whole transport packets and the stream time they cover.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Chunk {
    /// A multiple of 188 bytes.
    pub data: Vec<u8>,
    /// Seconds of stream (0: a live source that arrives in real time; play at once).
    pub dur: f64,
    /// Data was lost before this chunk.
    pub discontinuity: bool,
}

/// What the reader sends.
#[derive(Clone, Debug)]
pub enum StreamMsg {
    Data(Chunk),
    /// The address was a channel list, not a stream.
    Playlist(Playlist),
}

/// The reader's state.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum StreamState {
    #[default]
    Connecting,
    Buffering,
    Playing,
    Reconnecting,
    /// A channel list was read.
    Playlist,
    Ended,
    Error,
    Stopped,
}

impl StreamState {
    pub fn name(self) -> &'static str {
        match self {
            StreamState::Connecting => "connecting",
            StreamState::Buffering => "buffering",
            StreamState::Playing => "playing",
            StreamState::Reconnecting => "reconnecting",
            StreamState::Playlist => "channel list",
            StreamState::Ended => "ended",
            StreamState::Error => "error",
            StreamState::Stopped => "stopped",
        }
    }
}

/// What the reader knows about the stream.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct StreamInfo {
    pub state: StreamState,
    pub message: String,
    /// "HLS", "MPEG-TS over HTTP", "UDP multicast", ...
    pub kind: String,
    /// HLS: the variant playing (index into the variants sorted by bandwidth) and their count.
    pub variant: Option<usize>,
    pub variants: Vec<HlsVariant>,
    /// Smoothed download speed of HLS segments, bit/s.
    pub measured_bps: f64,
    pub reconnects: u32,
    pub audio_tracks: Vec<String>,
    pub subtitle_tracks: Vec<String>,
    pub drm: bool,
    pub bytes: u64,
}

/// Reader settings.
#[derive(Clone, Debug)]
pub struct StreamOptions {
    pub http: HttpOptions,
    /// Live HLS: start three segments before the end, not at the oldest one listed.
    pub live_edge_start: bool,
    /// Attempts after a failure (`None`: no end).
    pub max_retries: Option<u32>,
    pub retry_base: Duration,
    pub retry_max: Duration,
    /// Seconds without UDP data before the reader gives up (and retries).
    pub udp_timeout: Duration,
    /// The network interface address for multicast (`None`: the system's choice).
    pub multicast_iface: Option<Ipv4Addr>,
}

impl Default for StreamOptions {
    fn default() -> Self {
        StreamOptions {
            http: HttpOptions::default(),
            live_edge_start: true,
            max_retries: Some(30),
            retry_base: Duration::from_secs(1),
            retry_max: Duration::from_secs(30),
            udp_timeout: Duration::from_secs(10),
            multicast_iface: None,
        }
    }
}

/// A running reader. Dropping it stops the thread (which ends at its next read or wait; nothing blocks the caller).
pub struct Stream {
    rx: Receiver<StreamMsg>,
    info: Arc<Mutex<StreamInfo>>,
    stop: Arc<AtomicBool>,
    forced: Arc<AtomicI64>,
}

fn lock(m: &Mutex<StreamInfo>) -> MutexGuard<'_, StreamInfo> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

impl Stream {
    /// Start reading `url`.
    pub fn start(url: &str, opt: StreamOptions) -> Stream {
        let (tx, rx) = sync_channel(CHANNEL_CHUNKS);
        let info = Arc::new(Mutex::new(StreamInfo::default()));
        let stop = Arc::new(AtomicBool::new(false));
        let forced = Arc::new(AtomicI64::new(-1));
        let ctx = Ctx {
            url: url.trim().to_owned(),
            client: HttpClient::new(opt.http.timeout),
            opt,
            tx,
            info: info.clone(),
            stop: stop.clone(),
            forced: forced.clone(),
        };
        let spawned = std::thread::Builder::new()
            .name("iptv-stream".into())
            .spawn(move || ctx.run());
        if let Err(e) = spawned {
            let mut i = lock(&info);
            i.state = StreamState::Error;
            i.message = format!("could not start the reader: {e}");
        }
        Stream {
            rx,
            info,
            stop,
            forced,
        }
    }

    /// The next message, without waiting.
    pub fn try_recv(&self) -> Option<StreamMsg> {
        self.rx.try_recv().ok()
    }

    pub fn info(&self) -> StreamInfo {
        lock(&self.info).clone()
    }

    /// HLS: play this variant (an index into [`StreamInfo::variants`]) or choose by speed (`None`).
    pub fn set_variant(&self, v: Option<usize>) {
        self.forced.store(
            v.map_or(-1, |v| v.min(i64::MAX as usize) as i64),
            Ordering::Relaxed,
        );
    }

    pub fn stop(&self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

impl Drop for Stream {
    fn drop(&mut self) {
        self.stop();
    }
}

/// Load an XMLTV guide in the background; the answer comes through the returned channel.
pub fn fetch_guide(
    url: &str,
    http: HttpOptions,
    max_programmes: usize,
) -> Receiver<Result<super::parse::Guide, String>> {
    let (tx, rx) = sync_channel(1);
    let url = url.to_owned();
    let _ = std::thread::Builder::new()
        .name("iptv-guide".into())
        .spawn(move || {
            let r = if let Some(path) = local_path(&url) {
                std::fs::File::open(&path)
                    .map_err(|e| e.to_string())
                    .and_then(|f| {
                        let mut v = Vec::new();
                        f.take(MAX_TEXT as u64 * 4)
                            .read_to_end(&mut v)
                            .map_err(|e| e.to_string())?;
                        Ok(v)
                    })
            } else {
                HttpClient::new(http.timeout)
                    .get_all(&url, &http, MAX_TEXT * 4)
                    .map(|(v, _)| v)
            };
            let r = r.map(|v| parse_xmltv(&String::from_utf8_lossy(&v), max_programmes));
            let _ = tx.send(r);
        });
    rx
}

/// A local file named by `file://` or a plain path.
pub fn local_path(url: &str) -> Option<std::path::PathBuf> {
    if let Some(p) = url.strip_prefix("file://") {
        return Some(p.into());
    }
    if parse_url(url).is_none() && !url.is_empty() && !url.starts_with("demo:") {
        return Some(url.into());
    }
    None
}

/// Why an attempt ended.
enum End {
    Stopped,
    Ended(String),
    Playlist,
}

struct Fail {
    msg: String,
    fatal: bool,
}

fn retry(msg: impl Into<String>) -> Fail {
    Fail {
        msg: msg.into(),
        fatal: false,
    }
}

fn fatal(msg: impl Into<String>) -> Fail {
    Fail {
        msg: msg.into(),
        fatal: true,
    }
}

type Attempt = Result<End, Fail>;

/// Chunk durations from the PCR (for sources that are read faster than real time: files).
struct PcrPacer {
    pid: Option<u16>,
    last: Option<f64>,
    /// Bit rate measured between PCRs.
    rate: f64,
    bytes_since: usize,
    /// Time already given to chunks since the last PCR.
    owed: f64,
}

const PCR_WRAP: f64 = (1u64 << 33) as f64 / 90_000.0;

impl PcrPacer {
    fn new() -> Self {
        PcrPacer {
            pid: None,
            last: None,
            rate: 4e6,
            bytes_since: 0,
            owed: 0.0,
        }
    }

    fn dur(&mut self, data: &[u8]) -> f64 {
        let mut d = 0.0;
        let mut saw = false;
        for p in data.chunks_exact(TS_PACKET) {
            self.bytes_since += TS_PACKET;
            let Some(pcr) = pcr_seconds(p) else { continue };
            let pid = pid_of(p);
            if *self.pid.get_or_insert(pid) != pid {
                continue;
            }
            if let Some(l) = self.last {
                let mut delta = pcr - l;
                if delta < 0.0 {
                    delta += PCR_WRAP;
                }
                if delta > 0.0 && delta <= 2.0 {
                    d += delta;
                    let r = self.bytes_since as f64 * 8.0 / delta;
                    self.rate = (0.8 * self.rate + 0.2 * r).clamp(1e4, 1e9);
                } else {
                    d += self.bytes_since as f64 * 8.0 / self.rate;
                }
                saw = true;
            }
            self.last = Some(pcr);
            self.bytes_since = 0;
        }
        if !saw {
            let e = data.len() as f64 * 8.0 / self.rate;
            self.owed += e;
            return e;
        }
        let r = (d - self.owed).max(0.0);
        self.owed = 0.0;
        r
    }
}

struct Ctx {
    url: String,
    opt: StreamOptions,
    client: HttpClient,
    tx: SyncSender<StreamMsg>,
    info: Arc<Mutex<StreamInfo>>,
    stop: Arc<AtomicBool>,
    forced: Arc<AtomicI64>,
}

fn classify(e: String) -> Fail {
    if e.contains("not a valid address") || e.contains("cannot open") {
        fatal(e)
    } else {
        retry(e)
    }
}

/// Read until the buffer is full or the end.
fn read_some(r: &mut impl Read, buf: &mut [u8]) -> std::io::Result<usize> {
    let mut n = 0;
    while n < buf.len() {
        match r.read(&mut buf[n..]) {
            Ok(0) => break,
            Ok(k) => n += k,
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => {}
            Err(e) if n > 0 => {
                let _ = e;
                break;
            }
            Err(e) => return Err(e),
        }
    }
    Ok(n)
}

fn skip_bom_space(h: &[u8]) -> &[u8] {
    let h = h.strip_prefix(b"\xEF\xBB\xBF").unwrap_or(h);
    let k = h
        .iter()
        .position(|b| !b.is_ascii_whitespace())
        .unwrap_or(h.len());
    &h[k..]
}

fn starts_m3u(h: &[u8]) -> bool {
    let h = skip_bom_space(h);
    h.starts_with(b"#EXTM3U") || h.starts_with(b"#EXTINF")
}

/// Refuse what is not a transport stream, with the reason.
fn sniff(head: &[u8], content_type: &str) -> Result<(), Fail> {
    let b = skip_bom_space(head);
    if b.starts_with(b"<?xm") || b.starts_with(b"<MPD") || content_type.contains("dash+xml") {
        return Err(fatal(
            "this is a DASH (.mpd) stream, which RustyAirSDR cannot play yet. HLS (.m3u8) and MPEG-TS streams work.",
        ));
    }
    if head.len() >= 8 && &head[4..8] == b"ftyp" {
        return Err(fatal(
            "this is an MP4 file or fragmented MP4 stream, which RustyAirSDR cannot play yet.",
        ));
    }
    let mut ts = (0..head.len().saturating_sub(188).min(400))
        .any(|i| head[i] == 0x47 && head[i + 188] == 0x47);
    if !ts && head.len() < 377 {
        ts = head.contains(&0x47); // too short to tell: try
    }
    if !ts {
        if content_type.contains("text/html") || b.starts_with(b"<") {
            return Err(fatal(
                "the address is a web page, not a stream (the server sent HTML)",
            ));
        }
        let ct = if content_type.is_empty() {
            "unknown"
        } else {
            content_type
        };
        return Err(fatal(format!(
            "the data is not an MPEG transport stream or an HLS playlist (content type {ct})"
        )));
    }
    Ok(())
}

mod run_hls;
mod run_udp;

#[cfg(test)]
mod tests;
