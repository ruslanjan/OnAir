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

impl Ctx {
    fn stopped(&self) -> bool {
        self.stop.load(Ordering::Relaxed)
    }

    fn set(&self, state: StreamState, msg: &str) {
        let mut i = lock(&self.info);
        i.state = state;
        i.message = msg.to_owned();
    }

    fn set_kind(&self, k: &str) {
        lock(&self.info).kind = k.to_owned();
    }

    /// Wait in small steps; false when stopping.
    fn sleep(&self, d: Duration) -> bool {
        let end = Instant::now() + d;
        while Instant::now() < end {
            if self.stopped() {
                return false;
            }
            std::thread::sleep(
                Duration::from_millis(20).min(end.saturating_duration_since(Instant::now())),
            );
        }
        !self.stopped()
    }

    /// Send, waiting while the channel is full; false when stopping or the receiver is gone.
    fn send(&self, mut m: StreamMsg) -> bool {
        loop {
            if self.stopped() {
                return false;
            }
            match self.tx.try_send(m) {
                Ok(()) => return true,
                Err(TrySendError::Full(back)) => {
                    m = back;
                    std::thread::sleep(Duration::from_millis(10));
                }
                Err(TrySendError::Disconnected(_)) => {
                    self.stop.store(true, Ordering::Relaxed);
                    return false;
                }
            }
        }
    }

    /// Send packets in chunks; `dur` spread over them.
    fn send_packets(&self, data: &[u8], dur: f64, mut disc: bool) -> bool {
        let n = data.len() / TS_PACKET;
        if n == 0 {
            return true;
        }
        lock(&self.info).bytes += data.len() as u64;
        for c in data.chunks(CHUNK_PACKETS * TS_PACKET) {
            let k = c.len() / TS_PACKET;
            let chunk = Chunk {
                data: c[..k * TS_PACKET].to_vec(),
                dur: dur * k as f64 / n as f64,
                discontinuity: disc,
            };
            disc = false;
            if !self.send(StreamMsg::Data(chunk)) {
                return false;
            }
        }
        true
    }

    fn run(self) {
        let mut back = self.opt.retry_base;
        let mut tries = 0u32;
        while !self.stopped() {
            let started = Instant::now();
            let r = self.once();
            if self.stopped() {
                break;
            }
            let why = match r {
                Ok(End::Stopped) => break,
                Ok(End::Playlist) => {
                    self.set(StreamState::Playlist, "");
                    return;
                }
                Ok(End::Ended(m)) => {
                    self.set(StreamState::Ended, &m);
                    return;
                }
                Err(f) if f.fatal => {
                    self.set(StreamState::Error, &f.msg);
                    return;
                }
                Err(f) => f.msg,
            };
            if started.elapsed() > Duration::from_secs(30) {
                back = self.opt.retry_base;
                tries = 0;
            }
            tries += 1;
            if self.opt.max_retries.is_some_and(|m| tries > m) {
                self.set(StreamState::Error, &why);
                return;
            }
            lock(&self.info).reconnects += 1;
            let why = if why.is_empty() {
                "the connection was lost".to_owned()
            } else {
                why
            };
            self.set(
                StreamState::Reconnecting,
                &format!(
                    "{why}. Trying again in {:.0} s (attempt {tries})",
                    back.as_secs_f64()
                ),
            );
            if !self.sleep(back) {
                break;
            }
            back = back.mul_f64(1.8).min(self.opt.retry_max);
        }
        self.set(StreamState::Stopped, "");
    }

    fn once(&self) -> Attempt {
        self.set(StreamState::Connecting, "connecting");
        let url = self.url.as_str();
        if url.starts_with("demo:") {
            return self.run_demo();
        }
        if let Some(path) = local_path(url) {
            return self.run_file(&path);
        }
        let Some(u) = parse_url(url) else {
            return Err(fatal(format!(
                "this is not a valid address: {} (use http://, https://, udp:// or rtp://)",
                redact_url(url)
            )));
        };
        match u.scheme.as_str() {
            "udp" | "rtp" => self.run_udp(&u.host, u.port, u.scheme == "rtp"),
            "http" | "https" => self.run_http(url),
            "rtsp" | "rtsps" => Err(fatal("RTSP streams are not supported in this version")),
            s => Err(fatal(format!(
                "OnAir cannot open {s}:// streams (http, https, udp and rtp work)"
            ))),
        }
    }

    // ---- the built-in test multiplex ----
    fn run_demo(&self) -> Attempt {
        self.set_kind("test multiplex");
        self.set(StreamState::Playing, "");
        let mut g = TsGen::new(TsGenConfig::default());
        let step = 0.1;
        loop {
            let pk = g.packets_for(step);
            let data: Vec<u8> = pk.iter().flatten().copied().collect();
            if !self.send_packets(&data, step, false) {
                return Ok(End::Stopped);
            }
        }
    }

    // ---- a local file ----
    fn run_file(&self, path: &std::path::Path) -> Attempt {
        let mut f = std::fs::File::open(path)
            .map_err(|e| fatal(format!("cannot open {}: {e}", path.display())))?;
        let mut head = vec![0u8; 4096];
        let n = read_some(&mut f, &mut head)
            .map_err(|e| fatal(format!("cannot read {}: {e}", path.display())))?;
        head.truncate(n);
        if starts_m3u(&head) {
            let mut all = head;
            (&mut f)
                .take(MAX_TEXT as u64)
                .read_to_end(&mut all)
                .map_err(|e| fatal(e.to_string()))?;
            let text = String::from_utf8_lossy(&all);
            let pl = parse_m3u(&text, "");
            if pl.is_hls_stream {
                return Err(fatal(
                    "an HLS playlist is opened over http:// or https://, not from a file",
                ));
            }
            self.send(StreamMsg::Playlist(pl));
            return Ok(End::Playlist);
        }
        sniff(&head, "")?;
        self.set_kind("MPEG-TS file");
        self.set(StreamState::Playing, "");
        let mut pacer = PcrPacer::new();
        let mut al = TsAligner::new();
        let mut out = Vec::new();
        al.feed(&head, &mut out);
        let d = pacer.dur(&out);
        if !self.send_packets(&out, d, false) {
            return Ok(End::Stopped);
        }
        let mut buf = vec![0u8; 64 * 1024];
        loop {
            let k = match f.read(&mut buf) {
                Ok(0) => return Ok(End::Ended("the file has ended".into())),
                Ok(k) => k,
                Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                Err(e) => return Err(fatal(format!("cannot read {}: {e}", path.display()))),
            };
            al.feed(&buf[..k], &mut out);
            let d = pacer.dur(&out);
            if !self.send_packets(&out, d, false) {
                return Ok(End::Stopped);
            }
        }
    }

    // ---- UDP / RTP ----
    fn run_udp(&self, host: &str, port: u16, rtp: bool) -> Attempt {
        if port == 0 {
            return Err(fatal(
                "give the UDP port, for example udp://@239.0.0.1:1234",
            ));
        }
        let host = host.trim();
        let addr: Option<Ipv4Addr> = if host.is_empty() || host == "@" {
            None
        } else if let Ok(a) = host.parse::<Ipv4Addr>() {
            Some(a)
        } else {
            let a = (host, port).to_socket_addrs().ok().and_then(|mut it| {
                it.find_map(|s| {
                    if let SocketAddr::V4(v) = s {
                        Some(*v.ip())
                    } else {
                        None
                    }
                })
            });
            Some(a.ok_or_else(|| retry(format!("cannot find the address {host}")))?)
        };
        let multicast = addr.is_some_and(|a| a.is_multicast());
        let bind_ip = match addr {
            Some(a) if !multicast && !a.is_unspecified() => a,
            _ => Ipv4Addr::UNSPECIFIED,
        };
        let sock = UdpSocket::bind((bind_ip, port))
            .or_else(|_| UdpSocket::bind((Ipv4Addr::UNSPECIFIED, port)))
            .map_err(|e| {
                retry(format!(
                    "cannot listen on UDP port {port} (is another program using it?): {e}"
                ))
            })?;
        if let (true, Some(g)) = (multicast, addr) {
            let iface = self.opt.multicast_iface.unwrap_or(Ipv4Addr::UNSPECIFIED);
            sock.join_multicast_v4(&g, &iface).map_err(|e| {
                retry(format!(
                    "could not join the multicast group {g}: {e} (check the network adapter)"
                ))
            })?;
        }
        sock.set_read_timeout(Some(Duration::from_millis(200)))
            .map_err(|e| retry(e.to_string()))?;
        self.set_kind(&format!(
            "{}{}",
            if rtp { "RTP" } else { "UDP" },
            if multicast { " multicast" } else { "" }
        ));
        self.set(
            StreamState::Buffering,
            &format!("waiting for data on port {port}"),
        );
        let mut al = TsAligner::new();
        let mut out = Vec::new();
        let mut buf = vec![0u8; 65536];
        let mut last_data = Instant::now();
        let mut first = true;
        let mut last_seq: Option<u16> = None;
        let r = loop {
            if self.stopped() {
                break Ok(End::Stopped);
            }
            let k = match sock.recv(&mut buf) {
                Ok(k) if k > 0 => k,
                _ => {
                    if last_data.elapsed() > self.opt.udp_timeout {
                        break Err(retry(format!(
                            "no data arrived for {} seconds on port {port}",
                            self.opt.udp_timeout.as_secs()
                        )));
                    }
                    continue;
                }
            };
            last_data = Instant::now();
            let mut p = &buf[..k];
            let mut disc = false;
            if p[0] != 0x47
                && let Some((pl, seq)) = rtp_payload(p)
            {
                disc = last_seq.is_some_and(|l| seq != l.wrapping_add(1));
                last_seq = Some(seq);
                p = pl;
            }
            if first {
                first = false;
                self.set(StreamState::Playing, "");
            }
            al.feed(p, &mut out);
            if !self.send_packets(&out, 0.0, disc) {
                break Ok(End::Stopped);
            }
        };
        if let (true, Some(g)) = (multicast, addr) {
            let _ = sock.leave_multicast_v4(
                &g,
                &self.opt.multicast_iface.unwrap_or(Ipv4Addr::UNSPECIFIED),
            );
        }
        r
    }

    // ---- HTTP ----
    fn run_http(&self, url: &str) -> Attempt {
        let mut body = self.client.open(url, &self.opt.http).map_err(classify)?;
        let mut head = vec![0u8; 4096];
        let n = read_some(&mut body.reader, &mut head)
            .map_err(|e| retry(format!("network error: {e}")))?;
        if n == 0 {
            return Err(retry("the server sent no data"));
        }
        head.truncate(n);
        let base = if body.final_url.is_empty() {
            url.to_owned()
        } else {
            body.final_url.clone()
        };
        if starts_m3u(&head) {
            let mut all = head;
            (&mut body.reader)
                .take(MAX_TEXT as u64)
                .read_to_end(&mut all)
                .map_err(|e| retry(format!("network error: {e}")))?;
            let text = String::from_utf8_lossy(&all).into_owned();
            let pl = parse_m3u(&text, &base);
            if pl.is_hls_stream {
                return self.run_hls(&base, &text);
            }
            self.send(StreamMsg::Playlist(pl));
            return Ok(End::Playlist);
        }
        sniff(&head, &body.content_type)?;
        let file = body.content_length.is_some();
        self.set_kind(if file {
            "MPEG-TS file over HTTP"
        } else {
            "MPEG-TS over HTTP"
        });
        self.set(StreamState::Playing, "");
        let mut pacer = PcrPacer::new();
        let mut al = TsAligner::new();
        let mut out = Vec::new();
        let mut data = head;
        let mut buf = vec![0u8; 64 * 1024];
        loop {
            al.feed(&data, &mut out);
            let d = if file { pacer.dur(&out) } else { 0.0 };
            if !self.send_packets(&out, d, false) {
                return Ok(End::Stopped);
            }
            let k = match body.reader.read(&mut buf) {
                Ok(0) if file => return Ok(End::Ended("the stream has ended".into())),
                Ok(0) => return Err(retry("the server ended the stream")),
                Ok(k) => k,
                Err(e) if e.kind() == std::io::ErrorKind::Interrupted => 0,
                Err(e) => return Err(retry(format!("network error: {e}"))),
            };
            data.clear();
            data.extend_from_slice(&buf[..k]);
        }
    }

    fn fetch(
        &self,
        url: &str,
        extra: Option<(String, String)>,
        max: usize,
    ) -> Result<Vec<u8>, String> {
        let mut o = self.opt.http.clone();
        o.headers.extend(extra);
        self.client.get_all(url, &o, max).map(|(v, _)| v)
    }

    fn fetch_text(&self, url: &str) -> Result<String, String> {
        self.fetch(url, None, MAX_TEXT)
            .map(|v| String::from_utf8_lossy(&v).into_owned())
    }

    // ---- HLS ----
    fn run_hls(&self, start_url: &str, first: &str) -> Attempt {
        self.set_kind("HLS");
        let mut pl = parse_hls(first, start_url).map_err(fatal)?;
        let master = pl.master;
        let mut vars: Vec<HlsVariant> = Vec::new();
        let mut cur = 0usize;
        let mut media_url = start_url.to_owned();
        if master {
            vars = pl.variants.clone();
            vars.sort_by_key(|v| v.bandwidth);
            if vars.is_empty() {
                return Err(fatal("the playlist lists no video streams"));
            }
            let (mut at, mut st) = (Vec::new(), Vec::new());
            for m in &pl.media {
                let nm = if m.lang.is_empty() {
                    m.name.clone()
                } else {
                    format!("{} ({})", m.name, m.lang)
                };
                match m.typ.as_str() {
                    "AUDIO" => at.push(nm),
                    "SUBTITLES" | "CLOSED-CAPTIONS" => st.push(nm),
                    _ => {}
                }
            }
            {
                let mut i = lock(&self.info);
                i.variants = vars.clone();
                i.audio_tracks = at;
                i.subtitle_tracks = st;
            }
            // start near 2.5 Mbit/s, then adapt from the measured speed
            cur = (vars.len() - 1) / 2;
            if let Some(i) = vars.iter().rposition(|v| v.bandwidth <= 2_500_000) {
                cur = i;
            }
        }
        let mut thr = 0.0f64;
        let mut last_seq: i64 = -1;
        let mut started = false;
        let mut key: Option<(String, [u8; 16])> = None;
        let mut last_change = Instant::now();
        let mut fails = 0;
        let (mut last_count, mut last_first) = (0usize, -1i64);
        loop {
            if self.stopped() {
                return Ok(End::Stopped);
            }
            let forced = self.forced.load(Ordering::Relaxed);
            let forced = (forced >= 0).then_some(forced as usize);
            if master {
                cur = pick_variant(&vars, thr, forced, cur);
                media_url = vars[cur].uri.clone();
                {
                    let mut i = lock(&self.info);
                    i.variant = Some(cur);
                }
                let text = self
                    .fetch_text(&media_url)
                    .map_err(|e| retry(format!("could not load the stream's playlist: {e}")))?;
                let m = parse_hls(&text, &media_url).map_err(fatal)?;
                if m.master {
                    return Err(fatal(
                        "the playlist points to another list of playlists, which OnAir does not follow",
                    ));
                }
                pl = m;
            }
            if !pl.key_method.is_empty() && pl.key_method != "NONE" && pl.key_method != "AES-128" {
                lock(&self.info).drm = true;
                return Err(fatal(
                    if pl.key_method.starts_with("DRM:") || pl.key_method.starts_with("SAMPLE-AES")
                    {
                        format!(
                            "this stream is protected by DRM ({}). OnAir does not open DRM protected streams.",
                            pl.key_method
                        )
                    } else {
                        format!("unknown encryption method {}", pl.key_method)
                    },
                ));
            }
            if pl.fmp4 {
                return Err(fatal(
                    "this stream uses fragmented MP4 segments (CMAF), which OnAir cannot play yet. Streams with MPEG-TS segments work.",
                ));
            }
            if pl.segments.is_empty() && pl.end_list {
                return Ok(End::Ended("the stream has ended".into()));
            }
            if last_seq >= 0 && pl.segments.last().is_some_and(|s| s.seq < last_seq) {
                last_seq = pl.segments.first().map_or(-1, |s| s.seq - 1); // the numbering restarted
            }
            let mut todo: Vec<&HlsSegment> =
                pl.segments.iter().filter(|s| s.seq > last_seq).collect();
            if !started && pl.live && self.opt.live_edge_start && todo.len() > 3 {
                todo.drain(..todo.len() - 3);
            }
            if !todo.is_empty() {
                last_change = Instant::now();
            }
            let mut switch = false;
            for sg in todo {
                if self.stopped() {
                    return Ok(End::Stopped);
                }
                let mut iv = [0u8; 16];
                let enc = pl.key_method == "AES-128" && !pl.key_uri.is_empty();
                if enc {
                    if key.as_ref().is_none_or(|(u, _)| *u != pl.key_uri) {
                        let kb = self
                            .fetch(&pl.key_uri, None, 1024)
                            .map_err(|e| retry(format!("could not load the AES-128 key: {e}")))?;
                        let k: [u8; 16] = kb.as_slice().try_into().map_err(|_| {
                            fatal(
                                "the AES-128 key is not 16 bytes (the key server may need a login)",
                            )
                        })?;
                        key = Some((pl.key_uri.clone(), k));
                    }
                    iv = sg.iv.unwrap_or_else(|| {
                        let mut v = [0u8; 16];
                        v[8..].copy_from_slice(&(sg.seq as u64).to_be_bytes());
                        v
                    });
                }
                let range = sg.byte_range.map(|(o, l)| {
                    (
                        "Range".to_owned(),
                        format!("bytes={o}-{}", (o + l).saturating_sub(1)),
                    )
                });
                let t0 = Instant::now();
                let mut data = match self.fetch(&sg.uri, range, MAX_SEGMENT) {
                    Ok(d) => d,
                    Err(e) => {
                        if self.stopped() {
                            return Ok(End::Stopped);
                        }
                        fails += 1;
                        last_seq = sg.seq; // skip it: one missing segment must not stop the picture
                        self.set(
                            StreamState::Buffering,
                            &format!("segment {} failed: {e}", sg.seq),
                        );
                        if fails >= 5 {
                            return Err(retry(format!("segments keep failing: {e}")));
                        }
                        continue;
                    }
                };
                fails = 0;
                let dt = t0.elapsed().as_secs_f64().max(0.001);
                let bps = data.len() as f64 * 8.0 / dt;
                thr = if thr <= 0.0 {
                    bps
                } else {
                    0.6 * thr + 0.4 * bps
                };
                lock(&self.info).measured_bps = thr;
                if enc {
                    let k = key.as_ref().map(|k| k.1).unwrap_or_default();
                    data = aes128_cbc_decrypt(&k, &iv, &data).ok_or_else(|| {
                        fatal("could not decrypt a segment (wrong key or damaged data)")
                    })?;
                }
                if data.is_empty() || (data[0] != 0x47 && data.len() > 188 && data[188] != 0x47) {
                    if data.len() >= 8 && &data[4..8] == b"ftyp" {
                        return Err(fatal(
                            "this stream uses MP4 segments, which OnAir cannot play yet. Streams with MPEG-TS segments work.",
                        ));
                    }
                    if data.starts_with(b"ID3") {
                        return Err(fatal(
                            "this is an audio-only stream (AAC/MP3 segments); OnAir plays HLS streams with MPEG-TS segments.",
                        ));
                    }
                    if data.len() > 188 {
                        return Err(fatal(
                            "the segments are not MPEG-TS (the first bytes do not look like a transport stream)",
                        ));
                    }
                }
                let mut al = TsAligner::new();
                let mut out = Vec::new();
                al.feed(&data, &mut out);
                last_seq = sg.seq;
                if !started {
                    started = true;
                    self.set(StreamState::Playing, "");
                }
                let dur = if sg.dur > 0.0 {
                    sg.dur
                } else {
                    pl.target_duration
                };
                if !self.send_packets(&out, dur, sg.discontinuity) {
                    return Ok(End::Stopped);
                }
                if master {
                    let f = self.forced.load(Ordering::Relaxed);
                    let f = (f >= 0).then_some(f as usize);
                    if pick_variant(&vars, thr, f, cur) != cur {
                        switch = true;
                        break;
                    }
                }
            }
            if switch {
                continue;
            }
            if !pl.live {
                if pl.segments.iter().any(|s| s.seq > last_seq) {
                    continue;
                }
                return Ok(End::Ended("the stream has ended".into()));
            }
            let first = pl.segments.first().map_or(-1, |s| s.seq);
            if pl.segments.len() == last_count && first == last_first {
                let idle = last_change.elapsed().as_secs_f64();
                if idle > (pl.target_duration * 5.0).max(30.0) {
                    return Err(retry(format!(
                        "the playlist has not changed for {idle:.0} seconds (the stream seems to have stopped)"
                    )));
                }
            }
            last_count = pl.segments.len();
            last_first = first;
            if !self.sleep(Duration::from_secs_f64((pl.target_duration / 2.0).max(0.5))) {
                return Ok(End::Stopped);
            }
            if !master {
                let text = self
                    .fetch_text(&media_url)
                    .map_err(|e| retry(format!("could not reload the playlist: {e}")))?;
                pl = parse_hls(&text, &media_url).map_err(fatal)?;
            }
        }
    }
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
            "this is a DASH (.mpd) stream, which OnAir cannot play yet. HLS (.m3u8) and MPEG-TS streams work.",
        ));
    }
    if head.len() >= 8 && &head[4..8] == b"ftyp" {
        return Err(fatal(
            "this is an MP4 file or fragmented MP4 stream, which OnAir cannot play yet.",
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pcr_pacing_follows_the_clock() {
        let mut g = TsGen::new(TsGenConfig::default());
        let data: Vec<u8> = g.packets_for(5.0).iter().flatten().copied().collect();
        let mut p = PcrPacer::new();
        let total: f64 = data.chunks(TS_PACKET * 50).map(|c| p.dur(c)).sum();
        assert!((total - 5.0).abs() < 0.3, "{total}");
    }

    #[test]
    fn sniffing() {
        assert!(
            sniff(b"<html><body>", "text/html")
                .is_err_and(|f| f.fatal && f.msg.contains("web page"))
        );
        assert!(sniff(b"<?xml version", "").is_err_and(|f| f.msg.contains("DASH")));
        let mut ts = vec![0u8; 400];
        ts[0] = 0x47;
        ts[188] = 0x47;
        assert!(sniff(&ts, "video/mp2t").is_ok());
        assert!(starts_m3u(b"\xEF\xBB\xBF\n#EXTM3U\n"));
    }
}
