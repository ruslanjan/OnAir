// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SpyServer client (port of `core/src/source/source_spyserver.cpp`): an
//! Airspy, Airspy HF+ or RTL-SDR served by Airspy's spyserver, protocol
//! 2.0.1700. The message and command formats come from `rusty_air_sdr_net::spy`.
//!
//! The client sends HELLO, reads DEVICE_INFO and CLIENT_SYNC, then sets the
//! streaming mode (IQ only), the format, the decimation, the frequency and
//! the gain, and turns streaming on. The rates are the server radio's full
//! rate / 2^n. A server that does not give control ("read only") keeps its
//! own frequency and gain. A lost connection is made again (5 tries).
//!
//! Arguments: `host=name:port` (port 5555 by default), `gain=` (the
//! server's gain index), `format=8|16`.

use crate::args::Args;
use crate::feed::{self, Feed, Reader, lock};
use crate::net::{self, Writer};
use rusty_air_sdr_core::{Complex32, Error, Hz, Result, Source};
use rusty_air_sdr_net::spy;
use std::net::TcpStream;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

pub const DEFAULT_PORT: u16 = 5555;

pub mod setting {
    pub const STREAMING_MODE: u32 = 0;
    pub const STREAMING_ENABLED: u32 = 1;
    pub const GAIN: u32 = 2;
    pub const IQ_FORMAT: u32 = 100;
    pub const IQ_FREQUENCY: u32 = 101;
    pub const IQ_DECIMATION: u32 = 102;
}

pub const STREAM_IQ: u32 = 1;
pub const FMT_UINT8: u32 = 1;
pub const FMT_INT16: u32 = 2;
pub const FMT_FLOAT: u32 = 4;
pub const MSG_DEVICE_INFO: u32 = 0;
pub const MSG_CLIENT_SYNC: u32 = 1;
pub const MSG_IQ_UINT8: u32 = 100;
pub const MSG_IQ_INT16: u32 = 101;
pub const MSG_IQ_FLOAT: u32 = 103;

/// What the server said about itself.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct SpyInfo {
    pub dev_type: u32,
    pub serial: u32,
    pub max_rate: u32,
    pub dec_stages: u32,
    pub max_gain_index: u32,
    pub min_freq: u32,
    pub max_freq: u32,
    pub min_dec: u32,
    pub forced_format: u32,
    pub can_control: bool,
    pub gain: u32,
    pub dev_center: u32,
    pub min_iq_center: u32,
    pub max_iq_center: u32,
    pub known: bool,
    pub synced: bool,
}

impl SpyInfo {
    pub fn parse_device_info(&mut self, b: &[u8]) {
        let v = spy::device_info(b);
        self.dev_type = v[0];
        self.serial = v[1];
        self.max_rate = v[2];
        self.dec_stages = v[4];
        self.max_gain_index = v[6];
        self.min_freq = v[7];
        self.max_freq = v[8];
        self.min_dec = v[10];
        self.forced_format = v[11];
        self.known = true;
    }

    pub fn parse_client_sync(&mut self, b: &[u8]) {
        let v = spy::client_sync(b);
        self.can_control = v[0] != 0;
        self.gain = v[1];
        self.dev_center = v[2];
        self.min_iq_center = v[5];
        self.max_iq_center = v[6];
        self.synced = true;
    }

    /// The rates offered, the fastest first.
    pub fn rates(&self) -> Vec<f64> {
        let mut out = [0f64; 20];
        let n = spy::rates(self.max_rate, self.dec_stages, self.min_dec, &mut out);
        out[..n.min(20)].to_vec()
    }

    /// The decimation for `want`: the slowest rate at or above it (the
    /// fastest when none is); with the rate.
    pub fn decimation_for(&self, want: f64) -> (u32, f64) {
        let rates = self.rates();
        let mut dec = self.min_dec;
        for (k, r) in rates.iter().enumerate() {
            if *r >= want * 0.9999 {
                dec = self.min_dec + k as u32;
            }
        }
        (
            dec,
            f64::from(self.max_rate) / f64::from(1u32 << dec.min(31)),
        )
    }
}

/// Converts the body of an IQ message; `scale` takes the server's digital
/// gain back out.
pub fn convert(ty: u32, body: &[u8], scale: f32, out: &mut Vec<Complex32>) {
    match ty {
        MSG_IQ_UINT8 => out.extend(body.chunks_exact(2).map(|p| {
            Complex32::new(
                (f32::from(p[0]) - 128.0) / 128.0 * scale,
                (f32::from(p[1]) - 128.0) / 128.0 * scale,
            )
        })),
        MSG_IQ_INT16 => out.extend(body.chunks_exact(4).map(|p| {
            Complex32::new(
                f32::from(i16::from_le_bytes([p[0], p[1]])) / 32768.0 * scale,
                f32::from(i16::from_le_bytes([p[2], p[3]])) / 32768.0 * scale,
            )
        })),
        MSG_IQ_FLOAT => {
            let mut c = feed::cf32_converter();
            let start = out.len();
            c(body, out);
            for z in &mut out[start..] {
                *z *= scale;
            }
        }
        _ => {}
    }
}

/// The settings the client wants (sent at each connect and when changed).
#[derive(Debug, Clone, Copy, PartialEq)]
struct Wanted {
    rate: f64,
    freq: f64,
    gain: Option<u32>,
    format: u32,
}

struct Shared {
    host: String,
    port: u16,
    writer: Writer,
    wanted: Mutex<Wanted>,
    info: Mutex<SpyInfo>,
    /// The rate in use (f64 bits).
    rate: AtomicU64,
}

fn send_setting(w: &Writer, id: u32, v: u32) -> bool {
    let mut b = [0u8; 16];
    let n = spy::set_setting(id, v, &mut b);
    w.send(&b[..n])
}

fn read_message(
    s: &mut TcpStream,
    feed: &Feed,
    body: &mut Vec<u8>,
    stall: Duration,
) -> std::result::Result<(u32, u32, u32), String> {
    let mut h = [0u8; spy::HEADER_LEN];
    net::read_full(s, &mut h, feed, stall)?;
    let (ty, flags, size) = spy::header(&h).ok_or("a message from the server makes no sense")?;
    let seq = u32::from_le_bytes([h[12], h[13], h[14], h[15]]);
    body.resize(size as usize, 0);
    net::read_full(s, body, feed, stall)?;
    Ok((ty, flags, seq))
}

/// Sends the wanted settings that the server info allows.
fn apply(sh: &Shared, info: &SpyInfo) -> bool {
    let w = *lock(&sh.wanted);
    let (dec, rate) = info.decimation_for(w.rate);
    let fmt = match info.forced_format {
        FMT_UINT8 | FMT_INT16 | FMT_FLOAT => info.forced_format,
        _ => w.format,
    };
    let hz = if w.freq.is_finite() {
        w.freq.clamp(0.0, 4.29e9).round() as u32
    } else {
        0
    };
    let mut ok = send_setting(&sh.writer, setting::IQ_FORMAT, fmt)
        && send_setting(&sh.writer, setting::IQ_DECIMATION, dec)
        && send_setting(&sh.writer, setting::IQ_FREQUENCY, hz);
    if info.can_control
        && let Some(g) = w.gain
    {
        ok = ok && send_setting(&sh.writer, setting::GAIN, g.min(info.max_gain_index));
    }
    sh.rate.store(rate.to_bits(), Ordering::Relaxed);
    ok
}

/// Connects and does HELLO; returns the socket and the server info.
fn handshake(sh: &Shared, feed: &Feed) -> std::result::Result<(TcpStream, SpyInfo), String> {
    let mut s = net::connect(&sh.host, sh.port, net::CONNECT_TIMEOUT)?;
    let mut b = [0u8; 32];
    let n = spy::hello(&mut b);
    std::io::Write::write_all(&mut s, &b[..n]).map_err(|e| e.to_string())?;
    let mut info = SpyInfo::default();
    let mut body = Vec::new();
    for _ in 0..64 {
        if info.known && info.synced {
            break;
        }
        let (ty, _, _) = read_message(&mut s, feed, &mut body, net::CONNECT_TIMEOUT)
            .map_err(|e| format!("not a SpyServer, or it refused this client: {e}"))?;
        match ty {
            MSG_DEVICE_INFO => info.parse_device_info(&body),
            MSG_CLIENT_SYNC => info.parse_client_sync(&body),
            _ => {}
        }
    }
    if !info.known || info.dev_type == 0 || info.max_rate == 0 {
        return Err("the server has no radio connected".into());
    }
    Ok((s, info))
}

fn session(
    sh: &Shared,
    feed: &Feed,
    first: Option<(TcpStream, SpyInfo)>,
) -> std::result::Result<(), (String, bool)> {
    let (mut s, mut info) = match first {
        Some(x) => x,
        None => handshake(sh, feed).map_err(|e| (e, false))?,
    };
    *lock(&sh.info) = info;
    sh.writer
        .set(Some(s.try_clone().map_err(|e| (e.to_string(), false))?));
    let ok = send_setting(&sh.writer, setting::STREAMING_MODE, STREAM_IQ)
        && apply(sh, &info)
        && send_setting(&sh.writer, setting::STREAMING_ENABLED, 1);
    if !ok {
        return Err(("the connection dropped".into(), false));
    }
    let mut body = Vec::new();
    let mut out = Vec::new();
    let mut last_seq: Option<u32> = None;
    let mut streamed = false;
    loop {
        let (ty, flags, seq) =
            read_message(&mut s, feed, &mut body, net::STALL).map_err(|e| (e, streamed))?;
        match ty {
            MSG_CLIENT_SYNC => {
                info.parse_client_sync(&body);
                *lock(&sh.info) = info;
            }
            MSG_IQ_UINT8 | MSG_IQ_INT16 | MSG_IQ_FLOAT => {
                if let Some(l) = last_seq {
                    let gap = seq.wrapping_sub(l).wrapping_sub(1);
                    if gap > 0 && gap < 1000 {
                        feed.lost.fetch_add(u64::from(gap), Ordering::Relaxed);
                    }
                }
                last_seq = Some(seq);
                let scale = if flags != 0 {
                    10f32.powf(-(flags as f32) / 20.0)
                } else {
                    1.0
                };
                out.clear();
                convert(ty, &body, scale, &mut out);
                feed.push(&out);
                streamed = true;
            }
            _ => {}
        }
    }
}

/// A SpyServer as a source.
pub struct SpyServerSource {
    sh: Arc<Shared>,
    reader: Reader,
}

impl SpyServerSource {
    pub fn open(args: &Args, rate: f64) -> Result<SpyServerSource> {
        let (host, port) = args.host_port(DEFAULT_PORT)?;
        let format = match args.str_or("format", "8") {
            "16" => FMT_INT16,
            _ => FMT_UINT8,
        };
        let wanted = Wanted {
            rate: args.num_or("rate", rate)?,
            freq: args.num_or("freq", 100e6)?,
            gain: args.num("gain")?.map(|g| g.clamp(0.0, 1000.0) as u32),
            format,
        };
        let sh = Arc::new(Shared {
            host: host.clone(),
            port,
            writer: Writer::default(),
            wanted: Mutex::new(wanted),
            info: Mutex::new(SpyInfo::default()),
            rate: AtomicU64::new(0),
        });
        // the first connect here, so a wrong address is reported at once
        let probe = Feed::new("probe", 1);
        let first = handshake(&sh, &probe)
            .map_err(|e| Error::Device(format!("SpyServer {host}:{port}: {e}")))?;
        let info = first.1;
        let (_, r) = info.decimation_for(wanted.rate);
        sh.rate.store(r.to_bits(), Ordering::Relaxed);
        let name = format!(
            "SpyServer {host}:{port} ({} {:08X})",
            spy::dev_name(info.dev_type),
            info.serial
        );
        let feed = Feed::new(name, feed::DEFAULT_QUEUE);
        let s2 = Arc::clone(&sh);
        let mut first = Some(first);
        let reader = Reader::spawn(feed, "rusty-air-sdr-spyserver", move |feed| {
            net::reconnect_loop(&feed, 5, |f| session(&s2, f, first.take()));
            s2.writer.close();
        })?;
        Ok(SpyServerSource { sh, reader })
    }

    /// What the server said about itself (the latest CLIENT_SYNC).
    pub fn info(&self) -> SpyInfo {
        *lock(&self.sh.info)
    }

    /// IQ messages the server dropped (sequence gaps).
    pub fn lost_messages(&self) -> u64 {
        self.reader.feed.lost.load(Ordering::Relaxed)
    }
}

impl Source for SpyServerSource {
    fn sample_rate(&self) -> f64 {
        f64::from_bits(self.sh.rate.load(Ordering::Relaxed))
    }

    fn center_frequency(&self) -> Hz {
        lock(&self.sh.wanted).freq
    }

    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        lock(&self.sh.wanted).freq = f;
        let hz = if f.is_finite() {
            f.clamp(0.0, 4.29e9).round() as u32
        } else {
            0
        };
        send_setting(&self.sh.writer, setting::IQ_FREQUENCY, hz);
        Ok(f64::from(hz))
    }

    /// `db` is the server's gain index (0..max); None keeps the server's gain.
    fn set_gain(&mut self, db: Option<f32>) -> Result<()> {
        let g = db.map(|d| {
            if d.is_finite() {
                d.round().max(0.0) as u32
            } else {
                0
            }
        });
        lock(&self.sh.wanted).gain = g;
        let info = self.info();
        if let Some(g) = g
            && info.can_control
        {
            send_setting(&self.sh.writer, setting::GAIN, g.min(info.max_gain_index));
        }
        Ok(())
    }

    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        self.reader.feed.read(out)
    }

    fn is_realtime(&self) -> bool {
        true
    }

    fn describe(&self) -> String {
        let i = self.info();
        self.reader.feed.describe(&format!(
            "{} Msps, {}",
            self.sample_rate() / 1e6,
            if i.can_control {
                "in control"
            } else {
                "read only"
            }
        ))
    }
}

impl Drop for SpyServerSource {
    fn drop(&mut self) {
        self.reader.feed.request_stop();
        self.sh.writer.close();
        self.reader.stop();
    }
}

#[cfg(test)]
pub mod tests;
