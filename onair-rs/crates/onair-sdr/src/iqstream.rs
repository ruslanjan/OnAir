// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! IQ stream (port of `core/src/source/source_iqstream.cpp`, see
//! `docs/IQ-STREAM.md`): complex samples that another program sends. The
//! sender has the receiver, so the frequency and the rate are the stream's.
//!
//! With a header: every packet is a 36-byte little-endian header (size,
//! sequence, rate, bandwidth, centre low 32 bits, time ns, centre bits 32..47
//! in the top 16 bits, format: bits per I and per Q 32 / 16 (half float) /
//! 8), for 8-bit samples a float32 scale, then I/Q pairs. Over TCP OnAir
//! connects to the sender; over UDP (`udp=on`) OnAir listens and each
//! datagram is one packet (a multicast group is joined).
//!
//! Without a header (`raw=cu8|cs8|cs16|cs16be|cf32|cf32be`, `rate=`,
//! `skip=`): only interleaved I/Q; the rate is the one given.
//!
//! Arguments: `host=name:port`, `udp=on`, `raw=`, `rate=`, `skip=`.

use crate::args::Args;
use crate::feed::{self, Feed, Reader, lock};
use crate::net;
use onair_core::{Complex32, Error, Hz, Result, Source};
use std::net::{Ipv4Addr, UdpSocket};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

pub const HEADER: usize = 36;
pub const MAX_PAIRS: u32 = 20_000;

/// A decoded packet header.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Header {
    pub size: u32,
    pub seq: u32,
    pub rate: u32,
    pub bandwidth: u32,
    pub center: f64,
    pub time_ns: u64,
    pub bits: u32,
    /// Where the samples start.
    pub payload_at: usize,
    pub samples: u32,
}

pub fn decode_header(h: &[u8]) -> Option<Header> {
    if h.len() < HEADER {
        return None;
    }
    let w = |k: usize| u32::from_le_bytes([h[k], h[k + 1], h[k + 2], h[k + 3]]);
    let bits = w(32) & 0xff;
    if !matches!(bits, 8 | 16 | 32) {
        return None;
    }
    let size = w(0);
    let payload_at = HEADER + if bits == 8 { 4 } else { 0 };
    let pair = bits as usize / 4;
    let rate = w(8);
    if rate == 0
        || (size as usize) < payload_at
        || !(size as usize - payload_at).is_multiple_of(pair)
    {
        return None;
    }
    let samples = ((size as usize - payload_at) / pair) as u32;
    if samples > MAX_PAIRS {
        return None;
    }
    Some(Header {
        size,
        seq: w(4),
        rate,
        bandwidth: w(12),
        center: (((u64::from(w(28) >> 16)) << 32) | u64::from(w(16))) as f64,
        time_ns: u64::from(w(20)) | (u64::from(w(24)) << 32),
        bits,
        payload_at,
        samples,
    })
}

/// IEEE half float; inf and NaN are 0.
pub fn half(h: u16) -> f32 {
    let e = i32::from((h >> 10) & 31);
    let m = f32::from(h & 1023);
    let f = match e {
        31 => 0.0,
        0 => m * 2f32.powi(-24),
        _ => (m + 1024.0) * 2f32.powi(e - 25),
    };
    if h & 0x8000 != 0 { -f } else { f }
}

/// The samples of a packet whose header is `h` (`p` = the whole packet).
pub fn samples(h: &Header, p: &[u8], out: &mut Vec<Complex32>) {
    let d = &p[h.payload_at.min(p.len())..p.len().min(h.size as usize)];
    match h.bits {
        32 => {
            let mut c = feed::cf32_converter();
            c(d, out);
        }
        16 => out.extend(d.chunks_exact(4).map(|q| {
            Complex32::new(
                half(u16::from_le_bytes([q[0], q[1]])),
                half(u16::from_le_bytes([q[2], q[3]])),
            )
        })),
        _ => {
            let s = f32::from_le_bytes([p[HEADER], p[HEADER + 1], p[HEADER + 2], p[HEADER + 3]]);
            let k = if s.is_finite() && s != 0.0 {
                1.0 / s
            } else {
                1.0 / 128.0
            };
            out.extend(
                d.chunks_exact(2)
                    .map(|q| Complex32::new(f32::from(q[0] as i8) * k, f32::from(q[1] as i8) * k)),
            );
        }
    }
}

/// The sample types of a stream without a header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RawType {
    Cu8,
    Cs8,
    Cs16,
    Cs16Be,
    Cf32,
    Cf32Be,
}

impl RawType {
    pub fn parse(s: &str) -> Option<RawType> {
        Some(match s {
            "cu8" => RawType::Cu8,
            "cs8" => RawType::Cs8,
            "cs16" => RawType::Cs16,
            "cs16be" => RawType::Cs16Be,
            "cf32" => RawType::Cf32,
            "cf32be" => RawType::Cf32Be,
            _ => return None,
        })
    }

    pub fn bytes(self) -> usize {
        match self {
            RawType::Cu8 | RawType::Cs8 => 2,
            RawType::Cs16 | RawType::Cs16Be => 4,
            RawType::Cf32 | RawType::Cf32Be => 8,
        }
    }

    /// Whole pairs of `d` (the caller keeps the rest).
    pub fn convert(self, d: &[u8], out: &mut Vec<Complex32>) {
        let n = self.bytes();
        let f32be = |q: &[u8]| {
            let v = f32::from_be_bytes([q[0], q[1], q[2], q[3]]);
            if v.is_finite() { v } else { 0.0 }
        };
        for q in d.chunks_exact(n) {
            out.push(match self {
                RawType::Cu8 => Complex32::new(
                    (f32::from(q[0]) - 127.5) / 128.0,
                    (f32::from(q[1]) - 127.5) / 128.0,
                ),
                RawType::Cs8 => {
                    Complex32::new(f32::from(q[0] as i8) / 128.0, f32::from(q[1] as i8) / 128.0)
                }
                RawType::Cs16 => Complex32::new(
                    f32::from(i16::from_le_bytes([q[0], q[1]])) / 32768.0,
                    f32::from(i16::from_le_bytes([q[2], q[3]])) / 32768.0,
                ),
                RawType::Cs16Be => Complex32::new(
                    f32::from(i16::from_be_bytes([q[0], q[1]])) / 32768.0,
                    f32::from(i16::from_be_bytes([q[2], q[3]])) / 32768.0,
                ),
                RawType::Cf32 => {
                    let i = f32::from_le_bytes([q[0], q[1], q[2], q[3]]);
                    let qq = f32::from_le_bytes([q[4], q[5], q[6], q[7]]);
                    Complex32::new(
                        if i.is_finite() { i } else { 0.0 },
                        if qq.is_finite() { qq } else { 0.0 },
                    )
                }
                RawType::Cf32Be => Complex32::new(f32be(&q[..4]), f32be(&q[4..])),
            });
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct StreamState {
    rate: f64,
    center: f64,
    known: bool,
}

struct Shared {
    host: String,
    port: u16,
    udp: bool,
    raw: Option<(RawType, usize)>,
    state: Mutex<StreamState>,
    lost: AtomicU64,
}

fn note_header(sh: &Shared, h: &Header, last: &mut Option<u32>) -> bool {
    if let Some(l) = *last {
        let d = h.seq.wrapping_sub(l);
        if d == 0 || d > u32::MAX / 2 {
            return false; // late or twice
        }
        if d > 1 {
            sh.lost
                .fetch_add(u64::from(d - 1) * u64::from(h.samples), Ordering::Relaxed);
        }
    }
    *last = Some(h.seq);
    let mut s = lock(&sh.state);
    s.rate = f64::from(h.rate);
    s.center = h.center;
    s.known = true;
    true
}

fn tcp_session(sh: &Shared, feed: &Feed) -> std::result::Result<(), (String, bool)> {
    let mut s = net::connect(&sh.host, sh.port, net::CONNECT_TIMEOUT).map_err(|e| (e, false))?;
    let mut out = Vec::new();
    let mut streamed = false;
    if let Some((t, skip)) = sh.raw {
        let mut junk = vec![0u8; skip];
        net::read_full(&mut s, &mut junk, feed, net::STALL).map_err(|e| (e, false))?;
        let mut buf = vec![0u8; 65_536];
        let mut carry: Vec<u8> = Vec::new();
        loop {
            let n =
                net::read_some(&mut s, &mut buf, feed, net::STALL).map_err(|e| (e, streamed))?;
            carry.extend_from_slice(&buf[..n]);
            let whole = carry.len() / t.bytes() * t.bytes();
            out.clear();
            t.convert(&carry[..whole], &mut out);
            carry.drain(..whole);
            feed.push(&out);
            streamed = true;
        }
    }
    let mut last = None;
    let mut p = vec![0u8; HEADER];
    loop {
        p.resize(HEADER, 0);
        net::read_full(&mut s, &mut p, feed, net::STALL).map_err(|e| (e, streamed))?;
        let h = decode_header(&p).ok_or(("a packet header makes no sense".to_owned(), streamed))?;
        p.resize(h.size as usize, 0);
        net::read_full(&mut s, &mut p[HEADER..], feed, net::STALL).map_err(|e| (e, streamed))?;
        if note_header(sh, &h, &mut last) {
            out.clear();
            samples(&h, &p, &mut out);
            feed.push(&out);
            streamed = true;
        }
    }
}

fn udp_bind(host: &str, port: u16) -> std::result::Result<UdpSocket, String> {
    let ip: Ipv4Addr = host
        .parse()
        .map_err(|_| format!("{host} is not an IPv4 address of this computer"))?;
    let multi = ip.is_multicast();
    let s = UdpSocket::bind((if multi { Ipv4Addr::UNSPECIFIED } else { ip }, port))
        .map_err(|e| format!("cannot listen on UDP {host}:{port}: {e}"))?;
    if multi {
        s.join_multicast_v4(&ip, &Ipv4Addr::UNSPECIFIED)
            .map_err(|e| format!("cannot join the multicast group {host}: {e}"))?;
    }
    let _ = s.set_read_timeout(Some(Duration::from_millis(100)));
    Ok(s)
}

fn udp_session(
    sh: &Shared,
    feed: &Feed,
    sock: &UdpSocket,
) -> std::result::Result<(), (String, bool)> {
    let mut buf = vec![0u8; 65_536];
    let mut out = Vec::new();
    let mut last = None;
    let mut sender = None;
    let mut heard = Instant::now();
    let mut streamed = false;
    while !feed.stopping() {
        let (n, from) = match sock.recv_from(&mut buf) {
            Ok(x) => x,
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) =>
            {
                continue;
            }
            Err(e) => return Err((format!("UDP receive failed: {e}"), streamed)),
        };
        // one sender at a time; another after two silent seconds
        if sender.is_some_and(|s| s != from) && heard.elapsed() < Duration::from_secs(2) {
            continue;
        }
        if sender != Some(from) {
            last = None;
        }
        sender = Some(from);
        heard = Instant::now();
        let d = &buf[..n];
        out.clear();
        match sh.raw {
            Some((t, skip)) => t.convert(&d[skip.min(d.len())..], &mut out),
            None => {
                let Some(h) = decode_header(d).filter(|h| h.size as usize == n) else {
                    continue;
                };
                if !note_header(sh, &h, &mut last) {
                    continue;
                }
                samples(&h, d, &mut out);
            }
        }
        feed.push(&out);
        streamed = true;
    }
    Ok(())
}

/// An IQ stream as a source.
pub struct IqStreamSource {
    sh: Arc<Shared>,
    reader: Reader,
}

impl IqStreamSource {
    pub fn open(args: &Args, _rate: f64) -> Result<IqStreamSource> {
        let host_arg = args.get("host").unwrap_or("");
        let udp = args.flag_or("udp", false)? || host_arg.starts_with("udp:");
        let a2 = Args::parse(&format!(
            "host={},port={}",
            host_arg.trim_start_matches("udp:"),
            args.str_or("port", "")
        ));
        let (host, port) = a2.host_port(5000)?;
        let raw = match args.get("raw") {
            None => None,
            Some(t) => Some((
                RawType::parse(t).ok_or_else(|| {
                    Error::Format(format!(
                        "raw={t}: use cu8, cs8, cs16, cs16be, cf32 or cf32be"
                    ))
                })?,
                args.num_or("skip", 0.0)?.clamp(0.0, 65_535.0) as usize,
            )),
        };
        let rate = args.num("rate")?;
        if raw.is_some() && !rate.is_some_and(|r| (1e3..=100e6).contains(&r)) {
            return Err(Error::Format(
                "a stream without a header needs rate= (1 kHz to 100 MHz)".into(),
            ));
        }
        let sh = Arc::new(Shared {
            host: host.clone(),
            port,
            udp,
            raw,
            state: Mutex::new(StreamState {
                rate: rate.unwrap_or(0.0),
                center: args.num_or("freq", 0.0)?,
                known: raw.is_some(),
            }),
            lost: AtomicU64::new(0),
        });
        let name = format!("IQ stream {}{host}:{port}", if udp { "udp:" } else { "" });
        let feed = Feed::new(name, feed::DEFAULT_QUEUE);
        let s2 = Arc::clone(&sh);
        let sock = if udp {
            Some(udp_bind(&host, port).map_err(Error::Device)?)
        } else {
            None
        };
        let reader = Reader::spawn(
            Arc::clone(&feed),
            "onair-iqstream",
            move |feed| match sock {
                Some(s) => {
                    if let Err((e, _)) = udp_session(&s2, &feed, &s) {
                        feed.fail(e);
                    }
                }
                None => net::reconnect_loop(&feed, 5, |f| tcp_session(&s2, f)),
            },
        )?;
        // the first packet gives the rate and the frequency
        let until = Instant::now() + Duration::from_secs(5);
        while !lock(&sh.state).known {
            if let Some(why) = feed.down() {
                return Err(Error::Device(format!("{}: {why}", feed.name)));
            }
            if Instant::now() > until {
                return Err(Error::Device(format!(
                    "{}: no packet within 5 s",
                    feed.name
                )));
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        Ok(IqStreamSource { sh, reader })
    }

    /// Samples lost (sequence gaps).
    pub fn lost_samples(&self) -> u64 {
        self.sh.lost.load(Ordering::Relaxed)
    }
}

impl Source for IqStreamSource {
    fn sample_rate(&self) -> f64 {
        lock(&self.sh.state).rate
    }

    fn center_frequency(&self) -> Hz {
        lock(&self.sh.state).center
    }

    /// With a header the sender decides; without one the frequency is kept as given.
    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        let mut s = lock(&self.sh.state);
        if self.sh.raw.is_some() {
            s.center = f;
        }
        Ok(s.center)
    }

    fn set_gain(&mut self, _db: Option<f32>) -> Result<()> {
        Ok(())
    }

    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        self.reader.feed.read(out)
    }

    fn is_realtime(&self) -> bool {
        true
    }

    fn describe(&self) -> String {
        let s = *lock(&self.sh.state);
        self.reader.feed.describe(&format!(
            "{} kHz at {:.6} MHz{}",
            s.rate / 1e3,
            s.center / 1e6,
            if self.sh.udp { ", UDP" } else { "" }
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;
    use std::net::TcpListener;

    fn packet(seq: u32, bits: u32, center: u64, payload: &[u8]) -> Vec<u8> {
        let extra = if bits == 8 { 4 } else { 0 };
        let size = (HEADER + extra + payload.len()) as u32;
        let mut p = Vec::new();
        p.extend_from_slice(&size.to_le_bytes());
        p.extend_from_slice(&seq.to_le_bytes());
        p.extend_from_slice(&48_000u32.to_le_bytes());
        p.extend_from_slice(&40_000u32.to_le_bytes());
        p.extend_from_slice(&(center as u32).to_le_bytes());
        p.extend_from_slice(&123u64.to_le_bytes());
        p.extend_from_slice(&(((center >> 32) as u32) << 16).to_le_bytes());
        p.extend_from_slice(&bits.to_le_bytes());
        if bits == 8 {
            p.extend_from_slice(&64f32.to_le_bytes());
        }
        p.extend_from_slice(payload);
        p
    }

    #[test]
    fn header_and_types() {
        let p = packet(5, 16, 5_000_000_000, &[0, 0x38, 0, 0xb8]);
        let h = decode_header(&p).unwrap();
        assert_eq!(
            (h.seq, h.rate, h.center, h.samples, h.time_ns),
            (5, 48_000, 5e9, 1, 123)
        );
        let mut v = Vec::new();
        samples(&h, &p, &mut v);
        assert_eq!(v, vec![Complex32::new(0.5, -0.5)]);
        let p = packet(1, 8, 1, &[32, 0xe0]);
        let h = decode_header(&p).unwrap();
        v.clear();
        samples(&h, &p, &mut v);
        assert_eq!(v, vec![Complex32::new(0.5, -0.5)]);
        assert!(decode_header(&packet(1, 12, 1, &[])).is_none());
        assert!(decode_header(&packet(1, 32, 1, &[0; 5])).is_none());
        assert_eq!(half(0x3c00), 1.0);
        assert_eq!(half(0x7c00), 0.0);
        assert_eq!(half(0x0001), 2f32.powi(-24));
        v.clear();
        RawType::Cs16Be.convert(&[0x40, 0, 0xc0, 0, 9], &mut v);
        assert_eq!(v, vec![Complex32::new(0.5, -0.5)]);
        assert_eq!(RawType::parse("cf32be"), Some(RawType::Cf32Be));
    }

    #[test]
    fn tcp_stream_with_header() {
        let l = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = l.local_addr().unwrap().port();
        let t = std::thread::spawn(move || {
            let (mut s, _) = l.accept().unwrap();
            s.write_all(&packet(1, 16, 100_000_000, &[0, 0x38, 0, 0xb8]))
                .unwrap();
            s.write_all(&packet(3, 16, 100_000_000, &[0, 0x3c, 0, 0]))
                .unwrap();
            std::thread::sleep(Duration::from_millis(500));
        });
        let mut src =
            IqStreamSource::open(&Args::parse(&format!("127.0.0.1:{port}")), 1e6).unwrap();
        assert_eq!(src.sample_rate(), 48e3);
        assert_eq!(src.center_frequency(), 100e6);
        assert_eq!(src.set_center_frequency(1.0).unwrap(), 100e6);
        let mut buf = [Complex32::default(); 4];
        let mut got = Vec::new();
        let until = Instant::now() + Duration::from_secs(5);
        while got.len() < 2 && Instant::now() < until {
            let n = src.read(&mut buf).unwrap();
            got.extend_from_slice(&buf[..n]);
        }
        assert_eq!(
            got,
            vec![Complex32::new(0.5, -0.5), Complex32::new(1.0, 0.0)]
        );
        assert_eq!(src.lost_samples(), 1);
        drop(src);
        t.join().unwrap();
    }

    #[test]
    fn udp_raw_and_header() {
        let probe = UdpSocket::bind("127.0.0.1:0").unwrap();
        let port = probe.local_addr().unwrap().port();
        drop(probe);
        let mut src = IqStreamSource::open(
            &Args::parse(&format!(
                "host=udp:127.0.0.1:{port},raw=cs8,rate=250k,freq=433.92M"
            )),
            1e6,
        )
        .unwrap();
        assert_eq!(src.sample_rate(), 250e3);
        assert_eq!(src.set_center_frequency(434e6).unwrap(), 434e6);
        let tx = UdpSocket::bind("127.0.0.1:0").unwrap();
        tx.send_to(&[64, 192, 0], ("127.0.0.1", port)).unwrap();
        let mut buf = [Complex32::default(); 4];
        let until = Instant::now() + Duration::from_secs(5);
        let mut n = 0;
        while n == 0 && Instant::now() < until {
            n = src.read(&mut buf).unwrap();
            std::thread::sleep(Duration::from_millis(2));
        }
        assert_eq!(&buf[..n], &[Complex32::new(0.5, -0.5)]);
        drop(src);
        // with a header: the first packet sets rate and frequency
        let probe = UdpSocket::bind("127.0.0.1:0").unwrap();
        let port = probe.local_addr().unwrap().port();
        drop(probe);
        let sender = std::thread::spawn(move || {
            let tx = UdpSocket::bind("127.0.0.1:0").unwrap();
            for k in 0..20 {
                let _ = tx.send_to(
                    &packet(
                        k,
                        32,
                        7_000_000,
                        &[1f32.to_le_bytes(), 0f32.to_le_bytes()].concat(),
                    ),
                    ("127.0.0.1", port),
                );
                std::thread::sleep(Duration::from_millis(20));
            }
        });
        let src = IqStreamSource::open(&Args::parse(&format!("host=127.0.0.1:{port},udp=on")), 1e6)
            .unwrap();
        assert_eq!((src.sample_rate(), src.center_frequency()), (48e3, 7e6));
        sender.join().unwrap();
        assert!(IqStreamSource::open(&Args::parse("host=x:1,raw=cs8"), 1e6).is_err());
        assert!(IqStreamSource::open(&Args::parse("host=x:1,raw=zz,rate=1M"), 1e6).is_err());
    }
}
