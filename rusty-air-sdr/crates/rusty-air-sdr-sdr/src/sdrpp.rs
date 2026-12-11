// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SDR++ server client (port of the streaming part of
//! `core/src/source/source_sdrpp.cpp`): a radio served by `sdrpp --server`
//! (TCP port 5259). Packets are a 32-bit type and a 32-bit size (the header
//! included) and a body, little endian (`rusty_air_sdr_net::sdrpp`). The client sends
//! SET_COMPRESSION 0, SET_SAMPLE_TYPE, SET_FREQUENCY (f64 Hz) and START; the
//! server sends its sample rate (COMMAND SET_SAMPLERATE, f64) and BASEBAND
//! packets: u16 compression, u16 sample type, f32 scale, then I/Q pairs.
//!
//! Arguments: `host=name:port`, `format=8|16|float` (16 by default).

use crate::args::Args;
use crate::feed::{Feed, Reader, lock};
use crate::net::{self, Writer};
use rusty_air_sdr_core::{Complex32, Error, Hz, Result, Source};
use rusty_air_sdr_net::sdrpp as p;
use std::net::TcpStream;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Instant;

pub const DEFAULT_PORT: u16 = 5259;

pub mod cmd {
    pub const GET_UI: u32 = 0;
    pub const UI_ACTION: u32 = 1;
    pub const START: u32 = 2;
    pub const STOP: u32 = 3;
    pub const SET_FREQUENCY: u32 = 4;
    pub const GET_SAMPLE_RATE: u32 = 5;
    pub const SET_SAMPLE_TYPE: u32 = 6;
    pub const SET_COMPRESSION: u32 = 7;
    pub const SET_SAMPLERATE: u32 = 0x80;
    pub const DISCONNECT: u32 = 0x81;
}

/// A command packet.
pub fn command(c: u32, arg: &[u8]) -> Vec<u8> {
    let mut out = vec![0u8; 12 + arg.len()];
    let n = p::command(c, arg, &mut out);
    out.truncate(n.min(out.len()));
    out
}

/// The samples of a BASEBAND body (NaN and inf become 0).
pub fn baseband(b: &[u8], out: &mut Vec<Complex32>) {
    if b.len() < 8 {
        return;
    }
    let st = u16::from_le_bytes([b[2], b[3]]);
    let scale = f32::from_le_bytes([b[4], b[5], b[6], b[7]]);
    let d = &b[8..];
    let start = out.len();
    match st {
        2 => out.extend(d.chunks_exact(8).map(|q| {
            Complex32::new(
                f32::from_le_bytes([q[0], q[1], q[2], q[3]]),
                f32::from_le_bytes([q[4], q[5], q[6], q[7]]),
            )
        })),
        1 => {
            let m = scale / 32768.0;
            out.extend(d.chunks_exact(4).map(|q| {
                Complex32::new(
                    f32::from(i16::from_le_bytes([q[0], q[1]])) * m,
                    f32::from(i16::from_le_bytes([q[2], q[3]])) * m,
                )
            }));
        }
        0 => {
            let m = scale / 128.0;
            out.extend(
                d.chunks_exact(2)
                    .map(|q| Complex32::new(f32::from(q[0] as i8) * m, f32::from(q[1] as i8) * m)),
            );
        }
        _ => {}
    }
    for z in &mut out[start..] {
        if !(z.re.is_finite() && z.im.is_finite()) {
            *z = Complex32::default();
        }
    }
}

struct Shared {
    host: String,
    port: u16,
    sample_type: u8,
    writer: Writer,
    freq: Mutex<f64>,
    rate: AtomicU64,
    error: Mutex<String>,
}

fn connect(sh: &Shared, feed: &Feed) -> std::result::Result<TcpStream, String> {
    let mut s = net::connect(&sh.host, sh.port, net::CONNECT_TIMEOUT)?;
    // the server says its rate at once
    let t0 = Instant::now();
    let mut body = Vec::new();
    while sh.rate.load(Ordering::Relaxed) == 0 {
        if t0.elapsed() > net::CONNECT_TIMEOUT {
            return Err("sent no sample rate: not an SDR++ server".into());
        }
        let ty = read_packet(&mut s, feed, &mut body, net::CONNECT_TIMEOUT)?;
        handle(sh, ty, &body, None)?;
    }
    Ok(s)
}

fn read_packet(
    s: &mut TcpStream,
    feed: &Feed,
    body: &mut Vec<u8>,
    stall: std::time::Duration,
) -> std::result::Result<u32, String> {
    let mut h = [0u8; 8];
    net::read_full(s, &mut h, feed, stall)?;
    let (ty, n) = p::packet_header(&h).ok_or("a packet from the server makes no sense")?;
    body.resize(n as usize, 0);
    net::read_full(s, body, feed, stall)?;
    Ok(ty)
}

/// Handles one packet; samples go to `feed`.
fn handle(
    sh: &Shared,
    ty: u32,
    b: &[u8],
    feed: Option<(&Feed, &mut Vec<Complex32>)>,
) -> std::result::Result<(), String> {
    match ty {
        p::PKT_BASEBAND => {
            if let Some((f, out)) = feed {
                out.clear();
                baseband(b, out);
                f.push(out);
            }
        }
        p::PKT_COMMAND if b.len() >= 4 => {
            let c = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
            if c == cmd::SET_SAMPLERATE && b.len() >= 12 {
                let r = f64::from_le_bytes(b[4..12].try_into().unwrap_or([0; 8]));
                if r.is_finite() && r > 0.0 {
                    sh.rate.store(r.to_bits(), Ordering::Relaxed);
                }
            } else if c == cmd::DISCONNECT {
                return Err("the server serves another client".into());
            }
        }
        p::PKT_ERROR => {
            let c = b.first().copied().unwrap_or(0);
            *lock(&sh.error) = p::error_text(c).map_or_else(|| format!("error {c}"), str::to_owned);
        }
        _ => {}
    }
    Ok(())
}

fn session(
    sh: &Shared,
    feed: &Feed,
    first: Option<TcpStream>,
) -> std::result::Result<(), (String, bool)> {
    let mut s = match first {
        Some(s) => s,
        None => connect(sh, feed).map_err(|e| (e, false))?,
    };
    sh.writer
        .set(Some(s.try_clone().map_err(|e| (e.to_string(), false))?));
    let f = *lock(&sh.freq);
    let ok = sh.writer.send(&command(cmd::SET_COMPRESSION, &[0]))
        && sh
            .writer
            .send(&command(cmd::SET_SAMPLE_TYPE, &[sh.sample_type]))
        && sh
            .writer
            .send(&command(cmd::SET_FREQUENCY, &f.to_le_bytes()))
        && sh.writer.send(&command(cmd::START, &[]));
    if !ok {
        return Err(("the connection dropped".into(), false));
    }
    let mut body = Vec::new();
    let mut out = Vec::new();
    let mut streamed = false;
    loop {
        let ty = read_packet(&mut s, feed, &mut body, net::STALL).map_err(|e| (e, streamed))?;
        handle(sh, ty, &body, Some((feed, &mut out))).map_err(|e| (e, streamed))?;
        streamed |= ty == p::PKT_BASEBAND;
    }
}

/// An SDR++ server as a source.
pub struct SdrppSource {
    sh: Arc<Shared>,
    reader: Reader,
}

impl SdrppSource {
    pub fn open(args: &Args, _rate: f64) -> Result<SdrppSource> {
        let (host, port) = args.host_port(DEFAULT_PORT)?;
        let sample_type = match args.str_or("format", "16") {
            "8" => 0,
            "float" | "32" => 2,
            _ => 1,
        };
        let sh = Arc::new(Shared {
            host: host.clone(),
            port,
            sample_type,
            writer: Writer::default(),
            freq: Mutex::new(args.num_or("freq", 100e6)?),
            rate: AtomicU64::new(0),
            error: Mutex::new(String::new()),
        });
        let probe = Feed::new("probe", 1);
        let first = connect(&sh, &probe)
            .map_err(|e| Error::Device(format!("SDR++ server {host}:{port}: {e}")))?;
        let feed = Feed::new(
            format!("SDR++ server {host}:{port}"),
            crate::feed::DEFAULT_QUEUE,
        );
        let s2 = Arc::clone(&sh);
        let mut first = Some(first);
        let reader = Reader::spawn(feed, "rusty-air-sdr-sdrpp", move |feed| {
            net::reconnect_loop(&feed, 5, |f| session(&s2, f, first.take()));
            s2.writer.send(&command(cmd::STOP, &[]));
            s2.writer.close();
        })?;
        Ok(SdrppSource { sh, reader })
    }
}

impl Source for SdrppSource {
    fn sample_rate(&self) -> f64 {
        f64::from_bits(self.sh.rate.load(Ordering::Relaxed))
    }

    fn center_frequency(&self) -> Hz {
        *lock(&self.sh.freq)
    }

    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        let f = if f.is_finite() { f.max(0.0) } else { 0.0 };
        *lock(&self.sh.freq) = f;
        self.sh
            .writer
            .send(&command(cmd::SET_FREQUENCY, &f.to_le_bytes()));
        Ok(f)
    }

    /// The gain lives in the server's own menu (not driven from here).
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
        let e = lock(&self.sh.error).clone();
        self.reader.feed.describe(&format!(
            "{} Msps{}{e}",
            self.sample_rate() / 1e6,
            if e.is_empty() { "" } else { ", " }
        ))
    }
}

impl Drop for SdrppSource {
    fn drop(&mut self) {
        // the server keeps its radio running for the next client otherwise
        self.sh.writer.send(&command(cmd::STOP, &[]));
        self.reader.feed.request_stop();
        self.sh.writer.close();
        self.reader.stop();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{Read, Write};
    use std::net::TcpListener;
    use std::time::Duration;

    fn pkt(ty: u32, body: &[u8]) -> Vec<u8> {
        let mut v = ty.to_le_bytes().to_vec();
        v.extend_from_slice(&((body.len() + 8) as u32).to_le_bytes());
        v.extend_from_slice(body);
        v
    }

    fn read_cmd(s: &mut TcpStream) -> (u32, Vec<u8>) {
        let mut h = [0u8; 12];
        s.read_exact(&mut h).unwrap();
        let n = u32::from_le_bytes([h[4], h[5], h[6], h[7]]) as usize;
        let mut b = vec![0u8; n - 12];
        s.read_exact(&mut b).unwrap();
        (u32::from_le_bytes([h[8], h[9], h[10], h[11]]), b)
    }

    #[test]
    fn baseband_formats() {
        let mut v = Vec::new();
        let mut b = vec![0, 0, 1, 0];
        b.extend_from_slice(&2f32.to_le_bytes());
        b.extend_from_slice(&16384i16.to_le_bytes());
        b.extend_from_slice(&(-16384i16).to_le_bytes());
        baseband(&b, &mut v);
        assert_eq!(v, vec![Complex32::new(1.0, -1.0)]);
        v.clear();
        let mut b = vec![0, 0, 0, 0];
        b.extend_from_slice(&1f32.to_le_bytes());
        b.extend_from_slice(&[64, 0xc0]);
        baseband(&b, &mut v);
        assert_eq!(v, vec![Complex32::new(0.5, -0.5)]);
        v.clear();
        let mut b = vec![0, 0, 2, 0, 0, 0, 0, 0];
        b.extend_from_slice(&f32::NAN.to_le_bytes());
        b.extend_from_slice(&1f32.to_le_bytes());
        baseband(&b, &mut v);
        assert_eq!(v, vec![Complex32::new(0.0, 0.0)]);
        assert_eq!(command(cmd::START, &[]).len(), 12);
    }

    #[test]
    fn loopback_server() {
        let l = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = l.local_addr().unwrap().port();
        let (tx, rx) = std::sync::mpsc::channel();
        let server = std::thread::spawn(move || {
            let (mut s, _) = l.accept().unwrap();
            let mut rate = cmd::SET_SAMPLERATE.to_le_bytes().to_vec();
            rate.extend_from_slice(&2.5e6f64.to_le_bytes());
            s.write_all(&pkt(p::PKT_COMMAND, &rate)).unwrap();
            let mut cmds = Vec::new();
            for _ in 0..4 {
                cmds.push(read_cmd(&mut s));
            }
            let mut b = vec![0, 0, 1, 0];
            b.extend_from_slice(&1f32.to_le_bytes());
            b.extend_from_slice(&[0, 0x40, 0, 0xc0]);
            s.write_all(&pkt(p::PKT_BASEBAND, &b)).unwrap();
            cmds.push(read_cmd(&mut s));
            tx.send(cmds).unwrap();
            // STOP when the client goes
            let _ = read_cmd(&mut s);
        });
        let mut src =
            SdrppSource::open(&Args::parse(&format!("127.0.0.1:{port},freq=7.1M")), 1e6).unwrap();
        assert_eq!(src.sample_rate(), 2.5e6);
        let mut buf = [Complex32::default(); 4];
        let until = Instant::now() + Duration::from_secs(5);
        let mut n = 0;
        while n == 0 && Instant::now() < until {
            n = src.read(&mut buf).unwrap();
            std::thread::sleep(Duration::from_millis(2));
        }
        assert_eq!(&buf[..n], &[Complex32::new(0.5, -0.5)]);
        src.set_center_frequency(14.2e6).unwrap();
        let cmds = rx.recv_timeout(Duration::from_secs(5)).unwrap();
        assert_eq!(cmds[0], (cmd::SET_COMPRESSION, vec![0]));
        assert_eq!(cmds[1], (cmd::SET_SAMPLE_TYPE, vec![1]));
        assert_eq!(
            cmds[2],
            (cmd::SET_FREQUENCY, 7.1e6f64.to_le_bytes().to_vec())
        );
        assert_eq!(cmds[3].0, cmd::START);
        assert_eq!(
            cmds[4],
            (cmd::SET_FREQUENCY, 14.2e6f64.to_le_bytes().to_vec())
        );
        drop(src);
        server.join().unwrap();
    }
}
