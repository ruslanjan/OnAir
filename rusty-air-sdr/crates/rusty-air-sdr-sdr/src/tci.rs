// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TCI client, receive only (port of `core/src/source/source_tci.cpp`): the
//! Transceiver Control Interface of ExpertSDR3 (spec 1.9 to 2.1) over a
//! WebSocket (port 50001). Text messages hold commands `name:arg,arg;`;
//! binary messages hold stream blocks: a 64-byte header (16 little-endian
//! u32: receiver, sample rate, format, codec, crc, length, type, channels,
//! reserved) and the samples. Type 0 is IQ. Formats: 0 int16, 1 int24,
//! 2 int32, 3 float32.
//!
//! Only these commands are sent: `iq_samplerate`, `dds`, `vfo`,
//! `iq_start`, `iq_stop`, and `start` once when the server says `stop;`.
//! No transmit command is ever sent.
//!
//! Arguments: `host=name:port`, `rx=` (receiver, 0 by default).

use crate::args::Args;
use crate::feed::{Feed, Reader, lock};
use crate::net::{self, WsClient, WsMsg, WsWriter};
use rusty_air_sdr_core::{Complex32, Error, Hz, Result, Source};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Instant;

pub const DEFAULT_PORT: u16 = 50001;
pub const RATES: [f64; 4] = [48_000.0, 96_000.0, 192_000.0, 384_000.0];
pub const HEADER: usize = 64;

/// The commands of a text message: (name lower case, arguments).
pub fn parse_commands(text: &str) -> Vec<(String, Vec<String>)> {
    text.split(';')
        .map(str::trim)
        .filter(|c| !c.is_empty())
        .map(|c| match c.split_once(':') {
            Some((n, a)) => (
                n.trim().to_ascii_lowercase(),
                a.split(',').map(|x| x.trim().to_owned()).collect(),
            ),
            None => (c.to_ascii_lowercase(), Vec::new()),
        })
        .collect()
}

/// The smallest TCI rate at or above `want` (384 kHz when none is).
pub fn pick_rate(want: f64) -> f64 {
    RATES
        .iter()
        .copied()
        .find(|&r| r >= want * 0.999)
        .unwrap_or(RATES[3])
}

/// The IQ samples of a stream block for receiver `rx`; None when it is not one.
pub fn iq_block(m: &[u8], rx: u32, out: &mut Vec<Complex32>) -> Option<u32> {
    if m.len() < HEADER {
        return None;
    }
    let w = |k: usize| u32::from_le_bytes([m[4 * k], m[4 * k + 1], m[4 * k + 2], m[4 * k + 3]]);
    let (recv, rate, fmt, ty, ch) = (w(0), w(1), w(2), w(6), w(7));
    if ty != 0 || recv != rx || !(ch == 2 || ch == 0) || fmt > 3 {
        return None;
    }
    let d = &m[HEADER..];
    let bytes = [2usize, 3, 4, 4][fmt as usize];
    let v = |q: &[u8]| -> f32 {
        match fmt {
            0 => f32::from(i16::from_le_bytes([q[0], q[1]])) / 32768.0,
            1 => (i32::from_le_bytes([0, q[0], q[1], q[2]]) >> 8) as f32 / 8_388_608.0,
            2 => i32::from_le_bytes([q[0], q[1], q[2], q[3]]) as f32 / 2_147_483_648.0,
            _ => {
                let f = f32::from_le_bytes([q[0], q[1], q[2], q[3]]);
                if f.is_finite() { f } else { 0.0 }
            }
        }
    };
    out.extend(
        d.chunks_exact(2 * bytes)
            .map(|q| Complex32::new(v(&q[..bytes]), v(&q[bytes..]))),
    );
    Some(rate)
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct TciInfo {
    pub device: String,
    pub program: String,
    pub vfo_lo: f64,
    pub vfo_hi: f64,
    pub stopped: bool,
    pub ready: bool,
}

impl TciInfo {
    fn absorb(&mut self, cmds: &[(String, Vec<String>)]) {
        for (n, a) in cmds {
            let first = a.first().map(String::as_str).unwrap_or("");
            match n.as_str() {
                "ready" => self.ready = true,
                "device" => self.device = first.to_owned(),
                "protocol" => self.program = a.join(" "),
                "vfo_limits" if a.len() >= 2 => {
                    self.vfo_lo = a[0].parse().unwrap_or(0.0);
                    self.vfo_hi = a[1].parse().unwrap_or(0.0);
                }
                "stop" => self.stopped = true,
                "start" => self.stopped = false,
                _ => {}
            }
        }
    }
}

struct Shared {
    host: String,
    port: u16,
    rx: u32,
    ws: WsWriter,
    freq: Mutex<f64>,
    rate: AtomicU64,
    info: Mutex<TciInfo>,
}

fn handshake(sh: &Shared, feed: &Feed) -> std::result::Result<WsClient, String> {
    let mut ws = WsClient::connect(&sh.host, sh.port, "/", feed)?;
    let t0 = Instant::now();
    let mut info = TciInfo::default();
    while !info.ready {
        if t0.elapsed() > net::CONNECT_TIMEOUT {
            return Err("sent no ready: not a TCI server".into());
        }
        if let WsMsg::Text(t) = ws.recv(feed, net::CONNECT_TIMEOUT)? {
            info.absorb(&parse_commands(&t));
        }
    }
    *lock(&sh.info) = info;
    Ok(ws)
}

fn tune_cmds(rx: u32, hz: i64) -> [String; 2] {
    [format!("dds:{rx},{hz};"), format!("vfo:{rx},0,{hz};")]
}

fn session(
    sh: &Shared,
    feed: &Feed,
    first: Option<WsClient>,
) -> std::result::Result<(), (String, bool)> {
    let mut ws = match first {
        Some(w) => w,
        None => handshake(sh, feed).map_err(|e| (e, false))?,
    };
    sh.ws.set(ws.writer_socket());
    let rate = f64::from_bits(sh.rate.load(Ordering::Relaxed));
    let hz = lock(&sh.freq).round() as i64;
    let mut ok = sh.ws.send_text(&format!("iq_samplerate:{};", rate as u32));
    for c in tune_cmds(sh.rx, hz) {
        ok = ok && sh.ws.send_text(&c);
    }
    if lock(&sh.info).stopped {
        ok = ok && sh.ws.send_text("start;");
    }
    ok = ok && sh.ws.send_text(&format!("iq_start:{};", sh.rx));
    if !ok {
        return Err(("the connection dropped".into(), false));
    }
    let mut out = Vec::new();
    let mut streamed = false;
    loop {
        match ws.recv(feed, net::STALL).map_err(|e| (e, streamed))? {
            WsMsg::Text(t) => {
                let cmds = parse_commands(&t);
                lock(&sh.info).absorb(&cmds);
                for (n, a) in &cmds {
                    if n == "iq_samplerate"
                        && let Some(r) = a.first().and_then(|r| r.parse::<f64>().ok())
                        && r > 0.0
                        && r < 1e8
                    {
                        sh.rate.store(r.to_bits(), Ordering::Relaxed);
                    }
                }
            }
            WsMsg::Binary(m) => {
                out.clear();
                if iq_block(&m, sh.rx, &mut out).is_some() {
                    feed.push(&out);
                    streamed = true;
                }
            }
        }
    }
}

/// A TCI server as a source.
pub struct TciSource {
    sh: Arc<Shared>,
    reader: Reader,
}

impl TciSource {
    pub fn open(args: &Args, rate: f64) -> Result<TciSource> {
        let (host, port) = args.host_port(DEFAULT_PORT)?;
        let sh = Arc::new(Shared {
            host: host.clone(),
            port,
            rx: args.num_or("rx", 0.0)?.clamp(0.0, 7.0) as u32,
            ws: WsWriter::default(),
            freq: Mutex::new(args.num_or("freq", 7.1e6)?),
            rate: AtomicU64::new(pick_rate(args.num_or("rate", rate)?).to_bits()),
            info: Mutex::new(TciInfo::default()),
        });
        let probe = Feed::new("probe", 1);
        let first = handshake(&sh, &probe).map_err(|e| {
            Error::Device(format!(
                "TCI {host}:{port}: {e} (start ExpertSDR3 and switch TCI on in its settings)"
            ))
        })?;
        let dev = lock(&sh.info).device.clone();
        let feed = Feed::new(
            format!("TCI {host}:{port} {dev}").trim().to_owned(),
            1 << 20,
        );
        let s2 = Arc::clone(&sh);
        let mut first = Some(first);
        let reader = Reader::spawn(feed, "rusty-air-sdr-tci", move |feed| {
            net::reconnect_loop(&feed, 5, |f| session(&s2, f, first.take()));
            s2.ws.send_text(&format!("iq_stop:{};", s2.rx));
            s2.ws.close();
        })?;
        Ok(TciSource { sh, reader })
    }

    pub fn info(&self) -> TciInfo {
        lock(&self.sh.info).clone()
    }
}

impl Source for TciSource {
    fn sample_rate(&self) -> f64 {
        f64::from_bits(self.sh.rate.load(Ordering::Relaxed))
    }

    fn center_frequency(&self) -> Hz {
        *lock(&self.sh.freq)
    }

    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        let f = if f.is_finite() {
            f.max(0.0).round()
        } else {
            0.0
        };
        *lock(&self.sh.freq) = f;
        for c in tune_cmds(self.sh.rx, f as i64) {
            self.sh.ws.send_text(&c);
        }
        Ok(f)
    }

    /// TCI has no receive gain (the AGC stays the server's).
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
        self.reader
            .feed
            .describe(&format!("{} kHz", self.sample_rate() / 1e3))
    }
}

impl Drop for TciSource {
    fn drop(&mut self) {
        self.sh.ws.send_text(&format!("iq_stop:{};", self.sh.rx));
        self.reader.feed.request_stop();
        self.sh.ws.close();
        self.reader.stop();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::net::testws;
    use std::net::TcpListener;
    use std::time::Duration;

    fn block(rx: u32, fmt: u32, payload: &[u8]) -> Vec<u8> {
        let mut h = [0u32; 16];
        h[0] = rx;
        h[1] = 96_000;
        h[2] = fmt;
        h[7] = 2;
        let mut m: Vec<u8> = h.iter().flat_map(|w| w.to_le_bytes()).collect();
        m.extend_from_slice(payload);
        m
    }

    #[test]
    fn commands_and_blocks() {
        let c = parse_commands("Device:SunSDR2PRO; protocol:ExpertSDR3,1.9;\r\nready;");
        assert_eq!(c[0], ("device".into(), vec!["SunSDR2PRO".into()]));
        assert_eq!(c[1].1, vec!["ExpertSDR3".to_owned(), "1.9".to_owned()]);
        assert_eq!(c[2], ("ready".into(), vec![]));
        assert_eq!(pick_rate(50e3), 96e3);
        assert_eq!(pick_rate(1e6), 384e3);
        let mut v = Vec::new();
        assert_eq!(
            iq_block(&block(0, 0, &[0, 0x40, 0, 0xc0]), 0, &mut v),
            Some(96_000)
        );
        assert_eq!(v, vec![Complex32::new(0.5, -0.5)]);
        v.clear();
        iq_block(&block(0, 1, &[0, 0, 0x40, 0, 0, 0xc0]), 0, &mut v);
        assert_eq!(v, vec![Complex32::new(0.5, -0.5)]);
        v.clear();
        iq_block(&block(0, 2, &[0, 0, 0, 0x40, 0, 0, 0, 0xc0]), 0, &mut v);
        assert_eq!(v, vec![Complex32::new(0.5, -0.5)]);
        v.clear();
        iq_block(
            &block(
                0,
                3,
                &[f32::NAN.to_le_bytes(), 0.25f32.to_le_bytes()].concat(),
            ),
            0,
            &mut v,
        );
        assert_eq!(v, vec![Complex32::new(0.0, 0.25)]);
        assert_eq!(iq_block(&block(1, 0, &[0; 4]), 0, &mut v), None);
        assert_eq!(iq_block(&[0; 10], 0, &mut v), None);
    }

    #[test]
    fn loopback_tci() {
        let l = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = l.local_addr().unwrap().port();
        let (tx, rx) = std::sync::mpsc::channel();
        let server = std::thread::spawn(move || {
            let (mut s, _) = l.accept().unwrap();
            testws::accept(&mut s);
            testws::send(
                &mut s,
                1,
                b"protocol:ExpertSDR3,1.9;device:SunSDR2DX;vfo_limits:10000,500000000;stop;",
            )
            .unwrap();
            testws::send(&mut s, 1, b"ready;").unwrap();
            let mut cmds = Vec::new();
            loop {
                let c = String::from_utf8(testws::recv(&mut s).unwrap().1).unwrap();
                let done = c.starts_with("iq_start");
                cmds.push(c);
                if done {
                    break;
                }
            }
            testws::send(&mut s, 1, b"iq_samplerate:96000;").unwrap();
            testws::send(&mut s, 2, &block(0, 0, &[0, 0x40, 0, 0xc0, 0, 0x20, 0, 0])).unwrap();
            cmds.push(String::from_utf8(testws::recv(&mut s).unwrap().1).unwrap());
            cmds.push(String::from_utf8(testws::recv(&mut s).unwrap().1).unwrap());
            tx.send(cmds).unwrap();
            // iq_stop when the client goes
            let last = testws::recv(&mut s)
                .map(|m| String::from_utf8(m.1).unwrap())
                .unwrap_or_default();
            assert_eq!(last, "iq_stop:0;");
        });
        let mut t = TciSource::open(
            &Args::parse(&format!("127.0.0.1:{port},freq=14074000")),
            80e3,
        )
        .unwrap();
        assert_eq!(t.info().device, "SunSDR2DX");
        let mut buf = [Complex32::default(); 8];
        let mut got = Vec::new();
        let until = Instant::now() + Duration::from_secs(5);
        while got.len() < 2 && Instant::now() < until {
            let n = t.read(&mut buf).unwrap();
            got.extend_from_slice(&buf[..n]);
            std::thread::sleep(Duration::from_millis(2));
        }
        assert_eq!(
            got,
            vec![Complex32::new(0.5, -0.5), Complex32::new(0.25, 0.0)]
        );
        assert_eq!(t.sample_rate(), 96e3);
        t.set_center_frequency(7.074e6).unwrap();
        let cmds = rx.recv_timeout(Duration::from_secs(5)).unwrap();
        assert_eq!(
            cmds,
            vec![
                "iq_samplerate:96000;",
                "dds:0,14074000;",
                "vfo:0,0,14074000;",
                "start;",
                "iq_start:0;",
                "dds:0,7074000;",
                "vfo:0,0,7074000;"
            ]
        );
        drop(t);
        server.join().unwrap();
    }
}
