// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OpenWebRX client (port of `core/src/source/source_openwebrx.cpp` and
//! `openwebrx_proto.h`). The server demodulates one channel (USB, LSB, AM or
//! narrow FM) and sends 12 kHz mono audio, plain or IMA ADPCM. The audio
//! becomes IQ as a sound card's does (analytic signal, dial at 0 Hz,
//! mirrored for LSB), so it suits narrow modes (FT8, WSPR, RTTY, SSTV).
//!
//! Protocol facts from OpenWebRX's own page (`openwebrx.js`,
//! `AudioEngine.js`): "SERVER DE CLIENT ...", `connectionproperties`,
//! `dspcontrol` start and params; the server sends JSON text (`config` with
//! `center_freq`, `samp_rate`, `audio_compression`) and binary frames whose
//! first byte is the type (2 = audio).
//!
//! Arguments: `host=name:port` (8073 by default), `mod=usb|lsb|am|nfm`.

use crate::args::Args;
use crate::audioif::{AudioIf, AudioIfConfig, AudioIqMode};
use crate::feed::{Feed, Reader, lock};
use crate::net::{self, WsClient, WsMsg, WsWriter};
use onair_core::{Complex32, Error, Hz, Result, Source};
use std::sync::{Arc, Mutex};
use std::time::Instant;

pub const DEFAULT_PORT: u16 = 8073;
pub const AUDIO_RATE: f64 = 12_000.0;
pub const FRAME_AUDIO: u8 = 2;

const STEP: [i32; 89] = [
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66,
    73, 80, 88, 97, 107, 118, 130, 143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449,
    494, 544, 598, 658, 724, 796, 876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066, 2272,
    2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630, 9493,
    10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767,
];

/// IMA ADPCM as OpenWebRX sends it: "SYNC", step index and predictor
/// (16-bit little endian each), 1001 bytes of nibbles (low nibble first), again.
#[derive(Debug, Clone, Default)]
pub struct ImaAdpcm {
    phase: u8,
    found: usize,
    idx: usize,
    left: usize,
    sync: [u8; 4],
    step_index: i32,
    predictor: i32,
}

impl ImaAdpcm {
    fn nibble(&mut self, nb: u8) -> i16 {
        const IDX: [i32; 16] = [-1, -1, -1, -1, 2, 4, 6, 8, -1, -1, -1, -1, 2, 4, 6, 8];
        let step = STEP[self.step_index as usize];
        self.step_index = (self.step_index + IDX[usize::from(nb)]).clamp(0, 88);
        let mut diff = step >> 3;
        if nb & 1 != 0 {
            diff += step >> 2;
        }
        if nb & 2 != 0 {
            diff += step >> 1;
        }
        if nb & 4 != 0 {
            diff += step;
        }
        if nb & 8 != 0 {
            diff = -diff;
        }
        self.predictor = (self.predictor + diff).clamp(-32768, 32767);
        self.predictor as i16
    }

    pub fn decode(&mut self, d: &[u8], out: &mut Vec<i16>) {
        for &b in d {
            match self.phase {
                0 => {
                    if b == b"SYNC"[self.found] {
                        self.found += 1;
                    } else {
                        self.found = usize::from(b == b'S');
                    }
                    if self.found == 4 {
                        self.idx = 0;
                        self.phase = 1;
                    }
                }
                1 => {
                    self.sync[self.idx] = b;
                    self.idx += 1;
                    if self.idx == 4 {
                        self.step_index =
                            i32::from(i16::from_le_bytes([self.sync[0], self.sync[1]]))
                                .clamp(0, 88);
                        self.predictor =
                            i32::from(i16::from_le_bytes([self.sync[2], self.sync[3]]));
                        self.left = 1001;
                        self.phase = 2;
                    }
                }
                _ => {
                    let a = self.nibble(b & 0x0f);
                    let c = self.nibble(b >> 4);
                    out.push(a);
                    out.push(c);
                    self.left -= 1;
                    if self.left == 0 {
                        self.found = 0;
                        self.phase = 0;
                    }
                }
            }
        }
    }
}

/// The number after `"key":` in a JSON text (the first match).
pub fn json_number(t: &str, key: &str) -> Option<f64> {
    let k = format!("\"{key}\"");
    let p = t.find(&k)? + k.len();
    let rest = t[p..].trim_start().strip_prefix(':')?.trim_start();
    let end = rest
        .find(|c: char| !(c.is_ascii_digit() || matches!(c, '-' | '+' | '.' | 'e' | 'E')))
        .unwrap_or(rest.len());
    rest[..end].parse().ok()
}

/// The string after `"key":` in a JSON text.
pub fn json_string(t: &str, key: &str) -> Option<String> {
    let k = format!("\"{key}\"");
    let p = t.find(&k)? + k.len();
    let rest = t[p..]
        .trim_start()
        .strip_prefix(':')?
        .trim_start()
        .strip_prefix('"')?;
    let mut v = String::new();
    let mut it = rest.chars();
    while let Some(c) = it.next() {
        match c {
            '"' => return Some(v),
            '\\' => v.push(it.next()?),
            c => v.push(c),
        }
    }
    None
}

pub fn hello_text() -> &'static str {
    "SERVER DE CLIENT client=onair type=receiver"
}

pub fn conn_props_text() -> String {
    format!(
        "{{\"type\":\"connectionproperties\",\"params\":{{\"output_rate\":{0},\"hd_output_rate\":{0}}}}}",
        AUDIO_RATE as u32
    )
}

pub fn start_text() -> &'static str {
    "{\"type\":\"dspcontrol\",\"action\":\"start\"}"
}

pub fn params_text(low: i32, high: i32, offset: i64, m: &str) -> String {
    format!(
        "{{\"type\":\"dspcontrol\",\"params\":{{\"low_cut\":{low},\"high_cut\":{high},\"offset_freq\":{offset},\"mod\":\"{m}\"}}}}"
    )
}

/// The filter edges of a demodulator.
pub fn cuts(m: &str) -> (i32, i32) {
    match m {
        "lsb" => (-3100, -100),
        "am" | "nfm" => (-4000, 4000),
        _ => (100, 3100),
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
struct ServerConfig {
    center: f64,
    samp_rate: f64,
    adpcm: bool,
}

struct Shared {
    host: String,
    port: u16,
    modulation: String,
    ws: WsWriter,
    dial: Mutex<f64>,
    server: Mutex<ServerConfig>,
    note: Mutex<String>,
}

/// The params message for the dial; a note when the dial is outside the band.
fn params_for(sh: &Shared) -> String {
    let dial = *lock(&sh.dial);
    let c = lock(&sh.server).clone();
    let half = c.samp_rate / 2.0;
    let mut rel = dial - c.center;
    let mut note = String::new();
    if c.samp_rate > 0.0 && rel.abs() > half {
        note = format!(
            "{dial:.0} Hz is outside this server's band ({:.0} to {:.0} Hz)",
            c.center - half,
            c.center + half
        );
        rel = rel.clamp(-half, half);
    }
    *lock(&sh.note) = note;
    let (lo, hi) = cuts(&sh.modulation);
    params_text(lo, hi, rel.round() as i64, &sh.modulation)
}

fn handshake(sh: &Shared, feed: &Feed) -> std::result::Result<WsClient, String> {
    let mut ws = WsClient::connect(&sh.host, sh.port, "/ws/", feed)?;
    ws.send_text(hello_text())?;
    ws.send_text(&conn_props_text())?;
    let t0 = Instant::now();
    loop {
        if t0.elapsed() > net::CONNECT_TIMEOUT * 2 {
            return Err("sent no configuration: not an OpenWebRX".into());
        }
        if let WsMsg::Text(t) = ws.recv(feed, net::CONNECT_TIMEOUT)?
            && json_string(&t, "type").as_deref() == Some("config")
            && let Some(center) = json_number(&t, "center_freq")
        {
            let mut c = lock(&sh.server);
            c.center = center;
            c.samp_rate = json_number(&t, "samp_rate").unwrap_or(c.samp_rate);
            c.adpcm = json_string(&t, "audio_compression").is_some_and(|v| v == "adpcm");
            return Ok(ws);
        }
    }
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
    if !(sh.ws.send_text(start_text()) && sh.ws.send_text(&params_for(sh))) {
        return Err(("the connection dropped".into(), false));
    }
    let mut adpcm = ImaAdpcm::default();
    let mut conv = AudioIf::default();
    let cfg = AudioIfConfig {
        mode: if sh.modulation == "lsb" {
            AudioIqMode::Lsb
        } else {
            AudioIqMode::Usb
        },
        rate: AUDIO_RATE,
        ..AudioIfConfig::default()
    };
    let mut pcm = Vec::new();
    let mut stereo = Vec::new();
    let mut out: Vec<Complex32> = Vec::new();
    let mut streamed = false;
    let mut last_audio = Instant::now();
    loop {
        if last_audio.elapsed() > net::STALL {
            return Err(("no audio from the server".into(), streamed));
        }
        match ws.recv(feed, net::STALL).map_err(|e| (e, streamed))? {
            WsMsg::Text(t) => {
                if json_string(&t, "type").as_deref() == Some("config") {
                    let mut c = lock(&sh.server);
                    if let Some(v) = json_number(&t, "center_freq") {
                        c.center = v;
                    }
                    if let Some(v) = json_number(&t, "samp_rate") {
                        c.samp_rate = v;
                    }
                    if let Some(v) = json_string(&t, "audio_compression") {
                        c.adpcm = v == "adpcm";
                    }
                }
            }
            WsMsg::Binary(m) => {
                if m.len() < 2 || m[0] != FRAME_AUDIO {
                    continue;
                }
                pcm.clear();
                if lock(&sh.server).adpcm {
                    adpcm.decode(&m[1..], &mut pcm);
                } else {
                    pcm.extend(
                        m[1..]
                            .chunks_exact(2)
                            .map(|p| i16::from_le_bytes([p[0], p[1]])),
                    );
                }
                if pcm.is_empty() {
                    continue;
                }
                stereo.clear();
                stereo.extend(pcm.iter().flat_map(|&v| {
                    let f = f32::from(v) / 32768.0;
                    [f, 0.0]
                }));
                out.clear();
                conv.process(&stereo, &cfg, &mut out);
                feed.push(&out);
                streamed = true;
                last_audio = Instant::now();
            }
        }
    }
}

/// An OpenWebRX server as a source.
pub struct OpenWebRxSource {
    sh: Arc<Shared>,
    reader: Reader,
}

impl OpenWebRxSource {
    pub fn open(args: &Args, _rate: f64) -> Result<OpenWebRxSource> {
        let (host, port) = args.host_port(DEFAULT_PORT)?;
        let m = args.str_or("mod", "usb").to_ascii_lowercase();
        let modulation = if ["usb", "lsb", "am", "nfm"].contains(&m.as_str()) {
            m
        } else {
            "usb".to_owned()
        };
        let sh = Arc::new(Shared {
            host: host.clone(),
            port,
            modulation,
            ws: WsWriter::default(),
            dial: Mutex::new(args.num_or("freq", 0.0)?),
            server: Mutex::new(ServerConfig::default()),
            note: Mutex::new(String::new()),
        });
        let probe = Feed::new("probe", 1);
        let first = handshake(&sh, &probe)
            .map_err(|e| Error::Device(format!("OpenWebRX {host}:{port}: {e}")))?;
        {
            // no dial given: the centre of the server's band
            let mut d = lock(&sh.dial);
            if *d == 0.0 {
                *d = lock(&sh.server).center;
            }
        }
        let feed = Feed::new(format!("OpenWebRX {host}:{port}"), 1 << 18);
        let s2 = Arc::clone(&sh);
        let mut first = Some(first);
        let reader = Reader::spawn(feed, "onair-openwebrx", move |feed| {
            net::reconnect_loop(&feed, 5, |f| session(&s2, f, first.take()));
            s2.ws.close();
        })?;
        Ok(OpenWebRxSource { sh, reader })
    }

    /// A note when the dial is outside the server's band (empty otherwise).
    pub fn note(&self) -> String {
        lock(&self.sh.note).clone()
    }
}

impl Source for OpenWebRxSource {
    fn sample_rate(&self) -> f64 {
        AUDIO_RATE
    }

    fn center_frequency(&self) -> Hz {
        *lock(&self.sh.dial)
    }

    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        *lock(&self.sh.dial) = if f.is_finite() { f.max(0.0) } else { 0.0 };
        self.sh.ws.send_text(&params_for(&self.sh));
        Ok(*lock(&self.sh.dial))
    }

    /// The server sets the gain; nothing to do.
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
        let n = self.note();
        let d = format!(
            "12 kHz {}{}{}",
            self.sh.modulation.to_ascii_uppercase(),
            if n.is_empty() { "" } else { ", " },
            n
        );
        self.reader.feed.describe(&d)
    }
}

impl Drop for OpenWebRxSource {
    fn drop(&mut self) {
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

    /// An IMA ADPCM encoder (for the test only).
    fn encode(x: &[i16]) -> Vec<u8> {
        const IDX: [i32; 16] = [-1, -1, -1, -1, 2, 4, 6, 8, -1, -1, -1, -1, 2, 4, 6, 8];
        let (mut pred, mut si) = (0i32, 0i32);
        let mut out = b"SYNC".to_vec();
        out.extend_from_slice(&0i16.to_le_bytes());
        out.extend_from_slice(&0i16.to_le_bytes());
        let mut nib = Vec::new();
        for &s in x {
            let step = STEP[si as usize];
            let mut d = i32::from(s) - pred;
            let mut nb = 0u8;
            if d < 0 {
                nb = 8;
                d = -d;
            }
            let mut diff = step >> 3;
            if d >= step {
                nb |= 4;
                d -= step;
                diff += step;
            }
            if d >= step >> 1 {
                nb |= 2;
                d -= step >> 1;
                diff += step >> 1;
            }
            if d >= step >> 2 {
                nb |= 1;
                diff += step >> 2;
            }
            pred = (pred + if nb & 8 != 0 { -diff } else { diff }).clamp(-32768, 32767);
            si = (si + IDX[usize::from(nb)]).clamp(0, 88);
            nib.push(nb);
        }
        nib.resize(2002, 0);
        out.extend(nib.chunks(2).map(|p| p[0] | (p[1] << 4)));
        out
    }

    #[test]
    fn adpcm_and_json() {
        let x: Vec<i16> = (0..2002)
            .map(|n| (8000.0 * (n as f64 * 0.05).sin()) as i16)
            .collect();
        let enc = encode(&x);
        let mut d = ImaAdpcm::default();
        let mut out = Vec::new();
        // junk before the sync word, and pieces
        d.decode(b"xxS", &mut out);
        for ch in enc.chunks(333) {
            d.decode(ch, &mut out);
        }
        assert_eq!(out.len(), 2002);
        let err = x
            .iter()
            .zip(&out)
            .skip(50)
            .map(|(a, b)| (i32::from(*a) - i32::from(*b)).abs())
            .max()
            .unwrap();
        assert!(err < 600, "{err}");
        let t = r#"{"type":"config","value":{"center_freq": 14100000,"samp_rate":2400000,"audio_compression":"adpcm","n":"a\"b"}}"#;
        assert_eq!(json_number(t, "center_freq"), Some(14.1e6));
        assert_eq!(
            json_string(t, "audio_compression").as_deref(),
            Some("adpcm")
        );
        assert_eq!(json_string(t, "n").as_deref(), Some("a\"b"));
        assert_eq!(json_number(t, "type"), None);
        assert_eq!(
            params_text(100, 3100, -5, "usb"),
            r#"{"type":"dspcontrol","params":{"low_cut":100,"high_cut":3100,"offset_freq":-5,"mod":"usb"}}"#
        );
    }

    #[test]
    fn loopback_openwebrx() {
        let l = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = l.local_addr().unwrap().port();
        let (tx, rx) = std::sync::mpsc::channel();
        let server = std::thread::spawn(move || {
            let (mut s, _) = l.accept().unwrap();
            assert_eq!(testws::accept(&mut s), "/ws/");
            assert_eq!(testws::recv(&mut s).unwrap().1, hello_text().as_bytes());
            assert_eq!(
                testws::recv(&mut s).unwrap().1,
                conn_props_text().as_bytes()
            );
            testws::send(&mut s, 1, b"CLIENT DE SERVER server=openwebrx version=1.2").unwrap();
            testws::send(&mut s, 1, br#"{"type":"config","value":{"center_freq":14100000,"samp_rate":2400000,"audio_compression":"none"}}"#).unwrap();
            assert_eq!(testws::recv(&mut s).unwrap().1, start_text().as_bytes());
            let p = String::from_utf8(testws::recv(&mut s).unwrap().1).unwrap();
            // a 1500 Hz tone, plain 16-bit audio
            let mut f = vec![FRAME_AUDIO];
            for n in 0..6000 {
                let v = (12000.0
                    * (2.0 * std::f64::consts::PI * 1500.0 * n as f64 / AUDIO_RATE).cos())
                    as i16;
                f.extend_from_slice(&v.to_le_bytes());
            }
            testws::send(&mut s, 2, &f).unwrap();
            let p2 = String::from_utf8(testws::recv(&mut s).unwrap().1).unwrap();
            tx.send((p, p2)).unwrap();
        });
        let mut o = OpenWebRxSource::open(
            &Args::parse(&format!("127.0.0.1:{port},freq=14.074M")),
            48e3,
        )
        .unwrap();
        let mut got = Vec::new();
        let mut buf = vec![Complex32::default(); 1024];
        let until = Instant::now() + Duration::from_secs(5);
        while got.len() < 6000 && Instant::now() < until {
            let n = o.read(&mut buf).unwrap();
            got.extend_from_slice(&buf[..n]);
            std::thread::sleep(Duration::from_millis(2));
        }
        assert_eq!(got.len(), 6000);
        let mut acc = Complex32::default();
        for w in got[500..].windows(2) {
            acc += w[1] * w[0].conj();
        }
        let f = f64::from(acc.im.atan2(acc.re)) / (2.0 * std::f64::consts::PI) * AUDIO_RATE;
        assert!((f - 1500.0).abs() < 1.0, "{f}");
        o.set_center_frequency(20e6).unwrap();
        assert!(o.note().contains("outside"));
        let (p, p2) = rx.recv_timeout(Duration::from_secs(5)).unwrap();
        assert_eq!(p, params_text(100, 3100, -26_000, "usb"));
        assert_eq!(p2, params_text(100, 3100, 1_200_000, "usb"));
        server.join().unwrap();
    }
}
