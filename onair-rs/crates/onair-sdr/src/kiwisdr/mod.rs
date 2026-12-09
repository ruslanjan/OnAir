// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! KiwiSDR client (port of `core/src/source/source_kiwisdr.cpp` and
//! `kiwisdr_proto.h`): the sound channel of a KiwiSDR in IQ mode, 12 kHz of
//! spectrum around the tuned frequency, over a WebSocket.
//!
//! Protocol facts from the public kiwiclient sources and the KiwiSDR
//! documentation (no code copied): every server message is a binary message
//! with a 3-byte tag. "MSG" carries `name=value` words (URL encoded); "SND"
//! carries flags, a sequence number, the S-meter and, in IQ mode, a 10-byte
//! GPS block and big-endian 16-bit I/Q pairs. The client sends text
//! commands ("SET ...") and a keepalive every second.
//!
//! The engine resamples the 12 kHz stream to what the mode wants.
//!
//! Arguments: `host=name:port` (8073 by default), `password=`, `passband=`
//! (half width in Hz, 5000 by default), `gain=` (manual gain in dB, else the
//! Kiwi's AGC).

use crate::args::Args;
use crate::feed::{Feed, Reader, lock};
use crate::net::{self, WsClient, WsMsg, WsWriter};
use onair_core::{Complex32, Error, Hz, Result, Source};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

pub const DEFAULT_PORT: u16 = 8073;
pub const IQ_RATE: f64 = 12_000.0;

/// SND flags.
pub const SND_STEREO: u8 = 0x08;
pub const SND_COMPRESSED: u8 = 0x10;
pub const SND_LITTLE_ENDIAN: u8 = 0x80;

pub fn url_decode(s: &str) -> String {
    let b = s.as_bytes();
    let mut out = Vec::with_capacity(b.len());
    let mut i = 0;
    while i < b.len() {
        if b[i] == b'%'
            && i + 2 < b.len()
            && let Ok(v) = u8::from_str_radix(&s[i + 1..i + 3], 16)
        {
            out.push(v);
            i += 3;
            continue;
        }
        out.push(b[i]);
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

pub fn url_encode(s: &str) -> String {
    s.bytes()
        .map(|c| {
            if c.is_ascii_alphanumeric() || b"-_.~".contains(&c) {
                (c as char).to_string()
            } else {
                format!("%{c:02X}")
            }
        })
        .collect()
}

/// The words of a MSG message; None when it is not one. At most 64 words.
pub fn parse_msg(p: &[u8]) -> Option<Vec<(String, String)>> {
    if p.len() < 4 || &p[..3] != b"MSG" {
        return None;
    }
    let text = String::from_utf8_lossy(&p[4..p.len().min(4096 + 4)]).into_owned();
    Some(
        text.split([' ', '\n', '\0'])
            .filter(|t| !t.is_empty())
            .take(64)
            .map(|t| match t.split_once('=') {
                Some((k, v)) => (k.to_owned(), url_decode(v)),
                None => (t.to_owned(), String::new()),
            })
            .collect(),
    )
}

/// A parsed SND message.
#[derive(Debug, Clone, PartialEq)]
pub struct Snd {
    pub flags: u8,
    pub seq: u32,
    pub rssi_dbm: f64,
    pub samples: Vec<Complex32>,
}

/// Parses SND; Err says why it is not usable IQ.
pub fn parse_snd(p: &[u8], swap: bool) -> std::result::Result<Snd, &'static str> {
    if p.len() < 3 || &p[..3] != b"SND" {
        return Err("not SND");
    }
    if p.len() < 10 {
        return Err("too short");
    }
    let flags = p[3];
    let seq = u32::from_le_bytes([p[4], p[5], p[6], p[7]]);
    let smeter = u16::from_be_bytes([p[8], p[9]]);
    if flags & SND_COMPRESSED != 0 {
        return Err("compressed audio");
    }
    if flags & SND_STEREO == 0 {
        return Err("audio, not IQ");
    }
    if p.len() < 20 {
        return Err("too short");
    }
    let le = flags & SND_LITTLE_ENDIAN != 0;
    let v = |q: &[u8]| -> f32 {
        let x = if le {
            i16::from_le_bytes([q[0], q[1]])
        } else {
            i16::from_be_bytes([q[0], q[1]])
        };
        f32::from(x) / 32768.0
    };
    let samples = p[20..]
        .chunks_exact(4)
        .map(|q| {
            let (i, qq) = (v(&q[..2]), v(&q[2..]));
            if swap {
                Complex32::new(qq, i)
            } else {
                Complex32::new(i, qq)
            }
        })
        .collect();
    Ok(Snd {
        flags,
        seq,
        rssi_dbm: 0.1 * f64::from(smeter) - 127.0,
        samples,
    })
}

pub fn auth_cmd(password: &str) -> String {
    format!(
        "SET auth t=kiwi p={}",
        if password.is_empty() {
            "#".to_owned()
        } else {
            url_encode(password)
        }
    )
}

pub fn tune_cmd(hz: f64, cut: i32) -> String {
    format!(
        "SET mod=iq low_cut={} high_cut={cut} freq={:.3}",
        -cut,
        hz / 1000.0
    )
}

pub fn agc_cmd(on: bool, gain_db: i32) -> String {
    format!(
        "SET agc={} hang=0 thresh=-100 slope=6 decay=1000 manGain={gain_db}",
        u8::from(on)
    )
}

/// What a refusal word means.
fn refusal(name: &str, value: &str) -> Option<String> {
    match name {
        "too_busy" => Some(format!("the KiwiSDR is full ({value} channels in use)")),
        "badp" if value != "0" => Some(match value {
            "1" => "the KiwiSDR refused the password".to_owned(),
            "5" => "the KiwiSDR does not allow more connections from this address".to_owned(),
            v => format!("the KiwiSDR refused the connection (badp={v})"),
        }),
        "down" => Some("the KiwiSDR is down for maintenance".to_owned()),
        _ => None,
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Wanted {
    freq: f64,
    gain: Option<i32>,
    cut: i32,
}

struct Shared {
    host: String,
    port: u16,
    password: String,
    swap: bool,
    ws: WsWriter,
    wanted: Mutex<Wanted>,
    rate: AtomicU64,
    rssi: AtomicU64,
}

fn send_settings(sh: &Shared) -> bool {
    let w = *lock(&sh.wanted);
    sh.ws.send_text(&tune_cmd(w.freq, w.cut))
        && sh
            .ws
            .send_text(&agc_cmd(w.gain.is_none(), w.gain.unwrap_or(50)))
}

/// Connect, authenticate, wait for sample_rate and the password answer.
fn handshake(sh: &Shared, feed: &Feed) -> std::result::Result<WsClient, String> {
    let secs = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    let mut ws = WsClient::connect(&sh.host, sh.port, &format!("/kiwi/{secs}/SND"), feed)?;
    ws.send_text(&auth_cmd(&sh.password))?;
    let t0 = Instant::now();
    let (mut rate, mut auth) = (false, false);
    while !(rate && auth) {
        if t0.elapsed() > net::CONNECT_TIMEOUT * 2 {
            return Err("did not finish the KiwiSDR hand-shake: too slow, or not a KiwiSDR".into());
        }
        let WsMsg::Binary(m) = ws.recv(feed, net::CONNECT_TIMEOUT)? else {
            continue;
        };
        for (k, v) in parse_msg(&m).unwrap_or_default() {
            if let Some(why) = refusal(&k, &v) {
                return Err(why);
            }
            match k.as_str() {
                "badp" => auth = true,
                "sample_rate" => {
                    if let Ok(r) = v.parse::<f64>()
                        && r > 1000.0
                        && r < 100_000.0
                    {
                        sh.rate.store(r.to_bits(), Ordering::Relaxed);
                    }
                    rate = true;
                }
                "audio_rate" => {
                    let r: u32 = v.parse().unwrap_or(12_000);
                    ws.send_text(&format!("SET AR OK in={r} out=44100"))?;
                }
                _ => {}
            }
        }
    }
    Ok(ws)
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
    let ok = [
        "SET ident_user=OnAir",
        "SET compression=0",
        "SET squelch=0 max=0",
        "SET genattn=0",
        "SET gen=0 mix=-1",
    ]
    .iter()
    .all(|c| sh.ws.send_text(c))
        && send_settings(sh)
        && sh.ws.send_text("SET keepalive");
    if !ok {
        return Err(("the connection dropped".into(), false));
    }
    let mut last_keep = Instant::now();
    let mut last_iq = Instant::now();
    let mut last_seq: Option<u32> = None;
    let mut streamed = false;
    loop {
        if last_keep.elapsed() >= Duration::from_secs(1) {
            if !sh.ws.send_text("SET keepalive") {
                return Err(("the connection dropped".into(), streamed));
            }
            last_keep = Instant::now();
        }
        if last_iq.elapsed() > net::STALL {
            return Err((
                "the KiwiSDR sent no IQ (it did not take SET mod=iq)".into(),
                streamed,
            ));
        }
        let m = match ws.recv(feed, net::STALL).map_err(|e| (e, streamed))? {
            WsMsg::Binary(m) => m,
            WsMsg::Text(_) => continue,
        };
        if m.starts_with(b"MSG") {
            for (k, v) in parse_msg(&m).unwrap_or_default() {
                if let Some(why) = refusal(&k, &v) {
                    return Err((why, streamed));
                }
                if k == "audio_rate" {
                    let r: u32 = v.parse().unwrap_or(12_000);
                    sh.ws.send_text(&format!("SET AR OK in={r} out=44100"));
                }
            }
            continue;
        }
        if let Ok(snd) = parse_snd(&m, sh.swap) {
            if let Some(l) = last_seq {
                let gap = snd.seq.wrapping_sub(l).wrapping_sub(1);
                if gap > 0 && gap < 1000 {
                    feed.lost.fetch_add(u64::from(gap), Ordering::Relaxed);
                }
            }
            last_seq = Some(snd.seq);
            sh.rssi.store(snd.rssi_dbm.to_bits(), Ordering::Relaxed);
            feed.push(&snd.samples);
            last_iq = Instant::now();
            streamed = true;
        }
    }
}

/// A KiwiSDR as a source.
pub struct KiwiSource {
    sh: Arc<Shared>,
    reader: Reader,
}

impl KiwiSource {
    pub fn open(args: &Args, _rate: f64) -> Result<KiwiSource> {
        let (host, port) = args.host_port(DEFAULT_PORT)?;
        let sh = Arc::new(Shared {
            host: host.clone(),
            port,
            password: args.str_or("password", "").to_owned(),
            swap: args.flag_or("swapiq", false)?,
            ws: WsWriter::default(),
            wanted: Mutex::new(Wanted {
                freq: args.num_or("freq", 10e6)?,
                gain: args.num("gain")?.map(|g| g.clamp(0.0, 120.0) as i32),
                cut: args.num_or("passband", 5000.0)?.clamp(100.0, 6000.0) as i32,
            }),
            rate: AtomicU64::new(IQ_RATE.to_bits()),
            rssi: AtomicU64::new((-127f64).to_bits()),
        });
        let probe = Feed::new("probe", 1);
        let first = handshake(&sh, &probe)
            .map_err(|e| Error::Device(format!("KiwiSDR {host}:{port}: {e}")))?;
        let feed = Feed::new(format!("KiwiSDR {host}:{port}"), 1 << 18);
        let s2 = Arc::clone(&sh);
        let mut first = Some(first);
        let reader = Reader::spawn(feed, "onair-kiwisdr", move |feed| {
            net::reconnect_loop(&feed, 5, |f| session(&s2, f, first.take()));
            s2.ws.close();
        })?;
        Ok(KiwiSource { sh, reader })
    }

    /// The S-meter of the last SND message (dBm).
    pub fn rssi_dbm(&self) -> f64 {
        f64::from_bits(self.sh.rssi.load(Ordering::Relaxed))
    }
}

impl Source for KiwiSource {
    fn sample_rate(&self) -> f64 {
        f64::from_bits(self.sh.rate.load(Ordering::Relaxed))
    }

    fn center_frequency(&self) -> Hz {
        lock(&self.sh.wanted).freq
    }

    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        let f = if f.is_finite() {
            f.clamp(0.0, 32e6)
        } else {
            0.0
        };
        lock(&self.sh.wanted).freq = f;
        let cut = lock(&self.sh.wanted).cut;
        self.sh.ws.send_text(&tune_cmd(f, cut));
        Ok(f)
    }

    fn set_gain(&mut self, db: Option<f32>) -> Result<()> {
        let g = db.map(|d| {
            if d.is_finite() {
                d.round().clamp(0.0, 120.0) as i32
            } else {
                0
            }
        });
        lock(&self.sh.wanted).gain = g;
        self.sh.ws.send_text(&agc_cmd(g.is_none(), g.unwrap_or(50)));
        Ok(())
    }

    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        self.reader.feed.read(out)
    }

    fn is_realtime(&self) -> bool {
        true
    }

    fn describe(&self) -> String {
        self.reader.feed.describe(&format!(
            "{:.0} Hz IQ, {:.0} dBm",
            self.sample_rate(),
            self.rssi_dbm()
        ))
    }
}

impl Drop for KiwiSource {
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

    fn snd(seq: u32, iq: &[(i16, i16)]) -> Vec<u8> {
        let mut m = b"SND".to_vec();
        m.push(SND_STEREO);
        m.extend_from_slice(&seq.to_le_bytes());
        m.extend_from_slice(&1070u16.to_be_bytes());
        m.extend_from_slice(&[0u8; 10]);
        for (i, q) in iq {
            m.extend_from_slice(&i.to_be_bytes());
            m.extend_from_slice(&q.to_be_bytes());
        }
        m
    }

    #[test]
    fn messages() {
        assert_eq!(url_decode("a%20b%zz%4"), "a b%zz%4");
        assert_eq!(url_encode("p w/é"), "p%20w%2F%C3%A9");
        let kv = parse_msg(b"MSG sample_rate=12001.135 name=My%20Kiwi flag").unwrap();
        assert_eq!(kv[1], ("name".into(), "My Kiwi".into()));
        assert_eq!(kv[2], ("flag".into(), String::new()));
        assert!(parse_msg(b"SND").is_none());
        let s = parse_snd(&snd(7, &[(16384, -16384)]), false).unwrap();
        assert_eq!((s.seq, s.samples[0]), (7, Complex32::new(0.5, -0.5)));
        assert!((s.rssi_dbm + 20.0).abs() < 1e-9);
        assert_eq!(
            parse_snd(&snd(7, &[(1, 2)]), true).unwrap().samples[0].re,
            2.0 / 32768.0
        );
        let mut audio = snd(1, &[]);
        audio[3] = 0;
        assert_eq!(parse_snd(&audio, false), Err("audio, not IQ"));
        assert_eq!(auth_cmd(""), "SET auth t=kiwi p=#");
        assert_eq!(
            tune_cmd(7_074_000.0, 5000),
            "SET mod=iq low_cut=-5000 high_cut=5000 freq=7074.000"
        );
        assert_eq!(
            agc_cmd(false, 40),
            "SET agc=0 hang=0 thresh=-100 slope=6 decay=1000 manGain=40"
        );
        assert!(refusal("badp", "0").is_none());
        assert!(refusal("badp", "1").unwrap().contains("password"));
    }

    #[test]
    fn loopback_kiwi() {
        let l = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = l.local_addr().unwrap().port();
        let (tx, rx) = std::sync::mpsc::channel();
        let server = std::thread::spawn(move || {
            let (mut s, _) = l.accept().unwrap();
            let path = testws::accept(&mut s);
            assert!(path.starts_with("/kiwi/") && path.ends_with("/SND"));
            let (_, auth) = testws::recv(&mut s).unwrap();
            assert_eq!(auth, b"SET auth t=kiwi p=se%20cret");
            testws::send(&mut s, 2, b"MSG audio_rate=12000 sample_rate=12001.135").unwrap();
            let (_, ar) = testws::recv(&mut s).unwrap();
            assert_eq!(ar, b"SET AR OK in=12000 out=44100");
            testws::send(&mut s, 2, b"MSG badp=0").unwrap();
            // the setup commands until the first keepalive
            let mut cmds = Vec::new();
            loop {
                let (_, c) = testws::recv(&mut s).unwrap();
                let c = String::from_utf8(c).unwrap();
                if c == "SET keepalive" {
                    break;
                }
                cmds.push(c);
            }
            testws::send(&mut s, 2, &snd(1, &[(16384, 0), (0, 16384)])).unwrap();
            testws::send(&mut s, 2, &snd(3, &[(-16384, 0)])).unwrap();
            // the retune
            loop {
                let (_, c) = testws::recv(&mut s).unwrap();
                let c = String::from_utf8(c).unwrap();
                if c.starts_with("SET mod=iq") {
                    cmds.push(c);
                    break;
                }
            }
            tx.send(cmds).unwrap();
        });
        let mut k = KiwiSource::open(
            &Args::parse(&format!(
                "host=127.0.0.1:{port},password=se cret,freq=7.074M,gain=30"
            )),
            48e3,
        )
        .unwrap();
        assert!((k.sample_rate() - 12001.135).abs() < 1e-9);
        let mut got = Vec::new();
        let mut buf = vec![Complex32::default(); 16];
        let until = Instant::now() + Duration::from_secs(5);
        while got.len() < 3 && Instant::now() < until {
            let n = k.read(&mut buf).unwrap();
            got.extend_from_slice(&buf[..n]);
            std::thread::sleep(Duration::from_millis(2));
        }
        assert_eq!(
            got,
            vec![
                Complex32::new(0.5, 0.0),
                Complex32::new(0.0, 0.5),
                Complex32::new(-0.5, 0.0)
            ]
        );
        assert_eq!(k.reader.feed.lost.load(Ordering::Relaxed), 1);
        assert!((k.rssi_dbm() + 20.0).abs() < 1e-9);
        k.set_center_frequency(10e6).unwrap();
        let cmds = rx.recv_timeout(Duration::from_secs(5)).unwrap();
        assert!(cmds.contains(&"SET ident_user=OnAir".to_owned()));
        assert!(cmds.contains(&tune_cmd(7.074e6, 5000)));
        assert!(cmds.contains(&agc_cmd(false, 30)));
        assert_eq!(cmds.last().unwrap(), &tune_cmd(10e6, 5000));
        server.join().unwrap();
    }

    #[test]
    fn busy_kiwi_is_an_error() {
        let l = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = l.local_addr().unwrap().port();
        let server = std::thread::spawn(move || {
            let (mut s, _) = l.accept().unwrap();
            testws::accept(&mut s);
            let _ = testws::recv(&mut s);
            testws::send(&mut s, 2, b"MSG too_busy=4").unwrap();
        });
        let e = KiwiSource::open(&Args::parse(&format!("127.0.0.1:{port}")), 12e3)
            .err()
            .unwrap();
        assert!(e.to_string().contains("full"), "{e}");
        server.join().unwrap();
    }
}
