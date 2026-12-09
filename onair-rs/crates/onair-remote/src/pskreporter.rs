// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! PSK Reporter reception reports (C++ `core/src/net/pskreporter.cpp`):
//! IPFIX over UDP to report.pskreporter.info:4739
//! (<https://pskreporter.info/pskdev.html>).
//!
//! The encoder, the decoder and the batcher are pure. [`PskReporter`] is a
//! [`DecodeSink`] with its own sender thread. It is off until the user turns
//! it on, because spots are public and need the user's own amateur callsign
//! and locator.

use crate::bridge::DecodeSink;
use crate::policy::Event;
use onair_core::Decode;
use std::net::UdpSocket;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

/// A datagram stays below this size.
pub const MAX_PACKET: usize = 1024;
pub const SENDER_TEMPLATE_ID: u16 = 0x9993;
pub const RECEIVER_TEMPLATE_ID: u16 = 0x9992;
/// Most spots that wait; more are dropped.
const MAX_PENDING: usize = 2000;

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Receiver {
    pub call: String,
    pub locator: String,
    pub software: String,
    pub antenna: String,
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Spot {
    /// The transmitting station.
    pub call: String,
    /// Its locator when the message has one ("" otherwise).
    pub locator: String,
    /// ADIF mode: FT8, FT4, WSPR, JT65...
    pub mode: String,
    /// RF frequency (dial + audio), Hz.
    pub freq_hz: u32,
    /// dB, -128..=127.
    pub snr: i32,
    /// Unix seconds.
    pub time: i64,
}

fn p16(o: &mut Vec<u8>, v: u16) {
    o.extend_from_slice(&v.to_be_bytes());
}
fn p32(o: &mut Vec<u8>, v: u32) {
    o.extend_from_slice(&v.to_be_bytes());
}
fn pstr(o: &mut Vec<u8>, s: &str) {
    let b = &s.as_bytes()[..s.len().min(254)];
    o.push(b.len() as u8);
    o.extend_from_slice(b);
}
fn pad4(o: &mut Vec<u8>, start: usize) {
    while !(o.len() - start).is_multiple_of(4) {
        o.push(0);
    }
}
fn set_len(o: &mut [u8], start: usize) {
    let n = (o.len() - start) as u16;
    o[start + 2..start + 4].copy_from_slice(&n.to_be_bytes());
}
/// An enterprise field specifier: 0x8000 | id, length, enterprise 30351.
fn field(o: &mut Vec<u8>, id: u16, len: u16) {
    p16(o, 0x8000 | id);
    p16(o, len);
    p32(o, 30351);
}

fn templates(o: &mut Vec<u8>) {
    let a = o.len();
    p16(o, 3);
    p16(o, 0);
    p16(o, RECEIVER_TEMPLATE_ID);
    p16(o, 4);
    p16(o, 1);
    for id in [2, 4, 8, 9] {
        field(o, id, 0xFFFF);
    }
    p16(o, 0);
    set_len(o, a);
    let b = o.len();
    p16(o, 2);
    p16(o, 0);
    p16(o, SENDER_TEMPLATE_ID);
    p16(o, 7);
    field(o, 1, 0xFFFF);
    field(o, 5, 4);
    field(o, 6, 1);
    field(o, 10, 0xFFFF);
    field(o, 11, 1);
    field(o, 3, 0xFFFF);
    p16(o, 0x96); // flowStartSeconds
    p16(o, 4);
    set_len(o, b);
}

fn sender_record(s: &Spot) -> Vec<u8> {
    let mut r = Vec::new();
    pstr(&mut r, &s.call);
    p32(&mut r, s.freq_hz);
    r.push(s.snr.clamp(-128, 127) as i8 as u8);
    pstr(&mut r, &s.mode);
    r.push(1);
    pstr(&mut r, &s.locator);
    p32(&mut r, s.time as u32);
    r
}

/// One datagram: header, the two templates (`with_templates`), the receiver
/// record and as many spots from `first` as fit in [`MAX_PACKET`]. Gives how
/// many spots went in (0: a receiver update only).
#[allow(clippy::too_many_arguments)]
pub fn encode_packet(
    o: &mut Vec<u8>,
    rx: &Receiver,
    spots: &[Spot],
    first: usize,
    now: i64,
    seq: u32,
    stream_id: u32,
    with_templates: bool,
) -> usize {
    o.clear();
    p16(o, 0x000A);
    p16(o, 0);
    p32(o, now as u32);
    p32(o, seq);
    p32(o, stream_id);
    if with_templates {
        templates(o);
    }
    let r0 = o.len();
    p16(o, RECEIVER_TEMPLATE_ID);
    p16(o, 0);
    pstr(o, &rx.call);
    pstr(o, &rx.locator);
    pstr(o, &rx.software);
    pstr(o, &rx.antenna);
    pad4(o, r0);
    set_len(o, r0);
    let mut used = 0;
    if first < spots.len() {
        let s0 = o.len();
        p16(o, SENDER_TEMPLATE_ID);
        p16(o, 0);
        for s in &spots[first..] {
            let r = sender_record(s);
            if o.len() + r.len() + 3 > MAX_PACKET {
                break;
            }
            o.extend_from_slice(&r);
            used += 1;
        }
        if used == 0 {
            o.truncate(s0);
        } else {
            pad4(o, s0);
            set_len(o, s0);
        }
    }
    let n = o.len() as u16;
    o[2..4].copy_from_slice(&n.to_be_bytes());
    used
}

/// What [`decode_packet`] reads.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Decoded {
    pub rx: Receiver,
    pub spots: Vec<Spot>,
    pub seq: u32,
    pub stream_id: u32,
    pub time: i64,
    pub has_templates: bool,
}

/// Read a datagram that [`encode_packet`] wrote (for the tests).
pub fn decode_packet(d: &[u8]) -> Option<Decoded> {
    let g16 = |p: usize| u16::from_be_bytes([d[p], d[p + 1]]) as usize;
    let g32 = |p: usize| u32::from_be_bytes([d[p], d[p + 1], d[p + 2], d[p + 3]]);
    let n = d.len();
    if n < 16 || g16(0) != 10 || g16(2) != n {
        return None;
    }
    let mut out = Decoded {
        time: i64::from(g32(4)),
        seq: g32(8),
        stream_id: g32(12),
        ..Decoded::default()
    };
    let str_at = |q: &mut usize, end: usize| -> Option<String> {
        if *q >= end {
            return None;
        }
        let l = d[*q] as usize;
        *q += 1;
        if *q + l > end {
            return None;
        }
        let s = String::from_utf8_lossy(&d[*q..*q + l]).into_owned();
        *q += l;
        Some(s)
    };
    let mut p = 16;
    while p + 4 <= n {
        let (id, len) = (g16(p), g16(p + 2));
        if len < 4 || p + len > n {
            return None;
        }
        let end = p + len;
        if id == 2 || id == 3 {
            out.has_templates = true;
        } else if id == RECEIVER_TEMPLATE_ID as usize {
            let mut q = p + 4;
            out.rx.call = str_at(&mut q, end)?;
            out.rx.locator = str_at(&mut q, end)?;
            out.rx.software = str_at(&mut q, end)?;
            out.rx.antenna = str_at(&mut q, end)?;
        } else if id == SENDER_TEMPLATE_ID as usize {
            let mut q = p + 4;
            // A record has 13 bytes or more; the rest is padding.
            while end - q >= 12 {
                let call = str_at(&mut q, end)?;
                if q + 5 > end {
                    return None;
                }
                let freq_hz = g32(q);
                q += 4;
                let snr = i32::from(d[q] as i8);
                q += 1;
                let mode = str_at(&mut q, end)?;
                if q >= end {
                    return None;
                }
                q += 1; // informationSource
                let locator = str_at(&mut q, end)?;
                if q + 4 > end {
                    return None;
                }
                let time = i64::from(g32(q));
                q += 4;
                out.spots.push(Spot {
                    call,
                    locator,
                    mode,
                    freq_hz,
                    snr,
                    time,
                });
            }
        } else {
            return None;
        }
        p = end;
    }
    (p == n).then_some(out)
}

/// 3..=12 characters of A-Z, 0-9 and '/', with a digit and a letter.
pub fn valid_callsign(c: &str) -> bool {
    (3..=12).contains(&c.len())
        && c.bytes()
            .all(|b| b.is_ascii_digit() || b.is_ascii_uppercase() || b == b'/')
        && c.bytes().any(|b| b.is_ascii_digit())
        && c.bytes().any(|b| b.is_ascii_uppercase())
}

/// A Maidenhead locator of 4, 6 or 8 characters.
pub fn valid_locator(l: &str) -> bool {
    let b = l.as_bytes();
    matches!(b.len(), 4 | 6 | 8)
        && b.iter().enumerate().all(|(i, &c)| match i {
            0 | 1 => (b'A'..=b'R').contains(&c),
            4 | 5 => c.is_ascii_alphabetic() && (b'a'..=b'x').contains(&c.to_ascii_lowercase()),
            _ => c.is_ascii_digit(),
        })
}

/// CW or PSK text: the call follows "DE " (the sender, not a station that
/// the text only names).
pub fn sends_in_text(text: &str, call: &str) -> bool {
    let k = format!("DE {call}");
    let t = text.as_bytes();
    let mut from = 0;
    while let Some(i) = text[from..].find(&k) {
        let p = from + i;
        let e = p + k.len();
        let before = p == 0 || t[p - 1] == b' ' || t[p - 1] == b'\n';
        let after = e == t.len() || matches!(t[e], b' ' | b'\n' | b'\r');
        if before && after {
            return true;
        }
        from = p + 1;
    }
    false
}

/// Collects spots: the same sender, mode and band (100 kHz cells) in the
/// dedupe time is kept once; a batch is due when full or after the interval.
#[derive(Debug, Clone)]
pub struct Batcher {
    interval: i64,
    max: usize,
    dedupe: i64,
    v: Vec<Spot>,
    seen: Vec<(String, i64)>,
    last: i64,
}

impl Default for Batcher {
    fn default() -> Self {
        Batcher::new(300, 60, 600)
    }
}

impl Batcher {
    pub fn new(interval_s: i64, max_spots: usize, dedupe_s: i64) -> Batcher {
        Batcher {
            interval: interval_s,
            max: max_spots.max(1),
            dedupe: dedupe_s,
            v: Vec::new(),
            seen: Vec::new(),
            last: 0,
        }
    }

    /// False when it is a duplicate, empty, or too many wait.
    pub fn add(&mut self, s: &Spot, now: i64) -> bool {
        if s.call.is_empty() || s.freq_hz == 0 || self.v.len() >= MAX_PENDING {
            return false;
        }
        let key = format!("{}|{}|{}", s.call, s.mode, s.freq_hz / 100_000);
        let d = self.dedupe;
        self.seen.retain(|(_, t)| now - t < d);
        if self.seen.iter().any(|(k, _)| *k == key) {
            return false;
        }
        self.seen.push((key, now));
        if self.v.is_empty() {
            self.last = now;
        }
        self.v.push(s.clone());
        true
    }

    pub fn due(&self, now: i64) -> bool {
        !self.v.is_empty() && (self.v.len() >= self.max || now - self.last >= self.interval)
    }

    /// The waiting spots; the interval starts again.
    pub fn take(&mut self, now: i64) -> Vec<Spot> {
        self.last = now;
        std::mem::take(&mut self.v)
    }

    pub fn pending(&self) -> usize {
        self.v.len()
    }
}

/// The settings.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct PskConfig {
    pub on: bool,
    pub call: String,
    pub locator: String,
    pub antenna: String,
    pub host: String,
    pub port: u16,
}

impl Default for PskConfig {
    fn default() -> Self {
        PskConfig {
            on: false,
            call: String::new(),
            locator: String::new(),
            antenna: String::new(),
            host: "report.pskreporter.info".into(),
            port: 4739,
        }
    }
}

impl PskConfig {
    fn creds_ok(&self) -> bool {
        valid_callsign(&self.call) && valid_locator(&self.locator)
    }
}

/// The state.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PskStatus {
    pub active: bool,
    pub spots_sent: u64,
    pub packets: u64,
    pub duplicates: u64,
    /// Unix seconds, 0: never.
    pub last_send: i64,
    pub state: String,
    pub last_error: String,
}

type SendFn = Box<dyn FnMut(&[u8]) -> bool + Send>;

struct Inner {
    cfg: PskConfig,
    st: PskStatus,
    bat: Batcher,
    quit: bool,
    seq: u32,
    stream_id: u32,
    with_templates: u32,
    last_templates: i64,
    sock: Option<(UdpSocket, String)>,
    test_send: Option<SendFn>,
}

fn now_s() -> i64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs() as i64)
}

impl Inner {
    fn send(&mut self, pkt: &[u8]) -> bool {
        if let Some(f) = self.test_send.as_mut() {
            return f(pkt);
        }
        let to = format!("{}:{}", self.cfg.host, self.cfg.port);
        if self.sock.as_ref().is_none_or(|(_, t)| *t != to) {
            self.sock = None;
            match UdpSocket::bind("0.0.0.0:0") {
                Ok(s) => self.sock = Some((s, to.clone())),
                Err(e) => {
                    self.st.last_error = format!("cannot open a socket: {e}");
                    return false;
                }
            }
        }
        match self.sock.as_ref().map(|(s, _)| s.send_to(pkt, to.as_str())) {
            Some(Ok(_)) => true,
            Some(Err(e)) => {
                self.st.last_error = format!("send to {to}: {e}");
                false
            }
            None => false,
        }
    }

    fn flush(&mut self, now: i64) {
        let sp = self.bat.take(now);
        if !self.cfg.creds_ok() {
            self.st.active = false;
            return;
        }
        let rx = Receiver {
            call: self.cfg.call.clone(),
            locator: self.cfg.locator.clone(),
            software: format!("OnAir {}", env!("CARGO_PKG_VERSION")),
            antenna: self.cfg.antenna.clone(),
        };
        let mut at = 0;
        let mut pkt = Vec::new();
        while at < sp.len() {
            // The first packets, then every 10 minutes.
            let tpl = self.with_templates < 3 || now - self.last_templates >= 600;
            let n = encode_packet(&mut pkt, &rx, &sp, at, now, self.seq, self.stream_id, tpl);
            if n == 0 {
                break;
            }
            if !self.send(&pkt) {
                if self.st.last_error.is_empty() {
                    self.st.last_error = "send failed".into();
                }
                self.st.active = false;
                return;
            }
            self.st.last_error.clear();
            self.st.active = true;
            self.st.packets += 1;
            self.st.spots_sent += n as u64;
            self.st.last_send = now;
            self.seq = self.seq.wrapping_add(n as u32);
            at += n;
            if tpl {
                self.with_templates += 1;
                self.last_templates = now;
            }
        }
    }
}

struct Shared {
    m: Mutex<Inner>,
    cv: Condvar,
    want: AtomicBool,
}

/// The PSK Reporter output. Add it to a bridge as a [`DecodeSink`].
pub struct PskReporter {
    sh: Arc<Shared>,
    th: Mutex<Option<JoinHandle<()>>>,
}

impl Default for PskReporter {
    fn default() -> Self {
        PskReporter::new()
    }
}

fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

/// The ADIF mode name of a decode (from its "mode" field or its mode id).
fn adif_mode(e: &Event) -> String {
    let m = e.field("mode").unwrap_or(&e.mode_id);
    let u = m.to_ascii_uppercase();
    u.split([' ', '-', '_']).next().unwrap_or("").to_owned()
}

/// The spot of a decode that names its sender ("call" field), or None.
pub fn spot_of(e: &Event) -> Option<Spot> {
    let mut call = e.field("call")?.trim().to_ascii_uppercase();
    if call.len() > 2 && call.starts_with('<') && call.ends_with('>') {
        call = call[1..call.len() - 1].to_owned();
    }
    if !valid_callsign(&call) {
        return None;
    }
    let rf = e
        .field("rf_hz")
        .and_then(|v| v.parse::<f64>().ok())
        .or_else(|| {
            let a = e.field("audio_hz")?.parse::<f64>().ok()?;
            Some(e.freq_hz + a)
        })
        .unwrap_or(e.freq_hz);
    if !(1e5..4.0e9).contains(&rf) {
        return None;
    }
    let snr = e
        .field("snr_db")
        .or_else(|| e.field("snr"))
        .and_then(|v| v.parse::<f64>().ok())
        .filter(|v| v.is_finite())
        .map_or(0, |v| v.round() as i32);
    let grid = e.field("grid").unwrap_or("");
    Some(Spot {
        call,
        locator: if valid_locator(grid) {
            grid.to_owned()
        } else {
            String::new()
        },
        mode: adif_mode(e),
        freq_hz: (rf + 0.5) as u32,
        snr,
        time: e.time as i64,
    })
}

impl PskReporter {
    pub fn new() -> PskReporter {
        let stream_id = {
            use std::hash::{BuildHasher, Hasher};
            let mut h = std::collections::hash_map::RandomState::new().build_hasher();
            h.write_i64(now_s());
            h.finish() as u32
        };
        PskReporter {
            sh: Arc::new(Shared {
                m: Mutex::new(Inner {
                    cfg: PskConfig::default(),
                    st: PskStatus::default(),
                    bat: Batcher::default(),
                    quit: false,
                    seq: 0,
                    stream_id,
                    with_templates: 0,
                    last_templates: 0,
                    sock: None,
                    test_send: None,
                }),
                cv: Condvar::new(),
                want: AtomicBool::new(false),
            }),
            th: Mutex::new(None),
        }
    }

    /// Apply the settings. The call sign is made upper case.
    pub fn configure(&self, c: &PskConfig) {
        let mut c = c.clone();
        c.call = c.call.trim().to_ascii_uppercase();
        let start;
        {
            let mut g = lock(&self.sh.m);
            g.cfg = c.clone();
            self.sh.want.store(c.on && c.creds_ok(), Ordering::Relaxed);
            if !c.on {
                g.bat.take(0);
                g.sock = None;
                g.st.active = false;
            }
            start = c.on && lock(&self.th).is_none();
            g.quit = false;
        }
        if start {
            let sh = self.sh.clone();
            *lock(&self.th) = std::thread::Builder::new()
                .name("onair-psk".into())
                .spawn(move || run(&sh))
                .ok();
        }
        self.sh.cv.notify_all();
    }

    pub fn config(&self) -> PskConfig {
        lock(&self.sh.m).cfg.clone()
    }

    pub fn status(&self) -> PskStatus {
        let g = lock(&self.sh.m);
        let mut s = g.st.clone();
        s.state = if !g.cfg.on {
            "off".into()
        } else if !valid_callsign(&g.cfg.call) {
            "needs a valid callsign".into()
        } else if !valid_locator(&g.cfg.locator) {
            "needs a valid locator (for example KO24ab)".into()
        } else {
            format!("on, {} spots waiting", g.bat.pending())
        };
        s
    }

    /// True when it collects spots.
    pub fn want(&self) -> bool {
        self.sh.want.load(Ordering::Relaxed)
    }

    /// Add a spot (when on).
    pub fn spot(&self, s: &Spot) {
        if !self.want() {
            return;
        }
        let mut g = lock(&self.sh.m);
        if !g.bat.add(s, s.time) {
            g.st.duplicates += 1;
        }
    }

    pub fn stop(&self) {
        lock(&self.sh.m).quit = true;
        self.sh.cv.notify_all();
        if let Some(t) = lock(&self.th).take() {
            let _ = t.join();
        }
        lock(&self.sh.m).sock = None;
        self.sh.want.store(false, Ordering::Relaxed);
    }

    /// For the tests: send through `f` and not the network.
    pub fn set_sender_for_test(&self, f: Option<SendFn>) {
        lock(&self.sh.m).test_send = f;
    }

    /// For the tests: send what waits now.
    pub fn flush_now(&self, now: i64) {
        lock(&self.sh.m).flush(now);
    }
}

fn run(sh: &Shared) {
    let mut g = lock(&sh.m);
    loop {
        g = sh
            .cv
            .wait_timeout(g, Duration::from_secs(2))
            .map(|(g, _)| g)
            .unwrap_or_else(|e| e.into_inner().0);
        if g.quit {
            break;
        }
        if !g.cfg.on {
            continue;
        }
        let now = now_s();
        if g.bat.due(now) {
            g.flush(now);
        }
    }
}

impl DecodeSink for PskReporter {
    fn event(&self, e: &Arc<Event>, _d: &Decode) {
        if self.want()
            && let Some(s) = spot_of(e)
        {
            self.spot(&s);
        }
    }
}

impl Drop for PskReporter {
    fn drop(&mut self) {
        self.stop();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeSet;

    fn mk(call: &str, f: u32, snr: i32, t: i64, mode: &str, loc: &str) -> Spot {
        Spot {
            call: call.into(),
            freq_hz: f,
            snr,
            time: t,
            mode: mode.into(),
            locator: loc.into(),
        }
    }

    fn rx() -> Receiver {
        Receiver {
            call: "LY1ABC".into(),
            locator: "KO24ab".into(),
            software: "OnAir 0.2.4".into(),
            antenna: "dipole".into(),
        }
    }

    // The checks of the C++ tests/net/test_pskreporter.cpp.
    #[test]
    fn encoder_against_cpp_vectors() {
        let sp = vec![
            mk("DL1XYZ", 14074500, -12, 1700000000, "FT8", "KO24"),
            mk("W1AW", 7075123, 5, 1700000001, "FT4", ""),
            mk("JA1ZZZ", 14074800, -30, 1700000002, "WSPR", "KO24"),
        ];
        let mut pkt = Vec::new();
        assert_eq!(
            encode_packet(&mut pkt, &rx(), &sp, 0, 1700000010, 7, 0xDEADBEEF, true),
            3
        );
        assert!(pkt.len() % 4 == 0 && pkt.len() < MAX_PACKET);
        assert_eq!(&pkt[..2], &[0, 0x0A]);
        assert_eq!(u16::from_be_bytes([pkt[2], pkt[3]]) as usize, pkt.len());
        assert_eq!(&pkt[16..22], &[0, 3, 0, 0x2C, 0x99, 0x92]);
        assert_eq!(pkt[23], 4);
        let s = 16 + 0x2C;
        assert!(
            pkt[s + 1] == 2
                && pkt[s + 3] == 0x3C
                && pkt[s + 4] == 0x99
                && pkt[s + 5] == 0x93
                && pkt[s + 7] == 7
        );
        let d = decode_packet(&pkt).unwrap();
        assert!(d.has_templates && d.seq == 7 && d.stream_id == 0xDEADBEEF && d.time == 1700000010);
        assert_eq!(d.rx, rx());
        assert_eq!(d.spots, sp);
        let mut p2 = Vec::new();
        encode_packet(&mut p2, &rx(), &sp, 0, 1700000010, 10, 1, false);
        assert_eq!(p2.len() + 0x2C + 0x3C, pkt.len());
        let d2 = decode_packet(&p2).unwrap();
        assert!(!d2.has_templates && d2.spots.len() == 3);
        encode_packet(&mut p2, &rx(), &[], 0, 1, 0, 1, false);
        let d3 = decode_packet(&p2).unwrap();
        assert!(d3.spots.is_empty() && d3.rx.call == "LY1ABC");
        // 300 spots over several packets, none lost.
        let big: Vec<Spot> = (0..300)
            .map(|i| {
                mk(
                    &format!("DL{}ABC", i % 10),
                    14074000 + i,
                    i as i32 % 40 - 30,
                    1700000000 + i64::from(i),
                    "FT8",
                    "JO62ab",
                )
            })
            .collect();
        let (mut at, mut pk) = (0, 0);
        while at < big.len() {
            let k = encode_packet(&mut pkt, &rx(), &big, at, 1700000100, at as u32, 5, pk == 0);
            assert!(k > 0 && pkt.len() <= MAX_PACKET);
            let d = decode_packet(&pkt).unwrap();
            assert!(d.spots.len() == k && d.spots[0].freq_hz == big[at].freq_hz);
            at += k;
            pk += 1;
        }
        assert!(pk >= 3);
        encode_packet(&mut pkt, &rx(), &sp, 0, 1, 0, 1, true);
        assert!(decode_packet(&pkt[..pkt.len() - 4]).is_none());
        assert!(decode_packet(&[]).is_none());
    }

    #[test]
    fn batcher_and_validators() {
        let mut b = Batcher::new(300, 5, 600);
        assert!(b.add(&mk("DL1XYZ", 14074500, -5, 1000, "FT8", ""), 1000));
        assert!(!b.add(&mk("DL1XYZ", 14074700, -9, 1010, "FT8", ""), 1010));
        assert!(b.add(&mk("DL1XYZ", 7075000, -9, 1010, "FT8", ""), 1010));
        assert!(b.add(&mk("DL1XYZ", 14074500, -9, 1010, "FT4", ""), 1010));
        assert!(!b.due(1100));
        assert!(b.due(1300));
        assert!(b.add(&mk("A1AAA", 14074500, 0, 1020, "FT8", ""), 1020));
        assert!(b.add(&mk("B1BBB", 14074500, 0, 1020, "FT8", ""), 1020));
        assert!(b.due(1020));
        assert_eq!(b.take(1300).len(), 5);
        assert!(b.pending() == 0 && !b.due(5000));
        assert!(!b.add(&mk("DL1XYZ", 14074500, -5, 1301, "FT8", ""), 1301));
        assert!(b.add(&mk("DL1XYZ", 14074500, -5, 1700, "FT8", ""), 1700));

        for c in ["LY1ABC", "DL1XYZ/P", "3DA0XY"] {
            assert!(valid_callsign(c), "{c}");
        }
        for c in ["ABC", "12345", "ly1abc", "LY 1ABC"] {
            assert!(!valid_callsign(c), "{c}");
        }
        for l in ["KO24", "KO24ab", "KO24ab12"] {
            assert!(valid_locator(l), "{l}");
        }
        for l in ["KO2", "ZZ24", "KO24yy", "KO24a"] {
            assert!(!valid_locator(l), "{l}");
        }
        assert!(sends_in_text("CQ CQ DE LY1ABC LY1ABC K", "LY1ABC"));
        assert!(!sends_in_text("DL1XYZ DE LY1ABC", "DL1XYZ"));
        assert!(!sends_in_text("DE LY1ABCD", "LY1ABC"));
    }

    fn ev(call: &str, dial: f64, audio: f64, snr: &str, grid: &str) -> Event {
        Event {
            kind: "ft8.decode".into(),
            time: 1700000000.0,
            mode: "FT8".into(),
            mode_id: "ft8".into(),
            freq_hz: dial,
            summary: String::new(),
            fields: vec![
                ("mode".into(), "FT8".into()),
                ("call".into(), call.into()),
                ("audio_hz".into(), format!("{audio}")),
                ("snr_db".into(), snr.into()),
                ("grid".into(), grid.into()),
            ],
            position: None,
        }
    }

    #[test]
    fn off_by_default_then_sends_through_the_test_sender() {
        let p = PskReporter::new();
        let e = Arc::new(ev("DL1XYZ", 14074000.0, 1500.0, "-5", "JO62"));
        let d = Decode::new(onair_core::ModeId("ft8"), "");
        p.event(&e, &d);
        assert!(!p.want());
        assert_eq!(p.status().state, "off");
        let mut c = PskConfig {
            on: true,
            call: "ly1abc".into(),
            locator: "KO24ab".into(),
            host: "127.0.0.1".into(),
            port: 9,
            ..PskConfig::default()
        };
        p.configure(&c);
        assert!(p.want());
        p.event(&e, &d);
        p.event(
            &Arc::new(ev("DL1XYZ", 14074000.0, 1510.0, "-5", "JO62")),
            &d,
        );
        let st = p.status();
        assert_eq!(st.duplicates, 1);
        assert!(st.state.contains("1 spots waiting"), "{}", st.state);
        let sent: Arc<Mutex<Vec<Vec<u8>>>> = Arc::default();
        let s2 = sent.clone();
        p.set_sender_for_test(Some(Box::new(move |b: &[u8]| {
            lock(&s2).push(b.to_vec());
            true
        })));
        // Five bands, three slots each: five spots.
        for (i, dial) in [3573000.0, 7074000.0, 10136000.0, 14074000.0, 21074000.0]
            .iter()
            .enumerate()
        {
            for k in 0..3 {
                p.event(
                    &Arc::new(ev(
                        &format!("DL{i}ABC"),
                        *dial,
                        1000.0 + 100.0 * f64::from(k),
                        "-10",
                        "JO62",
                    )),
                    &d,
                );
            }
        }
        p.flush_now(1700000000);
        let mut bands = BTreeSet::new();
        let mut total = 0;
        for pkt in lock(&sent).iter() {
            let d = decode_packet(pkt).unwrap();
            assert_eq!(d.rx.call, "LY1ABC");
            for s in d.spots {
                bands.insert(s.freq_hz / 1_000_000);
                total += 1;
            }
        }
        assert_eq!(total, 6, "the first spot and five bands");
        assert_eq!(
            bands.into_iter().collect::<Vec<_>>(),
            vec![3, 7, 10, 14, 21]
        );
        lock(&sent).clear();
        p.event(&Arc::new(ev("W1AW", 14074000.0, 1234.0, "-3", "FN31")), &d);
        p.flush_now(1700000400);
        let d1 = decode_packet(&lock(&sent)[0]).unwrap();
        assert!(d1.spots.len() == 1 && d1.spots[0].freq_hz == 14075234 && d1.spots[0].snr == -3);
        assert_eq!(d1.spots[0].locator, "FN31");
        c.call = "x".into();
        p.configure(&c);
        assert!(!p.want());
        p.stop();
    }

    #[test]
    fn spot_of_needs_a_valid_call() {
        assert!(spot_of(&ev("<PJ4/K1ABC>", 14074000.0, 0.0, "0", "")).is_some());
        assert!(spot_of(&ev("CQ", 14074000.0, 0.0, "0", "")).is_none());
        assert!(spot_of(&ev("LY1ABC", 1000.0, 0.0, "0", "")).is_none());
        let s = spot_of(&ev("LY1ABC", 7074000.0, 600.0, "nan", "KO24")).unwrap();
        assert!(s.freq_hz == 7074600 && s.snr == 0 && s.mode == "FT8");
    }
}
