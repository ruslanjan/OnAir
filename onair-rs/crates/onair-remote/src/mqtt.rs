// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! MQTT 3.1.1 output (C++ `core/src/integrations/mqtt.cpp` and
//! `integrations.cpp`): each decoded message is published as a JSON object
//! to a topic made from a template (`onair/{family}/{sub}/{ident}`).
//!
//! The packet codec is here (no MQTT crate: the async ones need a runtime);
//! the client runs on its own thread with a bounded queue. Off by default;
//! nothing connects until the user gives a broker and turns it on.

use crate::bridge::DecodeSink;
use crate::policy::{Event, json_num, json_string};
use crossbeam_channel::{Receiver, Sender, bounded};
use onair_core::Decode;
use std::io::{Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

pub const CONNECT: u8 = 1;
pub const CONNACK: u8 = 2;
pub const PUBLISH: u8 = 3;
pub const PUBACK: u8 = 4;
pub const SUBSCRIBE: u8 = 8;
pub const PINGREQ: u8 = 12;
pub const PINGRESP: u8 = 13;
pub const DISCONNECT: u8 = 14;

/// Append an MQTT variable-length integer.
pub fn put_var_int(out: &mut Vec<u8>, mut v: u32) {
    loop {
        let mut b = (v & 0x7f) as u8;
        v >>= 7;
        if v != 0 {
            b |= 0x80;
        }
        out.push(b);
        if v == 0 {
            break;
        }
    }
}

/// Read a variable-length integer: Some((value, bytes)) ; Ok(None) when more
/// bytes are needed; Err when longer than 4 bytes.
#[allow(clippy::result_unit_err)]
pub fn get_var_int(p: &[u8]) -> Result<Option<(u32, usize)>, ()> {
    let mut v = 0u32;
    for i in 0..4 {
        let Some(&b) = p.get(i) else {
            return Ok(None);
        };
        v |= u32::from(b & 0x7f) << (7 * i);
        if b & 0x80 == 0 {
            return Ok(Some((v, i + 1)));
        }
    }
    Err(())
}

/// One packet: type, flags, body.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Packet {
    pub kind: u8,
    pub flags: u8,
    pub body: Vec<u8>,
}

/// The first packet of `buf`: Ok(Some((packet, bytes used))), Ok(None) when
/// more bytes are needed, Err for a bad packet.
#[allow(clippy::result_unit_err)]
pub fn parse_packet(buf: &[u8]) -> Result<Option<(Packet, usize)>, ()> {
    if buf.len() < 2 {
        return Ok(None);
    }
    let kind = buf[0] >> 4;
    let Some((len, k)) = get_var_int(&buf[1..])? else {
        return Ok(None);
    };
    if kind == 0 || kind == 15 {
        return Err(());
    }
    let total = 1 + k + len as usize;
    if buf.len() < total {
        return Ok(None);
    }
    Ok(Some((
        Packet {
            kind,
            flags: buf[0] & 0x0f,
            body: buf[1 + k..total].to_vec(),
        },
        total,
    )))
}

fn put_str(o: &mut Vec<u8>, s: &[u8]) {
    let n = s.len().min(65535);
    o.extend_from_slice(&(n as u16).to_be_bytes());
    o.extend_from_slice(&s[..n]);
}

fn get_str(b: &[u8], pos: &mut usize) -> Option<Vec<u8>> {
    let n = usize::from(u16::from_be_bytes([*b.get(*pos)?, *b.get(*pos + 1)?]));
    *pos += 2;
    let s = b.get(*pos..*pos + n)?.to_vec();
    *pos += n;
    Some(s)
}

/// A whole packet.
pub fn frame(kind: u8, flags: u8, body: &[u8]) -> Vec<u8> {
    let mut o = vec![(kind << 4) | (flags & 0x0f)];
    put_var_int(&mut o, body.len() as u32);
    o.extend_from_slice(body);
    o
}

/// The CONNECT options.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct ConnectOpts {
    pub client_id: String,
    pub user: String,
    pub password: String,
    pub keep_alive: u16,
    pub clean_session: bool,
    pub will_topic: String,
    pub will_payload: String,
    pub will_retain: bool,
}

pub fn encode_connect(o: &ConnectOpts) -> Vec<u8> {
    let mut b = Vec::new();
    put_str(&mut b, b"MQTT");
    b.push(4);
    let mut fl = 0u8;
    if o.clean_session {
        fl |= 0x02;
    }
    if !o.will_topic.is_empty() {
        fl |= 0x04;
        if o.will_retain {
            fl |= 0x20;
        }
    }
    if !o.user.is_empty() {
        fl |= 0x80;
        if !o.password.is_empty() {
            fl |= 0x40;
        }
    }
    b.push(fl);
    b.extend_from_slice(&o.keep_alive.to_be_bytes());
    put_str(&mut b, o.client_id.as_bytes());
    if !o.will_topic.is_empty() {
        put_str(&mut b, o.will_topic.as_bytes());
        put_str(&mut b, o.will_payload.as_bytes());
    }
    if !o.user.is_empty() {
        put_str(&mut b, o.user.as_bytes());
        if !o.password.is_empty() {
            put_str(&mut b, o.password.as_bytes());
        }
    }
    frame(CONNECT, 0, &b)
}

/// The options of a CONNECT body (a fake broker reads it).
pub fn decode_connect(b: &[u8]) -> Option<ConnectOpts> {
    let mut pos = 0;
    if get_str(b, &mut pos)? != b"MQTT" || *b.get(pos)? != 4 {
        return None;
    }
    let fl = *b.get(pos + 1)?;
    let keep_alive = u16::from_be_bytes([*b.get(pos + 2)?, *b.get(pos + 3)?]);
    pos += 4;
    let s = |v: Vec<u8>| String::from_utf8_lossy(&v).into_owned();
    let mut o = ConnectOpts {
        client_id: s(get_str(b, &mut pos)?),
        keep_alive,
        clean_session: fl & 0x02 != 0,
        will_retain: fl & 0x20 != 0,
        ..ConnectOpts::default()
    };
    if fl & 0x04 != 0 {
        o.will_topic = s(get_str(b, &mut pos)?);
        o.will_payload = s(get_str(b, &mut pos)?);
    }
    if fl & 0x80 != 0 {
        o.user = s(get_str(b, &mut pos)?);
    }
    if fl & 0x40 != 0 {
        o.password = s(get_str(b, &mut pos)?);
    }
    (pos == b.len()).then_some(o)
}

/// A PUBLISH packet (`pid` is used with QoS 1).
pub fn encode_publish(topic: &str, payload: &[u8], qos: u8, retain: bool, pid: u16) -> Vec<u8> {
    let mut b = Vec::with_capacity(topic.len() + payload.len() + 4);
    put_str(&mut b, topic.as_bytes());
    if qos > 0 {
        b.extend_from_slice(&pid.to_be_bytes());
    }
    b.extend_from_slice(payload);
    frame(PUBLISH, (qos.min(1) << 1) | u8::from(retain), &b)
}

/// (topic, packet id, payload) of a PUBLISH packet.
pub fn decode_publish(p: &Packet) -> Option<(String, u16, Vec<u8>)> {
    let mut pos = 0;
    let topic = String::from_utf8(get_str(&p.body, &mut pos)?).ok()?;
    let qos = (p.flags >> 1) & 3;
    let mut pid = 0;
    if qos > 0 {
        pid = u16::from_be_bytes([*p.body.get(pos)?, *p.body.get(pos + 1)?]);
        pos += 2;
    }
    Some((topic, pid, p.body[pos..].to_vec()))
}

/// True for a topic name a client may publish to.
pub fn topic_name_valid(t: &str) -> bool {
    !t.is_empty() && t.len() <= 65535 && !t.contains(['+', '#', '\0'])
}

// ---------------------------------------------------------------- topics and payloads

/// Why a topic template is not valid ("" when it is).
pub fn check_topic_template(tpl: &str) -> String {
    if tpl.trim().is_empty() {
        return "the topic is empty".into();
    }
    if tpl.len() > 300 {
        return "the topic is too long".into();
    }
    if tpl.starts_with('/') {
        return "the topic must not start with /".into();
    }
    if tpl
        .chars()
        .any(|c| c == '+' || c == '#' || (c as u32) < 0x20)
    {
        return "the topic has a character a topic cannot have (+ # or a control character)".into();
    }
    let mut rest = tpl;
    while let Some(i) = rest.find(['{', '}']) {
        if rest.as_bytes()[i] == b'}' {
            return "a } without a {".into();
        }
        let Some(e) = rest[i..].find('}') else {
            return "a { without a }".into();
        };
        let name = &rest[i + 1..i + e];
        let ok = matches!(
            name,
            "family" | "type" | "sub" | "mode" | "ident" | "freq_mhz"
        ) || (name.len() > 6 && name.starts_with("field:"));
        if !ok {
            return format!("unknown placeholder {{{name}}}");
        }
        rest = &rest[i + e + 1..];
    }
    String::new()
}

/// One topic level made safe: no `/`, `+`, `#`, spaces or control characters.
fn level(v: &str) -> String {
    let mut o = String::new();
    for c in v.chars() {
        o.push(
            if matches!(c, '/' | '+' | '#' | ' ') || (c as u32) < 0x20 || c == '\u{7f}' {
                '_'
            } else {
                c
            },
        );
        if o.len() >= 120 {
            break;
        }
    }
    if o.is_empty() { "_".into() } else { o }
}

fn num_text(v: f64) -> String {
    let s = format!("{v:.6}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s.is_empty() { "0".into() } else { s.into() }
}

/// The topic of a message from a template.
pub fn expand_topic(tpl: &str, e: &Event) -> String {
    let (family, sub) = e.kind.split_once('.').unwrap_or((&e.kind, &e.kind));
    let mut out = String::new();
    let mut rest = tpl;
    while let Some(i) = rest.find('{') {
        out.push_str(&rest[..i]);
        let Some(end) = rest[i..].find('}') else {
            out.push_str(&rest[i..]);
            return out;
        };
        let name = &rest[i + 1..i + end];
        let v = match name {
            "family" => family.to_owned(),
            "type" => e.kind.clone(),
            "sub" => sub.to_owned(),
            "mode" => e.mode.clone(),
            "ident" => e.ident(),
            "freq_mhz" if e.freq_hz > 0.0 => num_text(e.freq_hz / 1e6),
            n if n.starts_with("field:") => e.field(&n[6..]).unwrap_or("").to_owned(),
            _ => String::new(),
        };
        out += &level(&v);
        rest = &rest[i + end + 1..];
    }
    out.push_str(rest);
    out
}

/// The JSON payload of a message.
pub fn event_json(e: &Event) -> String {
    let mut f: Vec<String> = vec![format!("\"summary\":{}", json_string(&e.summary))];
    for (k, v) in &e.fields {
        f.push(format!("{}:{}", json_string(k), json_string(v)));
    }
    if let Some((lat, lon)) = e.position {
        f.push(format!(
            "\"lat\":{},\"lon\":{}",
            json_num(lat),
            json_num(lon)
        ));
    }
    format!(
        "{{\"source\":\"OnAir\",\"type\":{},\"mode\":{},\"freq_hz\":{},\"time\":{},\"ident\":{},\"fields\":{{{}}}}}",
        json_string(&e.kind),
        json_string(&e.mode),
        json_num(e.freq_hz),
        crate::policy::json_time(e.time),
        json_string(&e.ident()),
        f.join(",")
    )
}

// ---------------------------------------------------------------- the client

/// The MQTT settings.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct MqttConfig {
    pub on: bool,
    /// "host" or "host:port" (1883 when no port).
    pub broker: String,
    pub user: String,
    pub password: String,
    /// Empty: "onair-<random>".
    pub client_id: String,
    pub topic: String,
    pub retain: bool,
    /// 0 or 1.
    pub qos: u8,
    /// Most messages a second (0: no limit); more are dropped.
    pub max_per_second: u32,
}

impl Default for MqttConfig {
    fn default() -> Self {
        MqttConfig {
            on: false,
            broker: String::new(),
            user: String::new(),
            password: String::new(),
            client_id: String::new(),
            topic: "onair/{family}/{sub}/{ident}".into(),
            retain: false,
            qos: 0,
            max_per_second: 100,
        }
    }
}

struct Worker {
    tx: Sender<Arc<Event>>,
    quit: Arc<AtomicBool>,
    th: Option<JoinHandle<()>>,
}

/// The MQTT output. Add it to a bridge as a [`DecodeSink`].
#[derive(Default)]
pub struct Mqtt {
    w: Mutex<Option<Worker>>,
    state: Arc<Mutex<String>>,
    sent: Arc<AtomicU64>,
    dropped: AtomicU64,
}

impl DecodeSink for Mqtt {
    fn event(&self, e: &Arc<Event>, _d: &Decode) {
        let w = self.w.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(w) = w.as_ref()
            && w.tx.try_send(e.clone()).is_err()
        {
            self.dropped.fetch_add(1, Ordering::Relaxed);
        }
    }
}

impl Mqtt {
    pub fn new() -> Mqtt {
        Mqtt::default()
    }

    /// Apply the settings: (re)connect or stop. Err when they are not valid.
    pub fn configure(&self, c: &MqttConfig) -> Result<(), String> {
        self.stop();
        if !c.on {
            *self.state.lock().unwrap_or_else(|e| e.into_inner()) = "off".into();
            return Ok(());
        }
        let p = check_topic_template(&c.topic);
        if !p.is_empty() {
            *self.state.lock().unwrap_or_else(|e| e.into_inner()) = p.clone();
            return Err(p);
        }
        if c.broker.trim().is_empty() {
            return Err("give the broker's address".into());
        }
        let (tx, rx) = bounded(1024);
        let quit = Arc::new(AtomicBool::new(false));
        let (q, st, se, cfg) = (
            quit.clone(),
            self.state.clone(),
            self.sent.clone(),
            c.clone(),
        );
        let th = std::thread::Builder::new()
            .name("onair-mqtt".into())
            .spawn(move || client_loop(&cfg, &rx, &q, &st, &se))
            .ok();
        *self.w.lock().unwrap_or_else(|e| e.into_inner()) = Some(Worker { tx, quit, th });
        Ok(())
    }

    pub fn stop(&self) {
        if let Some(mut w) = self.w.lock().unwrap_or_else(|e| e.into_inner()).take() {
            w.quit.store(true, Ordering::Release);
            if let Some(t) = w.th.take() {
                let _ = t.join();
            }
        }
    }

    pub fn state(&self) -> String {
        self.state.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }

    pub fn sent(&self) -> u64 {
        self.sent.load(Ordering::Relaxed)
    }

    pub fn dropped(&self) -> u64 {
        self.dropped.load(Ordering::Relaxed)
    }
}

impl Drop for Mqtt {
    fn drop(&mut self) {
        self.stop();
    }
}

fn read_packet(
    s: &mut TcpStream,
    buf: &mut Vec<u8>,
    until: Instant,
    quit: &AtomicBool,
) -> Option<Packet> {
    let mut b = [0u8; 2048];
    loop {
        if let Ok(Some((p, n))) = parse_packet(buf) {
            buf.drain(..n);
            return Some(p);
        }
        if parse_packet(buf).is_err() || Instant::now() > until || quit.load(Ordering::Relaxed) {
            return None;
        }
        match s.read(&mut b) {
            Ok(0) => return None,
            Ok(n) => buf.extend_from_slice(&b[..n]),
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) => {}
            Err(_) => return None,
        }
    }
}

fn client_loop(
    c: &MqttConfig,
    rx: &Receiver<Arc<Event>>,
    quit: &AtomicBool,
    state: &Mutex<String>,
    sent: &AtomicU64,
) {
    let set = |s: String| *state.lock().unwrap_or_else(|e| e.into_inner()) = s;
    let broker = if c.broker.contains(':') {
        c.broker.trim().to_owned()
    } else {
        format!("{}:1883", c.broker.trim())
    };
    let client_id = if c.client_id.is_empty() {
        format!("onair-{}", &crate::policy::new_token()[..8])
    } else {
        c.client_id.clone()
    };
    let mut retry = Instant::now();
    let mut pid: u16 = 0;
    while !quit.load(Ordering::Relaxed) {
        if Instant::now() < retry {
            std::thread::sleep(Duration::from_millis(50));
            continue;
        }
        retry = Instant::now() + Duration::from_secs(30);
        set(format!("connecting to {broker}"));
        let addr = broker.to_socket_addrs().ok().and_then(|mut a| a.next());
        let Some(mut s) =
            addr.and_then(|a| TcpStream::connect_timeout(&a, Duration::from_secs(10)).ok())
        else {
            set(format!("cannot connect to {broker}; retry in 30 s"));
            continue;
        };
        let _ = s.set_read_timeout(Some(Duration::from_millis(50)));
        let _ = s.set_write_timeout(Some(Duration::from_secs(5)));
        let opts = ConnectOpts {
            client_id: client_id.clone(),
            user: c.user.clone(),
            password: c.password.clone(),
            keep_alive: 60,
            clean_session: true,
            ..ConnectOpts::default()
        };
        if s.write_all(&encode_connect(&opts)).is_err() {
            continue;
        }
        let mut buf = Vec::new();
        match read_packet(
            &mut s,
            &mut buf,
            Instant::now() + Duration::from_secs(10),
            quit,
        ) {
            Some(p) if p.kind == CONNACK && p.body.len() == 2 && p.body[1] == 0 => {}
            Some(p) if p.kind == CONNACK && p.body.len() == 2 => {
                set(format!(
                    "the broker refused the connection (code {}); retry in 30 s",
                    p.body[1]
                ));
                continue;
            }
            _ => {
                set(format!("no answer from {broker}; retry in 30 s"));
                continue;
            }
        }
        set(format!("connected to {broker}"));
        let mut last_out = Instant::now();
        let mut window = (Instant::now(), 0u32);
        let mut ok = true;
        while ok && !quit.load(Ordering::Relaxed) {
            match rx.recv_timeout(Duration::from_millis(50)) {
                Ok(e) => {
                    if window.0.elapsed() >= Duration::from_secs(1) {
                        window = (Instant::now(), 0);
                    }
                    window.1 += 1;
                    if c.max_per_second > 0 && window.1 > c.max_per_second {
                        continue;
                    }
                    let topic = expand_topic(&c.topic, &e);
                    if !topic_name_valid(&topic) {
                        continue;
                    }
                    pid = pid.wrapping_add(1).max(1);
                    ok = s
                        .write_all(&encode_publish(
                            &topic,
                            event_json(&e).as_bytes(),
                            c.qos,
                            c.retain,
                            pid,
                        ))
                        .is_ok();
                    if ok {
                        sent.fetch_add(1, Ordering::Relaxed);
                        last_out = Instant::now();
                    }
                }
                Err(crossbeam_channel::RecvTimeoutError::Disconnected) => return,
                Err(_) => {}
            }
            if last_out.elapsed() > Duration::from_secs(30) {
                ok = s.write_all(&frame(PINGREQ, 0, &[])).is_ok();
                last_out = Instant::now();
            }
            // drain what the broker sends (PUBACK, PINGRESP); a close ends it
            let mut b = [0u8; 512];
            match s.read(&mut b) {
                Ok(0) => ok = false,
                Ok(n) => {
                    buf.extend_from_slice(&b[..n]);
                    while let Ok(Some((_, n))) = parse_packet(&buf) {
                        buf.drain(..n);
                    }
                    if buf.len() > 1 << 16 {
                        buf.clear();
                    }
                }
                Err(e)
                    if matches!(
                        e.kind(),
                        std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                    ) => {}
                Err(_) => ok = false,
            }
        }
        if quit.load(Ordering::Relaxed) {
            let _ = s.write_all(&frame(DISCONNECT, 0, &[]));
            return;
        }
        set(format!("lost {broker}; retry in 30 s"));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use onair_core::ModeId;
    use std::net::TcpListener;

    #[test]
    fn codec() {
        for v in [0u32, 127, 128, 16383, 16384, 268_435_455] {
            let mut o = Vec::new();
            put_var_int(&mut o, v);
            assert_eq!(get_var_int(&o), Ok(Some((v, o.len()))));
        }
        assert_eq!(get_var_int(&[0x80, 0x80]), Ok(None));
        assert_eq!(get_var_int(&[0x80, 0x80, 0x80, 0x80, 0x01]), Err(()));
        let o = ConnectOpts {
            client_id: "c".into(),
            user: "u".into(),
            password: "p".into(),
            keep_alive: 60,
            clean_session: true,
            will_topic: "w".into(),
            will_payload: "x".into(),
            will_retain: true,
        };
        let f = encode_connect(&o);
        let (p, n) = parse_packet(&f).unwrap().unwrap();
        assert_eq!((p.kind, n), (CONNECT, f.len()));
        assert_eq!(decode_connect(&p.body), Some(o));
        assert_eq!(parse_packet(&f[..f.len() - 1]), Ok(None));
        let pb = encode_publish("a/b", b"hi", 1, true, 7);
        let (p, _) = parse_packet(&pb).unwrap().unwrap();
        assert_eq!((p.kind, p.flags), (PUBLISH, 0b0011));
        assert_eq!(decode_publish(&p), Some(("a/b".into(), 7, b"hi".to_vec())));
        assert!(parse_packet(&[0xF0, 0]).is_err());
    }

    #[test]
    fn topics() {
        assert_eq!(check_topic_template("onair/{family}/{sub}/{ident}"), "");
        assert_eq!(check_topic_template("x/{field:mmsi}"), "");
        assert!(!check_topic_template("").is_empty());
        assert!(!check_topic_template("/x").is_empty());
        assert!(!check_topic_template("a/#").is_empty());
        assert!(check_topic_template("a/{nope}").contains("unknown"));
        assert!(check_topic_template("a/{mode").contains("without"));
        assert!(check_topic_template("a/}").contains("without"));
        let d = onair_core::Decode::new(ModeId("ais"), "s").field("mmsi", "23/4 5#");
        let e = Event::from_decode(&d, 162.025e6);
        assert_eq!(
            expand_topic("onair/{family}/{sub}/{ident}", &e),
            "onair/ais/decode/23_4_5_"
        );
        assert_eq!(
            expand_topic("{freq_mhz}/{mode}/{field:none}", &e),
            "162.025/AIS/_"
        );
        let j: serde_json::Value = serde_json::from_str(&event_json(&e)).unwrap();
        assert_eq!(
            (j["source"].as_str(), j["fields"]["mmsi"].as_str()),
            (Some("OnAir"), Some("23/4 5#"))
        );
    }

    #[test]
    fn publishes_to_a_fake_broker() {
        let l = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = l.local_addr().unwrap().port();
        let broker = std::thread::spawn(move || {
            let (mut s, _) = l.accept().unwrap();
            s.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
            let mut buf = Vec::new();
            let q = AtomicBool::new(false);
            let until = Instant::now() + Duration::from_secs(5);
            let c = read_packet(&mut s, &mut buf, until, &q).unwrap();
            let opts = decode_connect(&c.body).unwrap();
            s.write_all(&frame(CONNACK, 0, &[0, 0])).unwrap();
            let p = read_packet(&mut s, &mut buf, until, &q).unwrap();
            (opts, decode_publish(&p).unwrap())
        });
        let m = Mqtt::new();
        m.configure(&MqttConfig {
            on: true,
            broker: format!("127.0.0.1:{port}"),
            user: "me".into(),
            password: "pw".into(),
            ..MqttConfig::default()
        })
        .unwrap();
        let t = Instant::now();
        while !m.state().starts_with("connected") && t.elapsed() < Duration::from_secs(5) {
            std::thread::sleep(Duration::from_millis(10));
        }
        let d = onair_core::Decode::new(ModeId("pocsag"), "hello").field("address", 1234);
        m.event(&Arc::new(Event::from_decode(&d, 153.35e6)), &d);
        let (opts, (topic, _, payload)) = broker.join().unwrap();
        assert_eq!((opts.user.as_str(), opts.password.as_str()), ("me", "pw"));
        assert!(opts.client_id.starts_with("onair-"));
        assert_eq!(topic, "onair/pocsag/decode/1234");
        let j: serde_json::Value = serde_json::from_slice(&payload).unwrap();
        assert_eq!(j["fields"]["summary"], "hello");
        assert!(
            m.configure(&MqttConfig {
                on: true,
                topic: "#".into(),
                ..MqttConfig::default()
            })
            .is_err()
        );
        m.configure(&MqttConfig::default()).unwrap();
        assert_eq!(m.state(), "off");
    }
}
