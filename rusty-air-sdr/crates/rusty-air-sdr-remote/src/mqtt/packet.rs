// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
