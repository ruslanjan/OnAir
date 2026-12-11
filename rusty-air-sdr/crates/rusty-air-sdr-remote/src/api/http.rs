// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn post(c: &mut Conn<'_>, rq: &Request, ep: Ep) {
    if !need_json(rq) {
        c.err(415, "Content-Type: application/json required", "");
        return;
    }
    let Some(j) = flat_json(&rq.body) else {
        c.err(400, "body must be a flat JSON object", "");
        return;
    };
    let num = |k: &str| j.get(k).and_then(Value::as_f64).filter(|v| v.is_finite());
    let b = c.sh.bridge.clone();
    let r: Result<(), String> = match ep {
        Ep::Start => match j.get("device") {
            None => b.control(Control::Start(None)),
            Some(_) => match num("device") {
                Some(v) if (0.0..=1000.0).contains(&v) && v == v.floor() => {
                    if (v as usize) < b.devices().len() {
                        b.control(Control::Start(Some(v as usize)))
                    } else {
                        Err("no such device (see /api/v1/devices)".into())
                    }
                }
                _ => Err("device must be a whole number >= 0".into()),
            },
        },
        Ep::Stop => b.control(Control::Stop),
        Ep::Mode => {
            if let Some(id) = j.get("id").and_then(Value::as_str) {
                b.set_mode(id).map(|_| ())
            } else {
                match num("family") {
                    Some(v) if v >= 0.0 && v == v.floor() && v <= 100_000.0 => {
                        b.set_mode(&format!("{}", v as u64)).map(|_| ())
                    }
                    _ => Err("family must be a whole number (see /api/v1/modes)".into()),
                }
            }
        }
        Ep::Frequency => match num("hz").or_else(|| num("mhz").map(|m| m * 1e6)) {
            Some(hz) => b.set_frequency(hz),
            None => Err("give hz or mhz".into()),
        },
        Ep::Gain => match num("db") {
            Some(v) if (-100.0..=200.0).contains(&v) => b.control(Control::Gain(Some(v as f32))),
            _ => Err("db must be a number".into()),
        },
        Ep::AutoGain | Ep::Mute => match j.get("on").and_then(Value::as_bool) {
            None => Err("give \"on\": true or false".into()),
            Some(on) if ep == Ep::Mute => b.control(Control::Mute(on)),
            Some(true) => b.control(Control::Gain(None)),
            Some(false) => {
                let g = b.metrics().gain_db as f32;
                b.control(Control::Gain(Some(g)))
            }
        },
        Ep::Volume => match num("level") {
            Some(v) if (0.0..=1.0).contains(&v) => b.control(Control::Volume(v as f32)),
            _ => Err("level must be a number from 0 to 1".into()),
        },
        Ep::SampleRate => Err("the sample rate follows the mode in this program".into()),
        Ep::Bandwidth | Ep::CaptureBandwidth | Ep::Squelch => {
            Err("not supported by this receiver: use its settings (POST /api/v1/x/param)".into())
        }
        Ep::RecordStart | Ep::RecordStop => {
            Err("recording is not available in this program".into())
        }
        Ep::RotatorGoto | Ep::RotatorStop | Ep::RotatorPark => {
            Err("no rotator in this program".into())
        }
        Ep::TxStart | Ep::TxStop => {
            c.err(501, "no transmitter in this program", "");
            return;
        }
        _ => Err("no such endpoint".into()),
    };
    match r {
        Ok(()) => c.ok(200, "{\"ok\":true}"),
        Err(e) => c.err(400, if e.is_empty() { "failed" } else { &e }, ""),
    }
}

// ------------------------------------------------------------------ static files

/// The content type of a file name.
pub fn content_type(p: &Path) -> &'static str {
    match p.extension().and_then(|e| e.to_str()).unwrap_or("") {
        "html" | "htm" => "text/html; charset=utf-8",
        "js" | "mjs" => "text/javascript; charset=utf-8",
        "css" => "text/css; charset=utf-8",
        "json" => "application/json",
        "svg" => "image/svg+xml",
        "png" => "image/png",
        "ico" => "image/x-icon",
        "woff2" => "font/woff2",
        "wasm" => "application/wasm",
        "txt" | "md" => "text/plain; charset=utf-8",
        _ => "application/octet-stream",
    }
}

/// The file under `root` for a URL path, or None when the path leaves the
/// folder, names a hidden file or does not exist.
pub fn static_path(root: &Path, sub: &str) -> Option<PathBuf> {
    let mut p = root.to_path_buf();
    for seg in sub.split('/').filter(|s| !s.is_empty()) {
        if seg.starts_with('.')
            || seg.contains('\\')
            || seg.contains(':')
            || seg.bytes().any(|b| b < 0x20 || b == b'%')
        {
            return None;
        }
        p.push(seg);
    }
    let canon = p.canonicalize().ok()?;
    let root = root.canonicalize().ok()?;
    (canon.starts_with(&root) && canon.is_file()).then_some(canon)
}

pub(super) fn serve_app(c: &mut Conn<'_>, rq: &Request) {
    if rq.path == "/app" {
        let r = response(302, b"", "text/plain", "Location: /app/\r\n");
        c.send(&r);
        return;
    }
    if rq.method != "GET" {
        c.err(405, "GET only", "Allow: GET\r\n");
        return;
    }
    let mut sub = rq.path[4..].to_owned();
    if sub.is_empty() || sub == "/" {
        sub = "/index.html".into();
    }
    if sub.starts_with("/v1/") {
        c.err(
            501,
            "the browser app's API (/app/v1/) is not available in this program",
            "",
        );
        return;
    }
    let Some(root) = c.sh.opt.app_root.clone() else {
        c.err(404, "the browser app's files are not set (--app-root)", "");
        return;
    };
    let Some(p) = static_path(&root, &sub) else {
        c.err(404, "not found", "");
        return;
    };
    match std::fs::metadata(&p) {
        Ok(m) if m.len() <= 8 << 20 => {}
        _ => {
            c.err(404, "not found", "");
            return;
        }
    }
    match std::fs::read(&p) {
        Ok(data) => {
            let r = response(200, &data, content_type(&p), APP_CSP);
            c.send(&r);
        }
        Err(_) => c.err(404, "not found", ""),
    }
}

// ------------------------------------------------------------------ WebSocket

fn ws_frame(op: u8, payload: &[u8]) -> Vec<u8> {
    let mut out = vec![0u8; rusty_air_sdr_net::ws::frame_len(payload.len())];
    let n = rusty_air_sdr_net::ws::frame(op, payload, &mut out);
    out.truncate(n.min(out.len()));
    out
}

impl Drop for WsGuard<'_> {
    fn drop(&mut self) {
        self.0.fetch_sub(1, Ordering::AcqRel);
    }
}

impl Drop for AudioGuard<'_> {
    fn drop(&mut self) {
        if let Some(id) = self.1 {
            self.0.audio.close(id);
        }
    }
}

/// Telemetry (and the spectrum, messages and audio when asked for) pushed as
/// frames; the client sends flat JSON such as `{"spectrum":true,"bins":512}`.
pub(super) fn serve_ws(c: &mut Conn<'_>, rq: &Request, quit: &AtomicBool) {
    let key = rq.hdr("sec-websocket-key").to_owned();
    if !rq.hdr("upgrade").eq_ignore_ascii_case("websocket")
        || !rq
            .hdr("connection")
            .to_ascii_lowercase()
            .contains("upgrade")
        || rq.hdr("sec-websocket-version") != "13"
        || key.len() != 24
    {
        c.err(
            400,
            "not a WebSocket handshake (needs Upgrade, Connection, Sec-WebSocket-Version: 13 and a key)",
            "",
        );
        return;
    }
    let sh = c.sh;
    if sh.ws.fetch_add(1, Ordering::AcqRel) >= MAX_WS {
        sh.ws.fetch_sub(1, Ordering::AcqRel);
        sh.rejected.fetch_add(1, Ordering::Relaxed);
        let r = response(
            503,
            b"{\"error\":\"too many WebSocket clients\"}",
            "application/json",
            "",
        );
        c.send(&r);
        return;
    }
    let _g = WsGuard(&sh.ws);
    let mut acc = [0u8; 28];
    rusty_air_sdr_net::hash::ws_accept_key(key.as_bytes(), &mut acc);
    // a client that offers the subprotocol of the API (the web page does, beside its token) gets it back
    let offered = rq
        .hdr("sec-websocket-protocol")
        .split(',')
        .map(str::trim)
        .find_map(|p| policy::WS_PROTOCOLS.into_iter().find(|w| *w == p));
    let proto = match offered {
        Some(p) => format!("Sec-WebSocket-Protocol: {p}\r\n"),
        None => String::new(),
    };
    let hs = format!(
        "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: {}\r\n{proto}\r\n",
        String::from_utf8_lossy(&acc)
    );
    if !c.send(hs.as_bytes()) {
        return;
    }
    let b = sh.bridge.clone();
    let mut audio = AudioGuard(&b, None);
    let (mut want_tel, mut want_spec, mut bin_spec, mut want_ev) = (true, false, false, false);
    let (mut bins, mut fps, mut slow) = (512usize, 5u64, 1u64);
    let (mut tel_seq, mut spec_seq, mut ev_cur) = (u64::MAX, u64::MAX, u64::MAX);
    let long_ago = Instant::now() - Duration::from_secs(1);
    let (mut last_tel, mut last_spec) = (long_ago, long_ago);
    let mut inbuf: Vec<u8> = Vec::new();
    let mut payload = vec![0u8; rusty_air_sdr_net::ws::MAX_CLIENT_FRAME];
    let mut rb = [0u8; 1024];
    let close_with = |s: &mut TcpStream, code: u16| {
        let _ = s.write_all(&ws_frame(8, &code.to_be_bytes()));
    };
    while !quit.load(Ordering::Relaxed) {
        let wait = if audio.1.is_some() { 15 } else { 50 };
        let _ = c.s.set_read_timeout(Some(Duration::from_millis(wait)));
        match c.s.read(&mut rb) {
            Ok(0) => return,
            Ok(n) => {
                inbuf.extend_from_slice(&rb[..n]);
                if inbuf.len() > 2 * (rusty_air_sdr_net::ws::MAX_CLIENT_FRAME + 16) {
                    close_with(&mut c.s, 1009);
                    return;
                }
            }
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) => {}
            Err(_) => return,
        }
        while inbuf.len() >= 2 {
            match rusty_air_sdr_net::ws::parse_client(&inbuf, &mut payload) {
                rusty_air_sdr_net::ws::Client::Need => break,
                rusty_air_sdr_net::ws::Client::Close(code) => {
                    close_with(&mut c.s, code);
                    return;
                }
                rusty_air_sdr_net::ws::Client::Frame { used, op, len, .. } => {
                    inbuf.drain(..used);
                    let pl = &payload[..len];
                    match op {
                        8 => {
                            close_with(&mut c.s, 1000);
                            return;
                        }
                        9 => {
                            if !c.send(&ws_frame(10, &pl[..pl.len().min(125)])) {
                                return;
                            }
                            continue;
                        }
                        10 => continue,
                        _ => {}
                    }
                    let parsed = if pl.trim_ascii().is_empty() {
                        None
                    } else {
                        flat_json(pl)
                    };
                    let Some(j) = parsed else {
                        let e = "{\"type\":\"error\",\"error\":\"send a flat JSON object like {\\\"spectrum\\\":true}\"}";
                        if !c.send(&ws_frame(1, e.as_bytes())) {
                            return;
                        }
                        continue;
                    };
                    let flag = |k: &str| j.get(k).and_then(Value::as_bool);
                    let n = |k: &str| j.get(k).and_then(Value::as_f64).filter(|v| v.is_finite());
                    if let Some(v) = flag("telemetry") {
                        want_tel = v;
                    }
                    if let Some(v) = flag("spectrum") {
                        want_spec = v;
                    }
                    if let Some(v) = n("bins") {
                        bins = v.clamp(16.0, 2048.0) as usize;
                    }
                    if let Some(v) = n("fps") {
                        fps = v.clamp(1.0, 30.0) as u64;
                    }
                    if let Some(v) = j.get("fmt").and_then(Value::as_str) {
                        bin_spec = v == "u8";
                    }
                    if let Some(v) = flag("events") {
                        want_ev = v;
                        ev_cur = u64::MAX;
                        b.events_since(&mut ev_cur, 0, &mut Vec::new());
                    }
                    if let Some(on) = flag("audio") {
                        if let Some(id) = audio.1.take() {
                            b.audio.close(id);
                        }
                        if on {
                            let rate =
                                n("arate").map_or(16000, |v| v.clamp(8000.0, 48000.0) as u32);
                            audio.1 = b.audio.open(rate);
                            if audio.1.is_none() {
                                let e =
                                    "{\"type\":\"error\",\"error\":\"too many audio listeners\"}";
                                if !c.send(&ws_frame(1, e.as_bytes())) {
                                    return;
                                }
                            }
                        }
                    }
                    slow = 1;
                    tel_seq = u64::MAX;
                    spec_seq = u64::MAX;
                    last_tel = long_ago;
                    last_spec = long_ago;
                    let sub = format!(
                        "{{\"type\":\"subscribed\",\"telemetry\":{want_tel},\"spectrum\":{want_spec},\"bins\":{bins},\"fps\":{fps},\"events\":{want_ev},\"audio\":{}}}",
                        audio.1.is_some()
                    );
                    if !c.send(&ws_frame(1, sub.as_bytes())) {
                        return;
                    }
                }
            }
        }
        let now = Instant::now();
        if want_tel && now - last_tel >= Duration::from_millis(100) {
            let mut sq = 0;
            let j = b.telemetry_json(&mut sq);
            if sq != tel_seq {
                tel_seq = sq;
                last_tel = now;
                let f = format!("{{\"type\":\"telemetry\",\"data\":{j}}}");
                if !c.send(&ws_frame(1, f.as_bytes())) {
                    return;
                }
            }
        }
        let interval_ms = (1000 / fps * slow).min(2000);
        if want_spec && now - last_spec >= Duration::from_millis(interval_ms) {
            let mut sq = 0;
            let frame = match bin_spec.then(|| b.spectrum_binary(bins, &mut sq)).flatten() {
                Some(bytes) => ws_frame(2, &bytes),
                None => {
                    let j = b.spectrum_json(bins, &mut sq);
                    ws_frame(
                        1,
                        format!("{{\"type\":\"spectrum\",\"data\":{j}}}").as_bytes(),
                    )
                }
            };
            if sq != spec_seq {
                spec_seq = sq;
                last_spec = now;
                let t1 = Instant::now();
                if !c.send(&frame) {
                    return;
                }
                // a send that took a big part of the interval: the link is
                // slow, so frames come less often until it keeps up again
                let us = t1.elapsed().as_micros() as u64;
                let interval = 1_000_000 / fps * slow;
                if us > interval / 2 && slow < 16 {
                    slow *= 2;
                } else if us < interval / 16 && slow > 1 {
                    slow -= 1;
                }
            }
        }
        if want_ev {
            let mut lines = Vec::new();
            if b.events_since(&mut ev_cur, 20, &mut lines)
                && !c.send(&ws_frame(1, b"{\"type\":\"gap\"}"))
            {
                return;
            }
            for l in lines {
                let f = format!("{{\"type\":\"event\",\"data\":{l}}}");
                if !c.send(&ws_frame(1, f.as_bytes())) {
                    return;
                }
            }
        }
        if let Some(id) = audio.1 {
            match b.audio.read(id) {
                None => audio.1 = None,
                Some(pcm) if !pcm.is_empty() => {
                    let mut p = Vec::with_capacity(pcm.len() + 1);
                    p.push(2u8); // [0x02] then 16-bit little-endian mono samples
                    p.extend_from_slice(&pcm);
                    if !c.send(&ws_frame(2, &p)) {
                        return;
                    }
                }
                Some(_) => {}
            }
        }
    }
}
