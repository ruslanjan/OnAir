// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Internet TV text handling (port of `core/src/tv/iptv_parse.cpp`): URLs, M3U / M3U8 channel lists, XMLTV guides
//! and HLS playlists. No network here.

use std::collections::{BTreeMap, BTreeSet};

// ---------------- URLs ----------------

/// A parsed URL.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Url {
    /// Lower case.
    pub scheme: String,
    /// Without brackets.
    pub host: String,
    /// Path with the query, starting with '/'.
    pub path: String,
    pub user: String,
    /// The port (the scheme's default when not given; 0 unknown).
    pub port: u16,
    pub ipv6: bool,
}

fn default_port(scheme: &str) -> u16 {
    match scheme {
        "https" => 443,
        "http" => 80,
        "rtsp" => 554,
        _ => 0,
    }
}

/// Parse `scheme://[user@]host[:port][/path]`; `None` when it is not one.
pub fn parse_url(s: &str) -> Option<Url> {
    let s = s.trim();
    let se = s.find("://")?;
    if se == 0 {
        return None;
    }
    let scheme = s[..se].to_ascii_lowercase();
    if !scheme
        .chars()
        .all(|c| c.is_ascii_alphanumeric() || c == '+' || c == '-' || c == '.')
    {
        return None;
    }
    let rest = &s[se + 3..];
    let pe = rest.find(['/', '?', '#']).unwrap_or(rest.len());
    let mut auth = &rest[..pe];
    let mut path = rest[pe..].to_owned();
    if let Some(h) = path.find('#') {
        path.truncate(h);
    }
    if !path.starts_with('/') {
        path.insert(0, '/');
    }
    let mut user = String::new();
    if let Some(at) = auth.rfind('@') {
        user = auth[..at].to_owned();
        auth = &auth[at + 1..];
    }
    let (host, port, ipv6) = if let Some(r) = auth.strip_prefix('[') {
        let rb = r.find(']')?;
        let port = r[rb + 1..]
            .strip_prefix(':')
            .map(|p| p.parse::<u32>().ok())
            .unwrap_or(Some(0))?;
        (r[..rb].to_owned(), port, true)
    } else if let Some(c) = auth.rfind(':') {
        let p = &auth[c + 1..];
        let port = if p.is_empty() {
            0
        } else {
            p.parse::<u32>().ok()?
        };
        (auth[..c].to_owned(), port, false)
    } else {
        (auth.to_owned(), 0, false)
    };
    if host.is_empty() && scheme != "udp" && scheme != "rtp" {
        return None;
    }
    if port > 65535 {
        return None;
    }
    let port = if port == 0 {
        default_port(&scheme)
    } else {
        port as u16
    };
    Some(Url {
        scheme,
        host,
        path,
        user,
        port,
        ipv6,
    })
}

fn origin(u: &Url) -> String {
    let mut o = format!("{}://", u.scheme);
    if !u.user.is_empty() {
        o += &u.user;
        o.push('@');
    }
    if u.ipv6 {
        o += &format!("[{}]", u.host);
    } else {
        o += &u.host;
    }
    if u.port != 0 && u.port != default_port(&u.scheme) {
        o += &format!(":{}", u.port);
    }
    o
}

fn remove_dots(path: &str) -> String {
    let (p, q) = match path.find('?') {
        Some(i) => (&path[..i], &path[i..]),
        None => (path, ""),
    };
    let mut out: Vec<&str> = Vec::new();
    for seg in p.split('/') {
        match seg {
            ".." => {
                if out.len() > 1 {
                    out.pop();
                }
            }
            "." => {}
            s => out.push(s),
        }
    }
    let mut r = out.join("/");
    if !r.starts_with('/') {
        r.insert(0, '/');
    }
    if (p.ends_with("/.") || p.ends_with("/..")) && !r.ends_with('/') {
        r.push('/');
    }
    r + q
}

/// Resolve a reference against a base URL (RFC 3986: absolute, //host, /path, ?query, relative with ../).
pub fn resolve_url(base: &str, reference: &str) -> String {
    let r = reference.trim();
    if r.is_empty() {
        return base.to_owned();
    }
    if parse_url(r).is_some() {
        return r.to_owned();
    }
    let Some(b) = parse_url(base) else {
        return r.to_owned();
    };
    if r.starts_with("//") {
        return format!("{}:{r}", b.scheme);
    }
    if r.starts_with('/') {
        return origin(&b) + &remove_dots(r);
    }
    let path_no_q = b.path.split('?').next().unwrap_or("/");
    if r.starts_with('?') {
        return origin(&b) + path_no_q + r;
    }
    let dir = match path_no_q.rfind('/') {
        Some(i) => &path_no_q[..=i],
        None => "/",
    };
    origin(&b) + &remove_dots(&format!("{dir}{r}"))
}

/// A scheme the stream reader knows of.
pub fn looks_like_stream_url(s: &str) -> bool {
    parse_url(s).is_some_and(|u| {
        [
            "http", "https", "udp", "rtp", "rtsp", "rtsps", "mms", "mmsh", "srt", "rtmp", "rtmps",
        ]
        .contains(&u.scheme.as_str())
    })
}

/// The URL without user:password@ and with token-like query values replaced by ***, for logs and the screen.
pub fn redact_url(s: &str) -> String {
    let mut r = s.to_owned();
    if let Some(se) = r.find("://") {
        let pe = r[se + 3..].find(['/', '?', '#']).map(|i| i + se + 3);
        if let Some(at) = r[se + 3..].find('@').map(|i| i + se + 3)
            && pe.is_none_or(|pe| at < pe)
        {
            r.replace_range(se + 3..=at, "");
        }
    }
    if let Some(q) = r.find('?') {
        let (head, tail) = r.split_at(q);
        let parts: Vec<String> = tail[1..]
            .split('&')
            .map(|kv| match kv.find('=') {
                Some(eq) => {
                    let k = kv[..eq].to_ascii_lowercase();
                    let secret = ["token", "key", "pass", "sig", "auth", "secret"]
                        .iter()
                        .any(|w| k.contains(w))
                        || k == "pw"
                        || k == "pwd";
                    if secret {
                        format!("{}***", &kv[..=eq])
                    } else {
                        kv.to_owned()
                    }
                }
                None => kv.to_owned(),
            })
            .collect();
        r = format!("{head}?{}", parts.join("&"));
    }
    r
}

// ---------------- M3U ----------------

/// One channel of a playlist.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Channel {
    pub name: String,
    pub url: String,
    pub logo: String,
    pub group: String,
    pub tvg_id: String,
    pub tvg_name: String,
    pub user_agent: String,
    pub referer: String,
    /// Extra request headers (#EXTVLCOPT, #EXTHTTP, Kodi "url|Header=value").
    pub headers: Vec<(String, String)>,
    /// #KODIPROP license: the stream is DRM protected and is not opened.
    pub drm: bool,
    pub country: String,
    pub language: String,
}

/// A channel list.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Playlist {
    pub channels: Vec<Channel>,
    /// url-tvg / x-tvg-url of the #EXTM3U line.
    pub guide_url: String,
    /// The text is an HLS playlist itself (one stream).
    pub is_hls_stream: bool,
    pub duplicates_dropped: usize,
}

/// Most channels read from one list.
pub const MAX_CHANNELS: usize = 100_000;

fn parse_attrs(s: &str) -> (Vec<(String, String)>, Option<usize>) {
    let b = s.as_bytes();
    let n = b.len();
    let mut out = Vec::new();
    let mut i = 0;
    while i < n {
        while i < n && (b[i] == b' ' || b[i] == b'\t') {
            i += 1;
        }
        if i >= n {
            break;
        }
        if b[i] == b',' {
            return (out, Some(i));
        }
        let mut k = i;
        while k < n && b[k] != b'=' && b[k] != b',' && b[k] != b' ' && b[k] != b'\t' {
            k += 1;
        }
        if k >= n || b[k] != b'=' {
            if k < n && b[k] == b',' {
                return (out, Some(k));
            }
            i = k.max(i + 1);
            continue;
        }
        let key = s[i..k].to_ascii_lowercase();
        i = k + 1;
        let val;
        if i < n && (b[i] == b'"' || b[i] == b'\'') {
            let q = b[i];
            i += 1;
            let mut e = i;
            while e < n && b[e] != q {
                e += 1;
            }
            val = s.get(i..e).unwrap_or("").to_owned();
            i = if e < n { e + 1 } else { n };
        } else {
            let mut e = i;
            while e < n && b[e] != b' ' && b[e] != b'\t' && b[e] != b',' {
                e += 1;
            }
            val = s.get(i..e).unwrap_or("").to_owned();
            i = e;
        }
        if !key.is_empty() {
            out.push((key, val));
        }
    }
    (out, None)
}

/// A stable id for favourites: the tvg-id, else the URL without its query.
pub fn channel_key(c: &Channel) -> String {
    if !c.tvg_id.is_empty() {
        return format!("id:{}", c.tvg_id);
    }
    format!("url:{}", c.url.split('?').next().unwrap_or(""))
}

fn set_header(c: &mut Channel, k: &str, v: &str) {
    match k.to_ascii_lowercase().as_str() {
        "user-agent" => c.user_agent = v.to_owned(),
        "referer" | "referrer" => c.referer = v.to_owned(),
        _ => {
            if c.headers.len() < 32 {
                c.headers.push((k.to_owned(), v.to_owned()))
            }
        }
    }
}

fn istarts(s: &str, p: &str) -> bool {
    s.len() >= p.len() && s.is_char_boundary(p.len()) && s[..p.len()].eq_ignore_ascii_case(p)
}

/// Parse an M3U / M3U8 channel list. `base` resolves relative URLs. Tolerates a BOM, CR LF, CR, odd quoting and a
/// missing #EXTM3U. A text that is an HLS playlist becomes one channel (`is_hls_stream`).
pub fn parse_m3u(text: &str, base: &str) -> Playlist {
    let mut pl = Playlist::default();
    let text = text.strip_prefix('\u{FEFF}').unwrap_or(text);
    if text.contains("#EXT-X-STREAM-INF")
        || text.contains("#EXT-X-TARGETDURATION")
        || text.contains("#EXT-X-MEDIA-SEQUENCE")
    {
        pl.channels.push(Channel {
            name: "Stream".into(),
            url: base.to_owned(),
            ..Default::default()
        });
        pl.is_hls_stream = true;
        return pl;
    }
    let mut cur = Channel::default();
    let mut have = false;
    let mut pend_group = String::new();
    let mut seen = BTreeSet::new();
    for line in text.split(['\n', '\r']) {
        let line = line.trim();
        if line.is_empty() {
            continue;
        }
        if line.starts_with('#') {
            if istarts(line, "#extm3u") {
                let (at, _) = parse_attrs(&line[7..]);
                for (k, v) in at {
                    if (k == "url-tvg" || k == "x-tvg-url" || k == "tvg-url")
                        && pl.guide_url.is_empty()
                    {
                        pl.guide_url = v.split(',').next().unwrap_or("").to_owned();
                    }
                }
            } else if istarts(line, "#extinf:") {
                cur = Channel::default();
                have = true;
                let rest = &line[8..];
                let (at, cp) = parse_attrs(rest);
                for (k, v) in at {
                    match k.as_str() {
                        "tvg-id" => cur.tvg_id = v,
                        "tvg-name" => cur.tvg_name = v,
                        "tvg-logo" | "logo" | "tvg-logo-small" => {
                            if cur.logo.is_empty() {
                                cur.logo = v
                            }
                        }
                        "group-title" => cur.group = v,
                        "tvg-country" => cur.country = v,
                        "tvg-language" => cur.language = v,
                        "user-agent" | "http-user-agent" => cur.user_agent = v,
                        "referrer" | "referer" | "http-referrer" => cur.referer = v,
                        _ => {}
                    }
                }
                if let Some(cp) = cp {
                    cur.name = rest[cp + 1..].trim().to_owned();
                }
                if cur.name.is_empty() {
                    cur.name = cur.tvg_name.clone();
                }
                if cur.group.is_empty() {
                    cur.group = pend_group.clone();
                }
            } else if istarts(line, "#extgrp:") {
                let g = line[8..].trim().to_owned();
                if have && cur.group.is_empty() {
                    cur.group = g;
                } else {
                    pend_group = g;
                }
            } else if istarts(line, "#extvlcopt:") {
                if let Some(eq) = line[11..].find('=')
                    && have
                {
                    let kv = &line[11..];
                    let (k, v) = (kv[..eq].trim().to_ascii_lowercase(), kv[eq + 1..].trim());
                    match k.as_str() {
                        "http-user-agent" => cur.user_agent = v.to_owned(),
                        "http-referrer" | "http-referer" => cur.referer = v.to_owned(),
                        _ => {
                            if let Some(h) = k.strip_prefix("http-") {
                                set_header(&mut cur, h, v);
                            }
                        }
                    }
                }
            } else if istarts(line, "#exthttp:") {
                if have {
                    // a flat JSON object of strings: {"User-Agent":"x","Referer":"y"}
                    let parts: Vec<&str> = line[9..].split('"').collect();
                    let mut i = 1;
                    while i + 2 < parts.len() {
                        set_header(&mut cur, parts[i], parts[i + 2]);
                        i += 4;
                    }
                }
            } else if istarts(line, "#kodiprop:") {
                let l = line.to_ascii_lowercase();
                if have
                    && [
                        "license_type",
                        "license_key",
                        "widevine",
                        "playready",
                        "clearkey",
                    ]
                    .iter()
                    .any(|w| l.contains(w))
                {
                    cur.drm = true;
                }
            }
            continue;
        }
        // a URL line
        let mut url = line.to_owned();
        let mut kodi = String::new();
        if let Some(pipe) = url.find('|') {
            let head = &url[..pipe];
            if (looks_like_stream_url(head) || parse_url(head).is_none())
                && url[pipe + 1..].contains('=')
            {
                kodi = url[pipe + 1..].to_owned();
                url.truncate(pipe);
            }
        }
        if !have {
            cur = Channel {
                group: pend_group.clone(),
                ..Default::default()
            };
        }
        cur.url = if base.is_empty() {
            url
        } else {
            resolve_url(base, &url)
        };
        for kv in kodi.split('&') {
            if let Some(eq) = kv.find('=') {
                set_header(&mut cur, &kv[..eq], &kv[eq + 1..]);
            }
        }
        if cur.name.is_empty() {
            let u = parse_url(&cur.url);
            let p = u.as_ref().map_or(cur.url.as_str(), |u| u.path.as_str());
            let p = p.split('?').next().unwrap_or("");
            let nm = p.rsplit('/').next().unwrap_or("");
            cur.name = if nm.is_empty() {
                u.map_or(cur.url.clone(), |u| u.host)
            } else {
                nm.to_owned()
            };
        }
        if looks_like_stream_url(&cur.url) || parse_url(&cur.url).is_none() {
            let key = format!("{}\n{}", cur.url, cur.name);
            if seen.insert(key) && pl.channels.len() < MAX_CHANNELS {
                pl.channels.push(std::mem::take(&mut cur));
            } else {
                pl.duplicates_dropped += 1;
            }
        }
        cur = Channel::default();
        have = false;
    }
    pl
}

// ---------------- XMLTV ----------------

/// One programme of an XMLTV guide.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Programme {
    /// Unix seconds UTC.
    pub start: i64,
    pub stop: i64,
    pub title: String,
    pub desc: String,
    pub category: String,
}

/// An XMLTV guide.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Guide {
    /// Channel id -> programmes sorted by start.
    pub by_channel: BTreeMap<String, Vec<Programme>>,
    /// Channel id -> display name.
    pub names: BTreeMap<String, String>,
    pub programmes: usize,
}

fn xml_decode(s: &str) -> String {
    if !s.contains('&') {
        return s.to_owned();
    }
    let mut o = String::with_capacity(s.len());
    let mut rest = s;
    while let Some(i) = rest.find('&') {
        o.push_str(&rest[..i]);
        rest = &rest[i..];
        let Some(e) = rest.find(';').filter(|&e| e <= 10) else {
            o.push('&');
            rest = &rest[1..];
            continue;
        };
        let ent = &rest[1..e];
        match ent {
            "amp" => o.push('&'),
            "lt" => o.push('<'),
            "gt" => o.push('>'),
            "quot" => o.push('"'),
            "apos" => o.push('\''),
            _ if ent.starts_with('#') => {
                let cp =
                    if ent.len() > 1 && (ent.as_bytes()[1] == b'x' || ent.as_bytes()[1] == b'X') {
                        u32::from_str_radix(&ent[2..], 16).ok()
                    } else {
                        ent[1..].parse::<u32>().ok()
                    };
                o.push(cp.and_then(char::from_u32).unwrap_or('\u{FFFD}'));
            }
            _ => o.push_str(&rest[..=e]),
        }
        rest = &rest[e + 1..];
    }
    o.push_str(rest);
    o
}

/// Days from 1970-01-01 of a civil date.
pub fn days_from_civil(y: i64, m: u32, d: u32) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = if y >= 0 { y } else { y - 399 } / 400;
    let yoe = y - era * 400;
    let mp = if m > 2 { m - 3 } else { m + 9 } as i64;
    let doy = (153 * mp + 2) / 5 + d as i64 - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146097 + doe - 719468
}

/// "20240131203000 +0200" to Unix seconds; 0 when invalid.
pub fn parse_xmltv_time(s: &str) -> i64 {
    let s = s.trim().as_bytes();
    let num = |p: usize, l: usize| -> Option<i64> {
        let d = s.get(p..p + l)?;
        if !d.iter().all(u8::is_ascii_digit) {
            return None;
        }
        Some(d.iter().fold(0i64, |a, &c| a * 10 + (c - b'0') as i64))
    };
    let (Some(y), Some(mo), Some(d)) = (num(0, 4), num(4, 2), num(6, 2)) else {
        return 0;
    };
    let mut p = 8;
    let (mut h, mut mi, mut se) = (0, 0, 0);
    if let Some(v) = num(8, 2) {
        h = v;
        p = 10;
        if let Some(v) = num(10, 2) {
            mi = v;
            p = 12;
            if let Some(v) = num(12, 2) {
                se = v;
                p = 14;
            }
        }
    }
    if y < 1970 || !(1..=12).contains(&mo) || !(1..=31).contains(&d) || h > 24 || mi > 59 || se > 60
    {
        return 0;
    }
    let mut t = days_from_civil(y, mo as u32, d as u32) * 86400 + h * 3600 + mi * 60 + se;
    while p < s.len() && s[p] == b' ' {
        p += 1;
    }
    if p < s.len() && (s[p] == b'+' || s[p] == b'-') {
        let sign = if s[p] == b'-' { -1 } else { 1 };
        p += 1;
        let oh = num(p, 2).unwrap_or(0);
        let mut q = p + 2;
        if s.get(q) == Some(&b':') {
            q += 1;
        }
        let om = num(q, 2).unwrap_or(0);
        t -= sign * (oh * 3600 + om * 60);
    }
    t
}

fn attr_of(tag: &str, name: &str) -> String {
    let pat = format!("{name}=");
    let mut from = 0;
    while let Some(i) = tag[from..].find(&pat).map(|i| i + from) {
        if i > 0 && !tag.as_bytes()[i - 1].is_ascii_whitespace() {
            from = i + pat.len();
            continue;
        }
        let v = i + pat.len();
        let Some(&q) = tag.as_bytes().get(v) else {
            return String::new();
        };
        if q != b'"' && q != b'\'' {
            return String::new();
        }
        return match tag[v + 1..].find(q as char) {
            Some(e) => xml_decode(&tag[v + 1..v + 1 + e]),
            None => String::new(),
        };
    }
    String::new()
}

fn elem_text(body: &str, name: &str) -> String {
    let open = format!("<{name}");
    let mut from = 0;
    while let Some(p) = body[from..].find(&open).map(|i| i + from) {
        let c = body.as_bytes().get(p + open.len()).copied().unwrap_or(0);
        if !matches!(c, b'>' | b' ' | b'/' | b'\t' | b'\n' | b'\r') {
            from = p + open.len();
            continue;
        }
        let Some(gt) = body[p..].find('>').map(|i| i + p) else {
            return String::new();
        };
        if body.as_bytes()[gt - 1] == b'/' {
            return String::new();
        }
        let close = format!("</{name}>");
        let Some(e) = body[gt..].find(&close).map(|i| i + gt) else {
            return String::new();
        };
        let mut t = &body[gt + 1..e];
        if let Some(c) = t.strip_prefix("<![CDATA[") {
            t = c.split("]]>").next().unwrap_or("");
            return t.trim().to_owned();
        }
        return xml_decode(t).trim().to_owned();
    }
    String::new()
}

/// Parse an XMLTV guide (a tolerant scanner, not a full XML parser). Bounded to `max_programmes`.
pub fn parse_xmltv(xml: &str, max_programmes: usize) -> Guide {
    let mut g = Guide::default();
    let mut p = 0;
    while p < xml.len() {
        let pg = xml[p..].find("<programme").map(|i| i + p);
        let ch = xml[p..].find("<channel").map(|i| i + p);
        let take_channel = match (pg, ch) {
            (None, None) => break,
            (Some(a), Some(b)) => b < a,
            (None, Some(_)) => true,
            (Some(_), None) => false,
        };
        if take_channel {
            let ch = ch.unwrap_or(0);
            let c = ch + 8;
            if xml
                .as_bytes()
                .get(c)
                .is_some_and(|b| !b.is_ascii_whitespace() && *b != b'>')
            {
                p = c;
                continue;
            }
            let Some(gt) = xml[ch..].find('>').map(|i| i + ch) else {
                break;
            };
            let id = attr_of(&xml[ch..gt], "id");
            let end = xml[gt..].find("</channel>").map_or(gt + 1, |i| i + gt);
            if !id.is_empty() && xml.as_bytes()[gt - 1] != b'/' {
                let nm = elem_text(&xml[gt..end], "display-name");
                if !nm.is_empty() {
                    g.names.insert(id, nm);
                }
            }
            p = end.max(gt + 1);
            continue;
        }
        let pg = pg.unwrap_or(0);
        let Some(gt) = xml[pg..].find('>').map(|i| i + pg) else {
            break;
        };
        let tag = &xml[pg..gt];
        let Some(end) = xml[gt..].find("</programme>").map(|i| i + gt) else {
            break;
        };
        let body = &xml[gt + 1..end];
        let mut pr = Programme {
            start: parse_xmltv_time(&attr_of(tag, "start")),
            stop: parse_xmltv_time(&attr_of(tag, "stop")),
            title: elem_text(body, "title"),
            desc: elem_text(body, "desc"),
            category: elem_text(body, "category"),
        };
        let chn = attr_of(tag, "channel");
        if pr.start > 0 && !chn.is_empty() && g.programmes < max_programmes {
            if pr.stop <= pr.start {
                pr.stop = pr.start + 1800;
            }
            g.by_channel.entry(chn).or_default().push(pr);
            g.programmes += 1;
        }
        p = end + 12;
    }
    for v in g.by_channel.values_mut() {
        v.sort_by_key(|p| p.start);
    }
    g
}

/// The programme on at `now` for a channel (matched by tvg-id, tvg-name, name, then display name) and the next.
pub fn guide_now<'a>(
    g: &'a Guide,
    c: &Channel,
    now: i64,
) -> (Option<&'a Programme>, Option<&'a Programme>) {
    let mut v = None;
    for id in [&c.tvg_id, &c.tvg_name, &c.name] {
        if v.is_none() && !id.is_empty() {
            v = g.by_channel.get(id.as_str());
        }
    }
    if v.is_none() {
        let ln = c.name.to_lowercase();
        if let Some((id, _)) = g.names.iter().find(|(_, n)| n.to_lowercase() == ln) {
            v = g.by_channel.get(id);
        }
    }
    let Some(v) = v else { return (None, None) };
    let i = v.partition_point(|p| p.start <= now);
    let cur = if i > 0 && now < v[i - 1].stop {
        Some(&v[i - 1])
    } else {
        None
    };
    (cur, v.get(i))
}

// ---------------- HLS ----------------

/// A variant stream of a master playlist.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct HlsVariant {
    pub uri: String,
    pub bandwidth: u64,
    pub w: u32,
    pub h: u32,
    pub codecs: String,
    pub audio_group: String,
    pub sub_group: String,
    pub fps: f64,
}

/// An #EXT-X-MEDIA rendition.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct HlsMedia {
    pub typ: String,
    pub group: String,
    pub name: String,
    pub lang: String,
    pub uri: String,
    pub is_default: bool,
}

/// A media segment.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct HlsSegment {
    pub uri: String,
    pub dur: f64,
    pub seq: i64,
    pub discontinuity: bool,
    /// Byte range: offset (None: whole) and length.
    pub byte_range: Option<(u64, u64)>,
    /// Explicit IV of the key in force, if any.
    pub iv: Option<[u8; 16]>,
}

/// An HLS playlist (master or media).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct HlsPlaylist {
    pub master: bool,
    pub end_list: bool,
    pub live: bool,
    pub variants: Vec<HlsVariant>,
    pub media: Vec<HlsMedia>,
    pub segments: Vec<HlsSegment>,
    pub media_sequence: i64,
    pub target_duration: f64,
    /// #EXT-X-KEY: "NONE", "AES-128", "SAMPLE-AES" or "DRM:<keyformat>".
    pub key_method: String,
    pub key_uri: String,
    /// #EXT-X-MAP: fragmented MP4 segments (not supported).
    pub fmp4: bool,
}

fn hls_attrs(s: &str) -> BTreeMap<String, String> {
    let mut m = BTreeMap::new();
    let b = s.as_bytes();
    let mut i = 0;
    while i < b.len() {
        while i < b.len() && (b[i] == b',' || b[i] == b' ') {
            i += 1;
        }
        let Some(k) = s[i..].find('=').map(|k| k + i) else {
            break;
        };
        let key = s[i..k].to_owned();
        i = k + 1;
        let val;
        if b.get(i) == Some(&b'"') {
            let e = s[i + 1..].find('"').map_or(s.len(), |e| e + i + 1);
            val = s[i + 1..e].to_owned();
            i = e + 1;
        } else {
            let e = s[i..].find(',').map_or(s.len(), |e| e + i);
            val = s[i..e].to_owned();
            i = e;
        }
        m.insert(key, val);
    }
    m
}

fn parse_iv(s: &str) -> Option<[u8; 16]> {
    let h = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X"))?;
    if h.len() != 32 {
        return None;
    }
    let mut iv = [0u8; 16];
    for (k, b) in iv.iter_mut().enumerate() {
        *b = u8::from_str_radix(h.get(2 * k..2 * k + 2)?, 16).ok()?;
    }
    Some(iv)
}

/// Parse an HLS playlist; relative URIs are resolved against `base`. `Err` says why it is not one.
pub fn parse_hls(text: &str, base: &str) -> Result<HlsPlaylist, String> {
    let text = text.strip_prefix('\u{FEFF}').unwrap_or(text).trim_start();
    if !text.starts_with("#EXTM3U") {
        return Err("this is not an HLS playlist (no #EXTM3U)".into());
    }
    let mut pl = HlsPlaylist {
        target_duration: 6.0,
        ..Default::default()
    };
    let mut pend_v: Option<HlsVariant> = None;
    let (mut pend_dur, mut pend_disc, mut have_inf) = (0.0, false, false);
    let mut pend_range: Option<(u64, u64)> = None;
    let mut next_off = 0u64;
    let mut seq = 0i64;
    let mut iv: Option<[u8; 16]> = None;
    let mut playlist_type = String::new();
    for line in text.split(['\n', '\r']) {
        let line = line.trim();
        if line.is_empty() {
            continue;
        }
        if line.starts_with('#') {
            if let Some(r) = line.strip_prefix("#EXT-X-STREAM-INF:") {
                let a = hls_attrs(r);
                let num = |k: &str| a.get(k).and_then(|v| v.parse::<u64>().ok()).unwrap_or(0);
                let mut v = HlsVariant {
                    bandwidth: if a.contains_key("BANDWIDTH") {
                        num("BANDWIDTH")
                    } else {
                        num("AVERAGE-BANDWIDTH")
                    },
                    ..Default::default()
                };
                if let Some((w, h)) = a.get("RESOLUTION").and_then(|r| r.split_once('x')) {
                    v.w = w.parse().unwrap_or(0);
                    v.h = h.parse().unwrap_or(0);
                }
                v.codecs = a.get("CODECS").cloned().unwrap_or_default();
                v.audio_group = a.get("AUDIO").cloned().unwrap_or_default();
                v.sub_group = a.get("SUBTITLES").cloned().unwrap_or_default();
                v.fps = a
                    .get("FRAME-RATE")
                    .and_then(|f| f.parse().ok())
                    .unwrap_or(0.0);
                pend_v = Some(v);
                pl.master = true;
            } else if let Some(r) = line.strip_prefix("#EXT-X-MEDIA:") {
                let a = hls_attrs(r);
                let g = |k: &str| a.get(k).cloned().unwrap_or_default();
                pl.media.push(HlsMedia {
                    typ: g("TYPE"),
                    group: g("GROUP-ID"),
                    name: g("NAME"),
                    lang: g("LANGUAGE"),
                    uri: a
                        .get("URI")
                        .map(|u| resolve_url(base, u))
                        .unwrap_or_default(),
                    is_default: g("DEFAULT") == "YES",
                });
                pl.master = true;
            } else if let Some(r) = line.strip_prefix("#EXT-X-TARGETDURATION:") {
                pl.target_duration = r.trim().parse::<f64>().unwrap_or(6.0).clamp(1.0, 600.0);
            } else if let Some(r) = line.strip_prefix("#EXT-X-MEDIA-SEQUENCE:") {
                seq = r.trim().parse().unwrap_or(0);
            } else if line.starts_with("#EXT-X-ENDLIST") {
                pl.end_list = true;
            } else if let Some(r) = line.strip_prefix("#EXT-X-PLAYLIST-TYPE:") {
                playlist_type = r.trim().to_owned();
            } else if let Some(r) = line.strip_prefix("#EXTINF:") {
                pend_dur = r
                    .split(',')
                    .next()
                    .and_then(|d| d.trim().parse::<f64>().ok())
                    .filter(|d| d.is_finite())
                    .unwrap_or(0.0)
                    .clamp(0.0, 3600.0);
                have_inf = true;
            } else if line.starts_with("#EXT-X-DISCONTINUITY")
                && !line.starts_with("#EXT-X-DISCONTINUITY-SEQUENCE")
            {
                pend_disc = true;
            } else if let Some(r) = line.strip_prefix("#EXT-X-BYTERANGE:") {
                let (len, off) = match r.split_once('@') {
                    Some((l, o)) => (
                        l.trim().parse().unwrap_or(0),
                        o.trim().parse().unwrap_or(next_off),
                    ),
                    None => (r.trim().parse().unwrap_or(0), next_off),
                };
                pend_range = Some((off, len));
                next_off = off + len;
            } else if let Some(r) = line.strip_prefix("#EXT-X-KEY:") {
                let a = hls_attrs(r);
                pl.key_method = a.get("METHOD").cloned().unwrap_or_default();
                pl.key_uri = a
                    .get("URI")
                    .map(|u| resolve_url(base, u))
                    .unwrap_or_default();
                iv = a.get("IV").and_then(|v| parse_iv(v));
                if let Some(f) = a.get("KEYFORMAT").filter(|f| *f != "identity") {
                    pl.key_method = format!("DRM:{f}");
                }
            } else if line.starts_with("#EXT-X-MAP:") {
                pl.fmp4 = true;
            } else if let Some(r) = line.strip_prefix("#EXT-X-SESSION-KEY:") {
                let a = hls_attrs(r);
                if let Some(f) = a.get("KEYFORMAT").filter(|f| *f != "identity") {
                    pl.key_method = format!("DRM:{f}");
                }
            }
            continue;
        }
        if let Some(mut v) = pend_v.take() {
            v.uri = resolve_url(base, line);
            pl.variants.push(v);
            continue;
        }
        if !have_inf {
            pend_dur = 0.0;
        }
        if pl.segments.len() < 100_000 {
            pl.segments.push(HlsSegment {
                uri: resolve_url(base, line),
                dur: pend_dur,
                seq,
                discontinuity: pend_disc,
                byte_range: pend_range,
                iv,
            });
        }
        seq += 1;
        pend_disc = false;
        have_inf = false;
        pend_range = None;
    }
    pl.media_sequence = pl.segments.first().map_or(seq, |s| s.seq);
    pl.live = !pl.end_list && playlist_type != "VOD";
    if pl.master && pl.variants.is_empty() && pl.segments.is_empty() && pl.media.is_empty() {
        return Err("the playlist lists no streams".into());
    }
    Ok(pl)
}

/// The variant for a measured throughput (bit/s); `v` sorted by bandwidth; `forced` picks one.
pub fn pick_variant(
    v: &[HlsVariant],
    throughput: f64,
    forced: Option<usize>,
    current: usize,
) -> usize {
    if v.is_empty() {
        return 0;
    }
    let cur = current.min(v.len() - 1);
    if let Some(f) = forced {
        return f.min(v.len() - 1);
    }
    if throughput <= 0.0 {
        return cur;
    }
    // upgrade with 30 % head room, downgrade when the stream no longer fits
    let best = v
        .iter()
        .rposition(|x| x.bandwidth as f64 * 1.3 <= throughput)
        .unwrap_or(0);
    if best > cur || v[cur].bandwidth as f64 * 1.05 > throughput {
        return best;
    }
    cur
}

/// AES-128-CBC with PKCS#7 padding (HLS segments); `None` when the data is not a whole number of blocks or the
/// padding is wrong.
pub fn aes128_cbc_decrypt(key: &[u8; 16], iv: &[u8; 16], data: &[u8]) -> Option<Vec<u8>> {
    use aes::cipher::{BlockModeDecrypt, KeyIvInit, block_padding::Pkcs7};
    let dec = cbc::Decryptor::<aes::Aes128>::new(key.into(), iv.into());
    dec.decrypt_padded_vec::<Pkcs7>(data).ok()
}

/// AES-128-CBC encryption with PKCS#7 padding (for tests).
pub fn aes128_cbc_encrypt(key: &[u8; 16], iv: &[u8; 16], data: &[u8]) -> Vec<u8> {
    use aes::cipher::{BlockModeEncrypt, KeyIvInit, block_padding::Pkcs7};
    let enc = cbc::Encryptor::<aes::Aes128>::new(key.into(), iv.into());
    enc.encrypt_padded_vec::<Pkcs7>(data)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn urls() {
        let u = parse_url("http://user:pw@Example.com:8080/a/b.m3u8?x=1#frag").unwrap();
        assert_eq!(
            (
                u.scheme.as_str(),
                u.host.as_str(),
                u.port,
                u.path.as_str(),
                u.user.as_str()
            ),
            ("http", "Example.com", 8080, "/a/b.m3u8?x=1", "user:pw")
        );
        assert_eq!(parse_url("https://[::1]/x").unwrap().port, 443);
        assert!(parse_url("udp://@239.0.0.1:1234").is_some());
        assert!(parse_url("nothing").is_none());
        assert_eq!(
            resolve_url("http://h/a/b/list.m3u8?q", "seg1.ts"),
            "http://h/a/b/seg1.ts"
        );
        assert_eq!(
            resolve_url("http://h/a/b/list.m3u8", "../c/s.ts"),
            "http://h/a/c/s.ts"
        );
        assert_eq!(resolve_url("http://h:81/a/b", "/x"), "http://h:81/x");
        assert_eq!(resolve_url("https://h/a", "//cdn/y"), "https://cdn/y");
        assert_eq!(resolve_url("http://h/a/b", "http://o/z"), "http://o/z");
        assert_eq!(
            redact_url("http://u:p@h/x?token=abc&a=1"),
            "http://h/x?token=***&a=1"
        );
        assert!(looks_like_stream_url("rtp://239.1.1.1:5000"));
    }

    #[test]
    fn m3u() {
        let t = "\u{FEFF}#EXTM3U url-tvg=\"http://g/guide.xml,http://other\"\r\n#EXTINF:-1 tvg-id=\"one.tv\" tvg-logo=\"http://l/1.png\" group-title=\"News\",One TV\r\n#EXTVLCOPT:http-user-agent=Agent/1\r\nhttp://s/one.m3u8\r\n#EXTGRP:Music\n#EXTINF:0,Two\nrel/two.ts|Referer=http://r&X-Key=v\n#EXTINF:-1,One TV\nhttp://s/one.m3u8\n#EXTINF:-1,Drm\n#KODIPROP:inputstream.adaptive.license_type=widevine\nhttp://s/drm.mpd\nudp://@239.1.1.1:1234\n";
        let pl = parse_m3u(t, "http://base/lists/all.m3u");
        assert_eq!(pl.guide_url, "http://g/guide.xml");
        assert_eq!(pl.channels.len(), 4, "{pl:?}");
        let c = &pl.channels[0];
        assert_eq!(
            (
                c.name.as_str(),
                c.tvg_id.as_str(),
                c.group.as_str(),
                c.user_agent.as_str()
            ),
            ("One TV", "one.tv", "News", "Agent/1")
        );
        let c = &pl.channels[1];
        assert_eq!(
            (c.url.as_str(), c.group.as_str(), c.referer.as_str()),
            ("http://base/lists/rel/two.ts", "Music", "http://r")
        );
        assert_eq!(c.headers, vec![("X-Key".to_owned(), "v".to_owned())]);
        assert!(pl.channels[2].drm);
        assert_eq!(pl.channels[3].name, "239.1.1.1");
        assert_eq!(pl.duplicates_dropped, 1);
        assert!(parse_m3u("#EXTM3U\n#EXT-X-TARGETDURATION:6\n", "http://x/y.m3u8").is_hls_stream);
        let _ = parse_m3u("#EXTINF:-1 a=\"unterminated,b\n\u{1F600}=\"x\n", "");
    }

    #[test]
    fn xmltv() {
        assert_eq!(parse_xmltv_time("20240131203000 +0200"), 1_706_725_800);
        assert_eq!(parse_xmltv_time("20240131"), 1_706_659_200);
        assert_eq!(parse_xmltv_time("bad"), 0);
        let x = r#"<tv><channel id="one.tv"><display-name>One TV</display-name></channel>
            <programme start="20240131200000 +0000" stop="20240131210000 +0000" channel="one.tv"><title lang="en">News &amp; more</title><desc><![CDATA[Daily <b>news</b>]]></desc></programme>
            <programme start="20240131210000 +0000" channel="one.tv"><title>Film</title></programme></tv>"#;
        let g = parse_xmltv(x, 1000);
        assert_eq!(g.programmes, 2);
        assert_eq!(g.names["one.tv"], "One TV");
        let c = Channel {
            name: "one tv".into(),
            ..Default::default()
        };
        let (now, next) = guide_now(&g, &c, 1_706_731_200 + 60);
        assert_eq!(now.unwrap().title, "News & more");
        assert_eq!(now.unwrap().desc, "Daily <b>news</b>");
        assert_eq!(next.unwrap().stop, 1_706_734_800 + 1800);
    }

    #[test]
    fn hls() {
        let m = "#EXTM3U\n#EXT-X-STREAM-INF:BANDWIDTH=800000,RESOLUTION=640x360,CODECS=\"avc1.4d401e,mp4a.40.2\"\nlow/index.m3u8\n#EXT-X-STREAM-INF:BANDWIDTH=3000000,RESOLUTION=1280x720\nhigh/index.m3u8\n#EXT-X-MEDIA:TYPE=AUDIO,GROUP-ID=\"a\",NAME=\"English\",LANGUAGE=\"en\",DEFAULT=YES,URI=\"a/en.m3u8\"\n";
        let p = parse_hls(m, "http://h/live/master.m3u8").unwrap();
        assert!(p.master);
        assert_eq!(p.variants[1].uri, "http://h/live/high/index.m3u8");
        assert_eq!((p.variants[0].w, p.variants[0].h), (640, 360));
        assert_eq!(p.media[0].uri, "http://h/live/a/en.m3u8");
        let s = "#EXTM3U\n#EXT-X-TARGETDURATION:4\n#EXT-X-MEDIA-SEQUENCE:17\n#EXT-X-KEY:METHOD=AES-128,URI=\"key.bin\",IV=0x000102030405060708090a0b0c0d0e0f\n#EXTINF:4.0,\ns17.ts\n#EXT-X-DISCONTINUITY\n#EXTINF:3.5,\n#EXT-X-BYTERANGE:1000@200\ns18.ts\n";
        let p = parse_hls(s, "http://h/x/i.m3u8").unwrap();
        assert!(p.live && !p.master);
        assert_eq!(p.target_duration, 4.0);
        assert_eq!((p.segments[0].seq, p.segments[1].seq), (17, 18));
        assert!(p.segments[1].discontinuity);
        assert_eq!(p.segments[1].byte_range, Some((200, 1000)));
        assert_eq!(p.key_method, "AES-128");
        assert_eq!(p.key_uri, "http://h/x/key.bin");
        assert_eq!(p.segments[0].iv.unwrap()[15], 15);
        assert!(parse_hls("hello", "").is_err());
        let v = vec![
            HlsVariant {
                bandwidth: 1_000_000,
                ..Default::default()
            },
            HlsVariant {
                bandwidth: 3_000_000,
                ..Default::default()
            },
        ];
        assert_eq!(pick_variant(&v, 5e6, None, 0), 1);
        assert_eq!(pick_variant(&v, 2e6, None, 1), 0);
        assert_eq!(pick_variant(&v, 0.0, None, 1), 1);
        assert_eq!(pick_variant(&v, 0.0, Some(9), 0), 1);
        let (k, iv) = ([7u8; 16], [9u8; 16]);
        let e = aes128_cbc_encrypt(&k, &iv, b"hello transport stream");
        assert_eq!(
            aes128_cbc_decrypt(&k, &iv, &e).unwrap(),
            b"hello transport stream"
        );
        assert!(aes128_cbc_decrypt(&k, &iv, &e[..15]).is_none());
    }
}
