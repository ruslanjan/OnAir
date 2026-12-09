// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

pub(super) fn parse_attrs(s: &str) -> (Vec<(String, String)>, Option<usize>) {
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

pub(super) fn xml_decode(s: &str) -> String {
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
