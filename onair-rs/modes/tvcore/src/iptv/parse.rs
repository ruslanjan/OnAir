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

mod parse_hls;
mod parse_m3u;
pub use parse_hls::*;
pub use parse_m3u::*;

#[cfg(test)]
mod tests;
