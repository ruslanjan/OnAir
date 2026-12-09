// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
