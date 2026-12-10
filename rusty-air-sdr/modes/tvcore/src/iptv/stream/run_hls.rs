// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Ctx {
    // ---- HLS ----
    pub(super) fn run_hls(&self, start_url: &str, first: &str) -> Attempt {
        self.set_kind("HLS");
        let mut pl = parse_hls(first, start_url).map_err(fatal)?;
        let master = pl.master;
        let mut vars: Vec<HlsVariant> = Vec::new();
        let mut cur = 0usize;
        let mut media_url = start_url.to_owned();
        if master {
            vars = pl.variants.clone();
            vars.sort_by_key(|v| v.bandwidth);
            if vars.is_empty() {
                return Err(fatal("the playlist lists no video streams"));
            }
            let (mut at, mut st) = (Vec::new(), Vec::new());
            for m in &pl.media {
                let nm = if m.lang.is_empty() {
                    m.name.clone()
                } else {
                    format!("{} ({})", m.name, m.lang)
                };
                match m.typ.as_str() {
                    "AUDIO" => at.push(nm),
                    "SUBTITLES" | "CLOSED-CAPTIONS" => st.push(nm),
                    _ => {}
                }
            }
            {
                let mut i = lock(&self.info);
                i.variants = vars.clone();
                i.audio_tracks = at;
                i.subtitle_tracks = st;
            }
            // start near 2.5 Mbit/s, then adapt from the measured speed
            cur = (vars.len() - 1) / 2;
            if let Some(i) = vars.iter().rposition(|v| v.bandwidth <= 2_500_000) {
                cur = i;
            }
        }
        let mut thr = 0.0f64;
        let mut last_seq: i64 = -1;
        let mut started = false;
        let mut key: Option<(String, [u8; 16])> = None;
        let mut last_change = Instant::now();
        let mut fails = 0;
        let (mut last_count, mut last_first) = (0usize, -1i64);
        loop {
            if self.stopped() {
                return Ok(End::Stopped);
            }
            let forced = self.forced.load(Ordering::Relaxed);
            let forced = (forced >= 0).then_some(forced as usize);
            if master {
                cur = pick_variant(&vars, thr, forced, cur);
                media_url = vars[cur].uri.clone();
                {
                    let mut i = lock(&self.info);
                    i.variant = Some(cur);
                }
                let text = self
                    .fetch_text(&media_url)
                    .map_err(|e| retry(format!("could not load the stream's playlist: {e}")))?;
                let m = parse_hls(&text, &media_url).map_err(fatal)?;
                if m.master {
                    return Err(fatal(
                        "the playlist points to another list of playlists, which RustyAirSDR does not follow",
                    ));
                }
                pl = m;
            }
            if !pl.key_method.is_empty() && pl.key_method != "NONE" && pl.key_method != "AES-128" {
                lock(&self.info).drm = true;
                return Err(fatal(
                    if pl.key_method.starts_with("DRM:") || pl.key_method.starts_with("SAMPLE-AES")
                    {
                        format!(
                            "this stream is protected by DRM ({}). RustyAirSDR does not open DRM protected streams.",
                            pl.key_method
                        )
                    } else {
                        format!("unknown encryption method {}", pl.key_method)
                    },
                ));
            }
            if pl.fmp4 {
                return Err(fatal(
                    "this stream uses fragmented MP4 segments (CMAF), which RustyAirSDR cannot play yet. Streams with MPEG-TS segments work.",
                ));
            }
            if pl.segments.is_empty() && pl.end_list {
                return Ok(End::Ended("the stream has ended".into()));
            }
            if last_seq >= 0 && pl.segments.last().is_some_and(|s| s.seq < last_seq) {
                last_seq = pl.segments.first().map_or(-1, |s| s.seq - 1); // the numbering restarted
            }
            let mut todo: Vec<&HlsSegment> =
                pl.segments.iter().filter(|s| s.seq > last_seq).collect();
            if !started && pl.live && self.opt.live_edge_start && todo.len() > 3 {
                todo.drain(..todo.len() - 3);
            }
            if !todo.is_empty() {
                last_change = Instant::now();
            }
            let mut switch = false;
            for sg in todo {
                if self.stopped() {
                    return Ok(End::Stopped);
                }
                let mut iv = [0u8; 16];
                let enc = pl.key_method == "AES-128" && !pl.key_uri.is_empty();
                if enc {
                    if key.as_ref().is_none_or(|(u, _)| *u != pl.key_uri) {
                        let kb = self
                            .fetch(&pl.key_uri, None, 1024)
                            .map_err(|e| retry(format!("could not load the AES-128 key: {e}")))?;
                        let k: [u8; 16] = kb.as_slice().try_into().map_err(|_| {
                            fatal(
                                "the AES-128 key is not 16 bytes (the key server may need a login)",
                            )
                        })?;
                        key = Some((pl.key_uri.clone(), k));
                    }
                    iv = sg.iv.unwrap_or_else(|| {
                        let mut v = [0u8; 16];
                        v[8..].copy_from_slice(&(sg.seq as u64).to_be_bytes());
                        v
                    });
                }
                let range = sg.byte_range.map(|(o, l)| {
                    (
                        "Range".to_owned(),
                        format!("bytes={o}-{}", (o + l).saturating_sub(1)),
                    )
                });
                let t0 = Instant::now();
                let mut data = match self.fetch(&sg.uri, range, MAX_SEGMENT) {
                    Ok(d) => d,
                    Err(e) => {
                        if self.stopped() {
                            return Ok(End::Stopped);
                        }
                        fails += 1;
                        last_seq = sg.seq; // skip it: one missing segment must not stop the picture
                        self.set(
                            StreamState::Buffering,
                            &format!("segment {} failed: {e}", sg.seq),
                        );
                        if fails >= 5 {
                            return Err(retry(format!("segments keep failing: {e}")));
                        }
                        continue;
                    }
                };
                fails = 0;
                let dt = t0.elapsed().as_secs_f64().max(0.001);
                let bps = data.len() as f64 * 8.0 / dt;
                thr = if thr <= 0.0 {
                    bps
                } else {
                    0.6 * thr + 0.4 * bps
                };
                lock(&self.info).measured_bps = thr;
                if enc {
                    let k = key.as_ref().map(|k| k.1).unwrap_or_default();
                    data = aes128_cbc_decrypt(&k, &iv, &data).ok_or_else(|| {
                        fatal("could not decrypt a segment (wrong key or damaged data)")
                    })?;
                }
                if data.is_empty() || (data[0] != 0x47 && data.len() > 188 && data[188] != 0x47) {
                    if data.len() >= 8 && &data[4..8] == b"ftyp" {
                        return Err(fatal(
                            "this stream uses MP4 segments, which RustyAirSDR cannot play yet. Streams with MPEG-TS segments work.",
                        ));
                    }
                    if data.starts_with(b"ID3") {
                        return Err(fatal(
                            "this is an audio-only stream (AAC/MP3 segments); RustyAirSDR plays HLS streams with MPEG-TS segments.",
                        ));
                    }
                    if data.len() > 188 {
                        return Err(fatal(
                            "the segments are not MPEG-TS (the first bytes do not look like a transport stream)",
                        ));
                    }
                }
                let mut al = TsAligner::new();
                let mut out = Vec::new();
                al.feed(&data, &mut out);
                last_seq = sg.seq;
                if !started {
                    started = true;
                    self.set(StreamState::Playing, "");
                }
                let dur = if sg.dur > 0.0 {
                    sg.dur
                } else {
                    pl.target_duration
                };
                if !self.send_packets(&out, dur, sg.discontinuity) {
                    return Ok(End::Stopped);
                }
                if master {
                    let f = self.forced.load(Ordering::Relaxed);
                    let f = (f >= 0).then_some(f as usize);
                    if pick_variant(&vars, thr, f, cur) != cur {
                        switch = true;
                        break;
                    }
                }
            }
            if switch {
                continue;
            }
            if !pl.live {
                if pl.segments.iter().any(|s| s.seq > last_seq) {
                    continue;
                }
                return Ok(End::Ended("the stream has ended".into()));
            }
            let first = pl.segments.first().map_or(-1, |s| s.seq);
            if pl.segments.len() == last_count && first == last_first {
                let idle = last_change.elapsed().as_secs_f64();
                if idle > (pl.target_duration * 5.0).max(30.0) {
                    return Err(retry(format!(
                        "the playlist has not changed for {idle:.0} seconds (the stream seems to have stopped)"
                    )));
                }
            }
            last_count = pl.segments.len();
            last_first = first;
            if !self.sleep(Duration::from_secs_f64((pl.target_duration / 2.0).max(0.5))) {
                return Ok(End::Stopped);
            }
            if !master {
                let text = self
                    .fetch_text(&media_url)
                    .map_err(|e| retry(format!("could not reload the playlist: {e}")))?;
                pl = parse_hls(&text, &media_url).map_err(fatal)?;
            }
        }
    }
}
