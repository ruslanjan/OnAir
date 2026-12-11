// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Internet TV end to end, against a small HTTP server and UDP sender on 127.0.0.1 only.

use super::parse::aes128_cbc_encrypt;
use super::stream::{StreamOptions, StreamState};
use super::*;
use crate::tsgen::{TsGen, TsGenConfig};
use std::io::{BufRead, BufReader, Write};
use std::net::{TcpListener, UdpSocket};
use std::time::{Duration, Instant};

type Routes = Vec<(String, &'static str, Vec<u8>)>;

/// Serve `routes` (path, content type, body) on 127.0.0.1; returns the port. Range requests are answered.
fn serve(make: impl FnOnce(u16) -> Routes) -> u16 {
    let l = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = l.local_addr().unwrap().port();
    let routes = std::sync::Arc::new(make(port));
    std::thread::spawn(move || {
        for c in l.incoming() {
            let Ok(mut c) = c else { continue };
            let routes = routes.clone();
            std::thread::spawn(move || {
                let mut r = BufReader::new(c.try_clone().unwrap());
                let mut line = String::new();
                if r.read_line(&mut line).is_err() {
                    return;
                }
                let path = line.split_whitespace().nth(1).unwrap_or("/").to_owned();
                let mut range = None;
                loop {
                    let mut h = String::new();
                    if r.read_line(&mut h).unwrap_or(0) == 0 || h.trim().is_empty() {
                        break;
                    }
                    if let Some(v) = h.to_ascii_lowercase().strip_prefix("range: bytes=") {
                        let (a, b) = v.trim().split_once('-').unwrap();
                        range = Some((a.parse::<usize>().unwrap(), b.parse::<usize>().unwrap()));
                    }
                }
                let Some((_, ct, body)) = routes.iter().find(|(p, _, _)| *p == path) else {
                    let _ = c.write_all(
                        b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n",
                    );
                    return;
                };
                let (status, body) = match range {
                    Some((a, b)) => ("206 Partial Content", &body[a..=b.min(body.len() - 1)]),
                    None => ("200 OK", &body[..]),
                };
                let head = format!(
                    "HTTP/1.1 {status}\r\nContent-Type: {ct}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                    body.len()
                );
                let _ = c.write_all(head.as_bytes());
                let _ = c.write_all(body);
            });
        }
    });
    port
}

fn ts_bytes(seconds: f64) -> Vec<u8> {
    TsGen::new(TsGenConfig::default())
        .packets_for(seconds)
        .iter()
        .flatten()
        .copied()
        .collect()
}

#[derive(Default)]
struct Collected {
    decodes: Vec<String>,
    audio: Vec<f32>,
    text: Vec<String>,
    tables: Vec<TableOut>,
}

/// Feed silent blocks of `block` samples until `done` holds or `wall` passes; returns what came out.
fn run(
    rx: &mut IptvReceiver,
    block: usize,
    wall: f64,
    mut done: impl FnMut(&Collected) -> bool,
) -> Collected {
    let mut c = Collected::default();
    let zeros = vec![Complex32::new(0.0, 0.0); block];
    let t0 = Instant::now();
    let mut since_sleep = 0usize;
    while t0.elapsed().as_secs_f64() < wall {
        let mut out = RxOutput::default();
        rx.process(&zeros, &mut out);
        let got = out.audio.is_some();
        c.decodes.extend(out.decodes.into_iter().map(|d| d.summary));
        if let Some(a) = out.audio {
            c.audio.extend_from_slice(&a.samples);
        }
        c.text.extend(out.text.into_iter().map(|t| t.text));
        c.tables.extend(out.tables);
        if done(&c) {
            break;
        }
        since_sleep += block;
        // run at about ten times real time so that the reader keeps up
        if !got || since_sleep >= 4800 {
            std::thread::sleep(Duration::from_micros(
                (since_sleep as f64 / RATE * 1e5) as u64,
            ));
            since_sleep = 0;
        }
    }
    c
}

fn tone(a: &[f32], hz: f32) -> f32 {
    let tail = &a[a.len().saturating_sub(24000)..];
    rusty_air_sdr_dsp::goertzel::tone_amplitude(tail, 48000.0, hz)
}

fn quick() -> StreamOptions {
    StreamOptions {
        max_retries: Some(0),
        udp_timeout: Duration::from_secs(5),
        ..Default::default()
    }
}

#[test]
fn m3u_list_hls_with_aes_and_guide_then_plain_ts() {
    let seg_data = ts_bytes(6.0);
    // split at packet boundaries into three 2 s segments
    let n = seg_data.len() / 188;
    let segs: Vec<Vec<u8>> = (0..3)
        .map(|i| seg_data[i * n / 3 * 188..(i + 1) * n / 3 * 188].to_vec())
        .collect();
    let key = [0x5Au8; 16];
    let now = now_utc();
    let t = |s: i64| {
        let d = s.div_euclid(86400);
        let (y, m, dd) = civil(d);
        let r = s.rem_euclid(86400);
        format!(
            "{y:04}{m:02}{dd:02}{:02}{:02}{:02} +0000",
            r / 3600,
            r / 60 % 60,
            r % 60
        )
    };
    let guide = format!(
        "<tv><channel id=\"one\"><display-name>HLS One</display-name></channel><programme start=\"{}\" stop=\"{}\" channel=\"one\"><title>Morning news</title></programme></tv>",
        t(now - 600),
        t(now + 600)
    );
    let port = serve(move |port| {
        let mut r: Routes = vec![
            (
                "/list.m3u".into(),
                "audio/x-mpegurl",
                format!(
                    "#EXTM3U url-tvg=\"http://127.0.0.1:{port}/guide.xml\"\n#EXTINF:-1 tvg-id=\"one\" group-title=\"Test\",HLS One\nhls/master.m3u8\n#EXTINF:-1,Plain TS\nhttp://127.0.0.1:{port}/live.ts\n"
                )
                .into_bytes(),
            ),
            (
                "/hls/master.m3u8".into(),
                "application/vnd.apple.mpegurl",
                b"#EXTM3U\n#EXT-X-STREAM-INF:BANDWIDTH=400000\nlow/index.m3u8\n#EXT-X-STREAM-INF:BANDWIDTH=900000,RESOLUTION=320x240\nhigh/index.m3u8\n".to_vec(),
            ),
            ("/guide.xml".into(), "text/xml", guide.into_bytes()),
            ("/live.ts".into(), "video/mp2t", ts_bytes(4.0)),
            ("/hls/high/key.bin".into(), "application/octet-stream", key.to_vec()),
        ];
        let mut pl_low =
            "#EXTM3U\n#EXT-X-TARGETDURATION:2\n#EXT-X-MEDIA-SEQUENCE:5\n#EXT-X-PLAYLIST-TYPE:VOD\n"
                .to_owned();
        let mut pl_high = format!("{pl_low}#EXT-X-KEY:METHOD=AES-128,URI=\"key.bin\"\n");
        for (i, s) in segs.iter().enumerate() {
            let seq = 5 + i as u64;
            pl_low += &format!("#EXTINF:2.0,\ns{i}.ts\n");
            pl_high += &format!("#EXTINF:2.0,\ns{i}.ts\n");
            let mut iv = [0u8; 16];
            iv[8..].copy_from_slice(&seq.to_be_bytes());
            r.push((format!("/hls/low/s{i}.ts"), "video/mp2t", s.clone()));
            r.push((
                format!("/hls/high/s{i}.ts"),
                "video/mp2t",
                aes128_cbc_encrypt(&key, &iv, s),
            ));
        }
        pl_low += "#EXT-X-ENDLIST\n";
        pl_high += "#EXT-X-ENDLIST\n";
        r.push((
            "/hls/low/index.m3u8".into(),
            "application/vnd.apple.mpegurl",
            pl_low.into_bytes(),
        ));
        r.push((
            "/hls/high/index.m3u8".into(),
            "application/vnd.apple.mpegurl",
            pl_high.into_bytes(),
        ));
        r
    });
    let mut rx = IptvReceiver::new();
    rx.set_stream_options(quick());
    rx.set_param("url", &format!("http://127.0.0.1:{port}/list.m3u"))
        .unwrap();
    let have_guide = |c: &Collected| {
        c.tables
            .iter()
            .any(|t| t.key == "channels" && t.rows.first().is_some_and(|r| r[3] == "Morning news"))
    };
    let c = run(&mut rx, 4800, 20.0, |c| {
        c.audio.len() > 48000 * 4 && have_guide(c)
    });
    assert_eq!(rx.playlist().map(|p| p.channels.len()), Some(2));
    assert!(
        c.decodes.iter().any(|d| d.contains("RustyAirSDR One")),
        "{:?} {:?}",
        c.decodes,
        c.text
    );
    assert!(c.audio.len() > 48000 * 4, "{} {:?}", c.audio.len(), c.text);
    assert!(tone(&c.audio, 400.0) > 0.02, "{}", tone(&c.audio, 400.0));
    assert!(
        have_guide(&c),
        "{:?} {:?}",
        c.tables.iter().rfind(|t| t.key == "channels"),
        c.text
    );
    let info = rx.stream_info().unwrap();
    assert_eq!(info.kind, "HLS");
    assert_eq!(info.variant, Some(1), "the AES-128 variant");
    assert!(rx.status().text.contains("HLS One"), "{}", rx.status().text);

    // the second channel: a TS file over HTTP; then the low variant forced
    rx.set_param("channel", "2").unwrap();
    let c = run(&mut rx, 4096, 20.0, |c| c.audio.len() > 48000 * 3);
    assert!(c.audio.len() > 48000 * 3, "{:?}", c.text);
    assert!(tone(&c.audio, 400.0) > 0.02);
    assert_eq!(rx.stream_info().unwrap().kind, "MPEG-TS file over HTTP");
    assert!(rx.set_param("channel", "3").is_err());
    rx.set_param("variant", "1").unwrap();
    rx.set_param("channel", "1").unwrap();
    let c = run(&mut rx, 4800, 20.0, |c| c.audio.len() > 48000 * 2);
    assert!(c.audio.len() > 48000 * 2, "{:?}", c.text);
    assert_eq!(rx.stream_info().unwrap().variant, Some(0));
}

/// Days since 1970 to a civil date.
fn civil(z: i64) -> (i64, u32, u32) {
    let z = z + 719468;
    let era = z.div_euclid(146097);
    let doe = z - era * 146097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    (yoe + era * 400 + i64::from(m <= 2), m, d)
}

#[test]
fn udp_and_rtp() {
    for rtp in [false, true] {
        let port = UdpSocket::bind("127.0.0.1:0")
            .unwrap()
            .local_addr()
            .unwrap()
            .port();
        let mut rx = IptvReceiver::new();
        rx.set_stream_options(quick());
        let scheme = if rtp { "rtp" } else { "udp" };
        rx.set_param("url", &format!("{scheme}://127.0.0.1:{port}"))
            .unwrap();
        let t0 = Instant::now();
        while rx.stream_info().unwrap().state != StreamState::Buffering
            && t0.elapsed() < Duration::from_secs(5)
        {
            std::thread::sleep(Duration::from_millis(5));
        }
        let data = ts_bytes(4.0);
        std::thread::spawn(move || {
            let s = UdpSocket::bind("127.0.0.1:0").unwrap();
            for (i, d) in data.chunks(7 * 188).enumerate() {
                let mut pk = Vec::new();
                if rtp {
                    pk.extend_from_slice(&[
                        0x80,
                        33,
                        (i >> 8) as u8,
                        i as u8,
                        0,
                        0,
                        0,
                        0,
                        1,
                        2,
                        3,
                        4,
                    ]);
                }
                pk.extend_from_slice(d);
                let _ = s.send_to(&pk, ("127.0.0.1", port));
                std::thread::sleep(Duration::from_micros(300));
            }
        });
        let c = run(&mut rx, 4800, 15.0, |c| c.audio.len() > 48000 * 3);
        assert!(
            c.decodes.iter().any(|d| d.contains("RustyAirSDR Two")),
            "{scheme}: {:?} {:?}",
            c.decodes,
            c.text
        );
        assert!(c.audio.len() > 48000 * 3, "{scheme}: {}", c.audio.len());
        let info = rx.stream_info().unwrap();
        assert_eq!(info.kind, if rtp { "RTP" } else { "UDP" });
    }
}

#[test]
fn file_block_sizes_and_pacing() {
    let path = std::env::temp_dir().join(format!("rusty-air-sdr-iptv-test-{}.ts", std::process::id()));
    std::fs::write(&path, ts_bytes(4.0)).unwrap();
    let mut results = Vec::new();
    for block in [1usize, 37, 4096] {
        let mut rx = IptvReceiver::new();
        rx.set_param("url", path.to_str().unwrap()).unwrap();
        let c = run(&mut rx, block, 30.0, |c| {
            c.decodes.len() >= 2 && c.audio.len() > 48000
        });
        let mut d = c.decodes.clone();
        d.sort();
        results.push(d);
    }
    assert_eq!(
        results[0],
        ["Service 1: RustyAirSDR One (TV)", "Service 2: RustyAirSDR Two (radio)"]
    );
    assert_eq!(results[0], results[1]);
    assert_eq!(results[1], results[2]);

    // pacing: 2 s of samples play about 2 s of the file (it is read faster than that)
    let mut rx = IptvReceiver::new();
    rx.set_param("url", &format!("file://{}", path.display()))
        .unwrap();
    std::thread::sleep(Duration::from_millis(300));
    let zeros = vec![Complex32::new(0.0, 0.0); 4800];
    let mut audio = 0;
    for _ in 0..20 {
        let mut out = RxOutput::default();
        rx.process(&zeros, &mut out);
        audio += out.audio.map_or(0, |a| a.samples.len());
    }
    assert!(audio < 48000 * 3, "{audio}");
    assert!(audio > 48000, "{audio}");
    let _ = std::fs::remove_file(&path);
}

#[test]
fn demo_and_refusals() {
    let mut rx = IptvReceiver::new();
    rx.set_param("url", "demo:").unwrap();
    let c = run(&mut rx, 4800, 10.0, |c| c.audio.len() > 48000 * 2);
    assert!(tone(&c.audio, 400.0) > 0.02);
    assert!(rx.status().locked, "{:?}", rx.status());

    let port = serve(|_| {
        vec![
            ("/page".into(), "text/html", b"<html><body>hello</body></html>".to_vec()),
            ("/drm.m3u8".into(), "application/vnd.apple.mpegurl", b"#EXTM3U\n#EXT-X-TARGETDURATION:2\n#EXT-X-KEY:METHOD=SAMPLE-AES,URI=\"skd://x\",KEYFORMAT=\"com.apple.streamingkeydelivery\"\n#EXTINF:2,\na.ts\n".to_vec()),
            ("/fmp4.m3u8".into(), "application/vnd.apple.mpegurl", b"#EXTM3U\n#EXT-X-TARGETDURATION:2\n#EXT-X-MAP:URI=\"init.mp4\"\n#EXTINF:2,\na.m4s\n".to_vec()),
        ]
    });
    for (path, want) in [
        ("/page", "web page"),
        ("/drm.m3u8", "DRM"),
        ("/fmp4.m3u8", "MP4"),
        ("/missing", "404"),
    ] {
        let mut rx = IptvReceiver::new();
        rx.set_stream_options(quick());
        rx.set_param("url", &format!("http://127.0.0.1:{port}{path}"))
            .unwrap();
        let t0 = Instant::now();
        let st = loop {
            let mut out = RxOutput::default();
            rx.process(&[], &mut out);
            let i = rx.stream_info().unwrap();
            if i.state == StreamState::Error || t0.elapsed() > Duration::from_secs(10) {
                break i;
            }
            std::thread::sleep(Duration::from_millis(5));
        };
        assert_eq!(st.state, StreamState::Error, "{path}: {st:?}");
        assert!(st.message.contains(want), "{path}: {}", st.message);
        assert!(rx.status().text.contains(want), "{}", rx.status().text);
    }
    let mut rx = IptvReceiver::new();
    rx.set_param("url", "ftp://127.0.0.1/x").unwrap();
    std::thread::sleep(Duration::from_millis(200));
    assert!(rx.stream_info().unwrap().message.contains("ftp"));
}

#[test]
fn junk_input_and_settings() {
    let mut rx = IptvReceiver::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    rx.process(&[Complex32::new(f32::NAN, f32::INFINITY); 1000], &mut out);
    let mut s = 1u32;
    let noise: Vec<Complex32> = (0..10000)
        .map(|_| {
            s = s.wrapping_mul(1_103_515_245).wrapping_add(12345);
            Complex32::new((s >> 16) as f32 / 65536.0 - 0.5, 0.1)
        })
        .collect();
    rx.process(&noise, &mut out);
    assert!(out.audio.is_none() && out.decodes.is_empty());
    assert!(rx.status().text.contains("no address"));
    assert!(rx.set_param("channel", "0").is_err());
    assert!(rx.set_param("channel", "x").is_err());
    assert!(rx.set_param("variant", "9").is_err());
    assert!(rx.set_param("url", "bad://").is_err());
    assert!(rx.set_param("nothing", "1").is_err());
    rx.set_param("variant", "auto").unwrap();
    rx.set_param("service", "1").unwrap();
    for p in rx.params() {
        assert!(p.kind.check(&p.value).is_ok(), "{p:?}");
    }
    // a file of junk plays nothing and does not panic
    let path = std::env::temp_dir().join(format!("rusty-air-sdr-iptv-junk-{}.ts", std::process::id()));
    let mut j: Vec<u8> = (0..200_000u32)
        .map(|i| (i.wrapping_mul(2_654_435_761) >> 13) as u8)
        .collect();
    for k in (0..j.len()).step_by(188) {
        j[k] = 0x47;
    }
    std::fs::write(&path, &j).unwrap();
    rx.set_param("url", path.to_str().unwrap()).unwrap();
    let _ = run(&mut rx, 4096, 1.0, |_| false);
    let _ = std::fs::remove_file(&path);
    let mut g = SilentGen;
    let mut b = vec![Complex32::new(1.0, 1.0); 64];
    g.generate(&mut b);
    assert!(b.iter().all(|c| c.norm() == 0.0));
}
