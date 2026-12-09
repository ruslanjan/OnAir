// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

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
