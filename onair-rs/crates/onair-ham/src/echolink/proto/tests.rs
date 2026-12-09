// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from the OnAir C++ `core/src/echolink/el_proto.cpp`. The layouts follow SvxLink's echolib (EchoLinkDirectory.cpp,
// EchoLinkQso.cpp, rtpacket.cpp; GPL-2.0-or-later, Tobias Blomberg SM0SVX); see THIRD_PARTY.md. The tests check these layouts against
// local fakes only, never against the real servers.

use super::*;

#[test]
fn sdes_and_bye_bytes() {
    let s = make_sdes("LY1ABC", "Kris", "");
    // hand-built from SvxLink's rtp_make_sdes: empty RR, SDES header, items, END, padding
    let mut want = vec![0xC0, 201, 0, 1, 0, 0, 0, 0, 0xC1, 0xCA, 0, 0, 0, 0, 0, 0];
    for (t, x) in [
        (1u8, "CALLSIGN"),
        (2, "LY1ABC         Kris"),
        (3, "CALLSIGN"),
        (4, "08:30"),
    ] {
        want.push(t);
        want.push(x.len() as u8);
        want.extend_from_slice(x.as_bytes());
    }
    want.extend_from_slice(&[0, 0]);
    while (want.len() - 8) & 3 != 0 {
        want.push(0);
    }
    let len = (want.len() - 8) / 4 - 1;
    want[10] = (len >> 8) as u8;
    want[11] = len as u8;
    assert_eq!(s, want);
    assert!(is_rtcp_sdes(&s) && !is_rtcp_bye(&s));
    let nm = sdes_item(&s, 2).unwrap();
    assert_eq!(nm, "LY1ABC         Kris");
    assert_eq!(split_sdes_name(&nm), Some(("LY1ABC".into(), "Kris".into())));
    assert!(sdes_item(&s, 8).is_none());
    assert_eq!(
        sdes_item(&make_sdes("LY1ABC-L", "Link", "SPEEX"), 8).as_deref(),
        Some("SPEEX")
    );
    let b = make_bye();
    assert_eq!(
        b,
        vec![
            0xC0, 201, 0, 1, 0, 0, 0, 0, 0xC1, 0xCB, 0, 3, 0, 0, 0, 0, 7, b'j', b'a', b'n', b'2',
            b'0', b'0', b'2'
        ]
    );
    assert!(is_rtcp_bye(&b) && !is_rtcp_sdes(&b));
    // truncations and random bytes: no panic
    for n in 0..s.len() {
        if let Some(t) = sdes_item(&s[..n], 2) {
            assert!(t.len() <= n);
        }
    }
    let mut x = 9u64;
    for it in 0..20000 {
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        let mut r: Vec<u8> = (0..(x % 80) as usize)
            .map(|i| (x >> (i % 56)) as u8)
            .collect();
        if !r.is_empty() && it & 1 == 1 {
            r[0] = 0xC0;
        }
        let _ = (
            sdes_item(&r, 2),
            is_rtcp_bye(&r),
            parse_audio_packet(&r),
            parse_info_packet(&r),
            parse_chat_packet(&r),
        );
    }
}

#[test]
fn audio_and_text_packets() {
    let mut fr = [[0u8; FRAME_BYTES]; FRAMES_PER_PACKET];
    for (f, x) in fr.iter_mut().enumerate() {
        for (i, b) in x.iter_mut().enumerate() {
            *b = (f * 40 + i) as u8;
        }
    }
    let p = make_audio_packet(0x1234, &fr);
    assert_eq!(p.len(), 144);
    assert_eq!(classify_audio_port(&p), AudioPortKind::Audio);
    let (seq, got) = parse_audio_packet(&p).unwrap();
    assert_eq!(seq, 0x1234);
    assert_eq!(got, fr.to_vec());
    let mut sp = p.clone();
    sp[1] = 0x96;
    assert!(parse_audio_packet(&sp).is_none());
    let i = make_info_packet("line 1\nline 2");
    assert_eq!(classify_audio_port(&i), AudioPortKind::Info);
    assert_eq!(parse_info_packet(&i).as_deref(), Some("line 1\nline 2"));
    let c = make_chat_packet("LY1ABC", "hello\r\nthere");
    assert_eq!(&c[..], b"oNDATALY1ABC>hellothere\r\n\0");
    assert_eq!(parse_chat_packet(&c).as_deref(), Some("LY1ABC>hellothere"));
}

#[test]
fn directory_commands_and_list() {
    let l = login_command(
        "ly1abc",
        "pw\r",
        DirStatus::Online,
        "08:30",
        "Vilnius\r\n KO24 0123456789012345678901234",
    );
    let mut want = b"lLY1ABC\xAC\xACpw\rONLINE3.38(08:30)\r".to_vec();
    want.extend_from_slice(b"Vilnius KO24 01234567890123\r");
    assert_eq!(l, want);
    assert!(!login_command_redacted("ly1abc", DirStatus::Busy, "08:30", "x").contains("pw"));
    assert!(valid_callsign("LY1ABC") && valid_callsign("LY1ABC-L") && valid_callsign("*ECHOTEST*"));
    assert!(!valid_callsign("ly1abc") && !valid_callsign("ABC") && !valid_callsign("LY1ABC-X"));
    let text = b"@@@\n4\nLY1ABC\nKris [ON 08:30]\n12345\n1.2.3.4\n.\nsep\n0\n0\n*ECHOTEST*\nTest server [BUSY 09:00]\n9999\n5.6.7.8\n \nHello\n0\n0\nLY2X-L\nLink\n42\n9.9.9.9\n+++";
    let mut p = StationListParser::new();
    for c in text.chunks(5) {
        p.feed(c);
    }
    assert!(p.done(), "{:?}", p.st);
    let s = p.stations();
    assert_eq!(s.len(), 3);
    assert_eq!(
        (
            s[0].call.as_str(),
            s[0].description.as_str(),
            s[0].time.as_str(),
            s[0].id
        ),
        ("LY1ABC", "Kris", "08:30", 12345)
    );
    assert!(s[0].online && !s[0].busy);
    assert_eq!(s[1].kind, StationKind::Conference);
    assert!(s[1].busy);
    assert_eq!(s[2].kind, StationKind::Link);
    assert_eq!(p.message(), "Hello\n");
    assert_eq!(search_stations(s, "test", 0).len(), 1);
    assert_eq!(
        search_stations(s, "", 1 << StationKind::Link as u32).len(),
        1
    );
    assert_eq!(search_stations(s, "1234", 0).len(), 1);
    let mut bad = StationListParser::new();
    bad.feed(b"HTTP/1.1 200 OK\n");
    assert!(bad.failed());
}
