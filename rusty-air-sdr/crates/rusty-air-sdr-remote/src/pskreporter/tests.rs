// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use std::collections::BTreeSet;

fn mk(call: &str, f: u32, snr: i32, t: i64, mode: &str, loc: &str) -> Spot {
    Spot {
        call: call.into(),
        freq_hz: f,
        snr,
        time: t,
        mode: mode.into(),
        locator: loc.into(),
    }
}

fn rx() -> Receiver {
    Receiver {
        call: "LY1ABC".into(),
        locator: "KO24ab".into(),
        software: "RustyAirSDR 0.2.4".into(),
        antenna: "dipole".into(),
    }
}

// The checks of the C++ tests/net/test_pskreporter.cpp.
#[test]
fn encoder_against_cpp_vectors() {
    let sp = vec![
        mk("DL1XYZ", 14074500, -12, 1700000000, "FT8", "KO24"),
        mk("W1AW", 7075123, 5, 1700000001, "FT4", ""),
        mk("JA1ZZZ", 14074800, -30, 1700000002, "WSPR", "KO24"),
    ];
    let mut pkt = Vec::new();
    assert_eq!(
        encode_packet(&mut pkt, &rx(), &sp, 0, 1700000010, 7, 0xDEADBEEF, true),
        3
    );
    assert!(pkt.len() % 4 == 0 && pkt.len() < MAX_PACKET);
    assert_eq!(&pkt[..2], &[0, 0x0A]);
    assert_eq!(u16::from_be_bytes([pkt[2], pkt[3]]) as usize, pkt.len());
    assert_eq!(&pkt[16..22], &[0, 3, 0, 0x2C, 0x99, 0x92]);
    assert_eq!(pkt[23], 4);
    let s = 16 + 0x2C;
    assert!(
        pkt[s + 1] == 2
            && pkt[s + 3] == 0x3C
            && pkt[s + 4] == 0x99
            && pkt[s + 5] == 0x93
            && pkt[s + 7] == 7
    );
    let d = decode_packet(&pkt).unwrap();
    assert!(d.has_templates && d.seq == 7 && d.stream_id == 0xDEADBEEF && d.time == 1700000010);
    assert_eq!(d.rx, rx());
    assert_eq!(d.spots, sp);
    let mut p2 = Vec::new();
    encode_packet(&mut p2, &rx(), &sp, 0, 1700000010, 10, 1, false);
    assert_eq!(p2.len() + 0x2C + 0x3C, pkt.len());
    let d2 = decode_packet(&p2).unwrap();
    assert!(!d2.has_templates && d2.spots.len() == 3);
    encode_packet(&mut p2, &rx(), &[], 0, 1, 0, 1, false);
    let d3 = decode_packet(&p2).unwrap();
    assert!(d3.spots.is_empty() && d3.rx.call == "LY1ABC");
    // 300 spots over several packets, none lost.
    let big: Vec<Spot> = (0..300)
        .map(|i| {
            mk(
                &format!("DL{}ABC", i % 10),
                14074000 + i,
                i as i32 % 40 - 30,
                1700000000 + i64::from(i),
                "FT8",
                "JO62ab",
            )
        })
        .collect();
    let (mut at, mut pk) = (0, 0);
    while at < big.len() {
        let k = encode_packet(&mut pkt, &rx(), &big, at, 1700000100, at as u32, 5, pk == 0);
        assert!(k > 0 && pkt.len() <= MAX_PACKET);
        let d = decode_packet(&pkt).unwrap();
        assert!(d.spots.len() == k && d.spots[0].freq_hz == big[at].freq_hz);
        at += k;
        pk += 1;
    }
    assert!(pk >= 3);
    encode_packet(&mut pkt, &rx(), &sp, 0, 1, 0, 1, true);
    assert!(decode_packet(&pkt[..pkt.len() - 4]).is_none());
    assert!(decode_packet(&[]).is_none());
}

#[test]
fn batcher_and_validators() {
    let mut b = Batcher::new(300, 5, 600);
    assert!(b.add(&mk("DL1XYZ", 14074500, -5, 1000, "FT8", ""), 1000));
    assert!(!b.add(&mk("DL1XYZ", 14074700, -9, 1010, "FT8", ""), 1010));
    assert!(b.add(&mk("DL1XYZ", 7075000, -9, 1010, "FT8", ""), 1010));
    assert!(b.add(&mk("DL1XYZ", 14074500, -9, 1010, "FT4", ""), 1010));
    assert!(!b.due(1100));
    assert!(b.due(1300));
    assert!(b.add(&mk("A1AAA", 14074500, 0, 1020, "FT8", ""), 1020));
    assert!(b.add(&mk("B1BBB", 14074500, 0, 1020, "FT8", ""), 1020));
    assert!(b.due(1020));
    assert_eq!(b.take(1300).len(), 5);
    assert!(b.pending() == 0 && !b.due(5000));
    assert!(!b.add(&mk("DL1XYZ", 14074500, -5, 1301, "FT8", ""), 1301));
    assert!(b.add(&mk("DL1XYZ", 14074500, -5, 1700, "FT8", ""), 1700));

    for c in ["LY1ABC", "DL1XYZ/P", "3DA0XY"] {
        assert!(valid_callsign(c), "{c}");
    }
    for c in ["ABC", "12345", "ly1abc", "LY 1ABC"] {
        assert!(!valid_callsign(c), "{c}");
    }
    for l in ["KO24", "KO24ab", "KO24ab12"] {
        assert!(valid_locator(l), "{l}");
    }
    for l in ["KO2", "ZZ24", "KO24yy", "KO24a"] {
        assert!(!valid_locator(l), "{l}");
    }
    assert!(sends_in_text("CQ CQ DE LY1ABC LY1ABC K", "LY1ABC"));
    assert!(!sends_in_text("DL1XYZ DE LY1ABC", "DL1XYZ"));
    assert!(!sends_in_text("DE LY1ABCD", "LY1ABC"));
}

fn ev(call: &str, dial: f64, audio: f64, snr: &str, grid: &str) -> Event {
    Event {
        kind: "ft8.decode".into(),
        time: 1700000000.0,
        mode: "FT8".into(),
        mode_id: "ft8".into(),
        freq_hz: dial,
        summary: String::new(),
        fields: vec![
            ("mode".into(), "FT8".into()),
            ("call".into(), call.into()),
            ("audio_hz".into(), format!("{audio}")),
            ("snr_db".into(), snr.into()),
            ("grid".into(), grid.into()),
        ],
        position: None,
    }
}

#[test]
fn off_by_default_then_sends_through_the_test_sender() {
    let p = PskReporter::new();
    let e = Arc::new(ev("DL1XYZ", 14074000.0, 1500.0, "-5", "JO62"));
    let d = Decode::new(rusty_air_sdr_core::ModeId("ft8"), "");
    p.event(&e, &d);
    assert!(!p.want());
    assert_eq!(p.status().state, "off");
    let mut c = PskConfig {
        on: true,
        call: "ly1abc".into(),
        locator: "KO24ab".into(),
        host: "127.0.0.1".into(),
        port: 9,
        ..PskConfig::default()
    };
    p.configure(&c);
    assert!(p.want());
    p.event(&e, &d);
    p.event(
        &Arc::new(ev("DL1XYZ", 14074000.0, 1510.0, "-5", "JO62")),
        &d,
    );
    let st = p.status();
    assert_eq!(st.duplicates, 1);
    assert!(st.state.contains("1 spots waiting"), "{}", st.state);
    let sent: Arc<Mutex<Vec<Vec<u8>>>> = Arc::default();
    let s2 = sent.clone();
    p.set_sender_for_test(Some(Box::new(move |b: &[u8]| {
        lock(&s2).push(b.to_vec());
        true
    })));
    // Five bands, three slots each: five spots.
    for (i, dial) in [3573000.0, 7074000.0, 10136000.0, 14074000.0, 21074000.0]
        .iter()
        .enumerate()
    {
        for k in 0..3 {
            p.event(
                &Arc::new(ev(
                    &format!("DL{i}ABC"),
                    *dial,
                    1000.0 + 100.0 * f64::from(k),
                    "-10",
                    "JO62",
                )),
                &d,
            );
        }
    }
    p.flush_now(1700000000);
    let mut bands = BTreeSet::new();
    let mut total = 0;
    for pkt in lock(&sent).iter() {
        let d = decode_packet(pkt).unwrap();
        assert_eq!(d.rx.call, "LY1ABC");
        for s in d.spots {
            bands.insert(s.freq_hz / 1_000_000);
            total += 1;
        }
    }
    assert_eq!(total, 6, "the first spot and five bands");
    assert_eq!(
        bands.into_iter().collect::<Vec<_>>(),
        vec![3, 7, 10, 14, 21]
    );
    lock(&sent).clear();
    p.event(&Arc::new(ev("W1AW", 14074000.0, 1234.0, "-3", "FN31")), &d);
    p.flush_now(1700000400);
    let d1 = decode_packet(&lock(&sent)[0]).unwrap();
    assert!(d1.spots.len() == 1 && d1.spots[0].freq_hz == 14075234 && d1.spots[0].snr == -3);
    assert_eq!(d1.spots[0].locator, "FN31");
    c.call = "x".into();
    p.configure(&c);
    assert!(!p.want());
    p.stop();
}

#[test]
fn spot_of_needs_a_valid_call() {
    assert!(spot_of(&ev("<PJ4/K1ABC>", 14074000.0, 0.0, "0", "")).is_some());
    assert!(spot_of(&ev("CQ", 14074000.0, 0.0, "0", "")).is_none());
    assert!(spot_of(&ev("LY1ABC", 1000.0, 0.0, "0", "")).is_none());
    let s = spot_of(&ev("LY1ABC", 7074000.0, 600.0, "nan", "KO24")).unwrap();
    assert!(s.freq_hz == 7074600 && s.snr == 0 && s.mode == "FT8");
}
