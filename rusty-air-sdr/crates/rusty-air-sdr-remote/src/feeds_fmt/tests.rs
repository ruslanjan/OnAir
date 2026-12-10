// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn split(l: &str) -> Vec<&str> {
    l.trim_end_matches("\r\n").split(',').collect()
}

#[test]
fn dates() {
    assert_eq!(utc_parts(0), (1970, 1, 1, 0, 0, 0, 0));
    assert_eq!(utc_parts(1_760_000_000_123), (2025, 10, 9, 8, 53, 20, 123));
    assert_eq!(utc_parts(951_782_400_000), (2000, 2, 29, 0, 0, 0, 0));
    assert_eq!(utc_parts(-1), (1969, 12, 31, 23, 59, 59, 999));
}

#[test]
fn sbs() {
    // C++ tests/net/test_feeds.cpp: identification KLM1023, position, velocity
    let id = ModeS {
        df: 17,
        tc: 4,
        icao: 0x4840D6,
        callsign: Some("KLM1023 ".into()),
        ..ModeS::default()
    };
    let l = sbs_line(&id, 1_760_000_000_123);
    assert!(l.ends_with("\r\n"));
    let f = split(&l);
    assert_eq!(f.len(), 22, "{l}");
    assert_eq!((f[0], f[1], f[4], f[10]), ("MSG", "1", "4840D6", "KLM1023"));
    assert!(f[6].len() == 10 && &f[6][4..5] == "/" && f[7].len() == 12 && &f[7][9..] == "123");
    let pos = ModeS {
        df: 17,
        tc: 11,
        icao: 0x40621D,
        altitude_ft: Some(38000),
        position: Some((52.25720, 3.91937)),
        ..ModeS::default()
    };
    let l = sbs_line(&pos, 1_760_000_000_000);
    let f = split(&l);
    assert_eq!(f.len(), 22);
    assert_eq!(
        (f[1], f[4], f[11], f[14], f[15], f[21]),
        ("3", "40621D", "38000", "52.25720", "3.91937", "0")
    );
    let vel = ModeS {
        df: 17,
        tc: 19,
        icao: 0x485020,
        speed_kt: Some(159.2),
        track_deg: Some(182.88),
        vrate_fpm: Some(-832),
        ..ModeS::default()
    };
    let l = sbs_line(&vel, 0);
    let f = split(&l);
    assert_eq!((f[1], f[12], f[13], f[16]), ("4", "159", "183", "-832"));
    let anon = ModeS {
        non_icao: true,
        ..pos.clone()
    };
    assert!(sbs_line(&anon, 0).contains(",~40621D,"));
    let sq = ModeS {
        df: 5,
        squawk: Some(7700),
        icao: 1,
        ..ModeS::default()
    };
    let f2 = sbs_line(&sq, 0);
    let f = split(&f2);
    assert_eq!((f[1], f[17], f[19]), ("6", "7700", "-1"));
    assert!(sbs_line(&ModeS::default(), 0).is_empty());
}

#[test]
fn beast() {
    let b = [
        0x8D, 0x1A, 0x40, 0xD6, 0x20, 0x2C, 0xC3, 0x71, 0xC3, 0x2C, 0xE0, 0x57, 0x60, 0x1A,
    ];
    let o = beast_frame(&b, 0x0000_1A00_0102, 0x1A);
    assert_eq!(o.len(), 2 + 7 + 2 + 16);
    assert_eq!(
        &o[..15],
        &[
            0x1A, b'3', 0, 0, 0x1A, 0x1A, 0, 1, 2, 0x1A, 0x1A, 0x8D, 0x1A, 0x1A, 0x40
        ]
    );
    assert_eq!(&o[o.len() - 2..], &[0x1A, 0x1A]);
    let s = beast_frame(&b[..7], 0, 0x80);
    assert!(s[1] == b'2' && s.len() == 2 + 6 + 1 + 7 + 1);
    assert_eq!(beast_signal(0.0), 255);
    assert_eq!(beast_signal(-6.0206), 128);
    assert_eq!(beast_signal(-200.0), 0);
    assert_eq!(beast_signal(f32::NAN), 0);
}

#[test]
fn aprs() {
    assert_eq!(
        aprs_is_line(
            "N0CALL-9",
            "APRS",
            "WIDE1-1*,WIDE2-1",
            "!4903.50N/07201.75W-Test\r",
            "ly1abc",
            true
        ),
        "N0CALL-9>APRS,WIDE1-1*,WIDE2-1,qAR,LY1ABC:!4903.50N/07201.75W-Test\r\n"
    );
    assert_eq!(
        aprs_is_line("N0CALL", "APRS", "", ">status", "LY1ABC", true),
        "N0CALL>APRS,qAR,LY1ABC:>status\r\n"
    );
    for p in ["NOGATE", "WIDE2-1,RFONLY", "TCPIP*", "WIDE1,qAR"] {
        assert!(
            aprs_is_line("N0CALL", "APRS", p, ">x", "LY1ABC", true).is_empty(),
            "{p}"
        );
    }
    assert!(aprs_is_line("N0CALL", "APRS", "", "}W1AW>APRS,TCPIP:>x", "LY1ABC", true).is_empty());
    assert!(aprs_is_line("N0CALL", "APRS", "", ">x", "LY1ABC", false).is_empty());
    assert!(aprs_is_line("N0CALL", "APRS", "", ">x", "", true).is_empty());
    assert!(
        aprs_is_login("ly1abc-10", "12345").starts_with("user LY1ABC-10 pass 12345 vers RustyAirSDR ")
    );
    let k = kiss_frame(&[0x01, 0xC0, 0x02, 0xDB, 0x03]);
    assert_eq!(
        k,
        [0xC0, 0x00, 0x01, 0xDB, 0xDC, 0x02, 0xDB, 0xDD, 0x03, 0xC0]
    );
    // the C++ test's frame: APRS <- N0CALL, UI, PID F0, ">hi"
    let f = ax25_ui("N0CALL", "APRS", "", b">hi").unwrap();
    assert_eq!(
        f,
        [
            0x82, 0xA0, 0xA4, 0xA6, 0x40, 0x40, 0xE0, 0x9C, 0x60, 0x86, 0x82, 0x98, 0x98, 0x61,
            0x03, 0xF0, b'>', b'h', b'i'
        ]
    );
    let f = ax25_ui("N0CALL-9", "APRS", "WIDE1-1*,WIDE2-1", b"x").unwrap();
    assert_eq!(f.len(), 7 * 4 + 3);
    assert_eq!(f[13], 0x60 | (9 << 1));
    assert_eq!(f[20], 0x80 | 0x60 | (1 << 1));
    assert_eq!(f[27] & 1, 1);
    assert!(ax25_ui("TOOLONGCALL", "APRS", "", b"").is_none());
}

#[test]
fn acars() {
    let m = Acars {
        wall_time: 1_760_000_000.0,
        freq_hz: 131_550_000.0,
        level_db: -23.4,
        mode: Some('2'),
        reg: "N12345".into(),
        ack: Some('!'),
        label: "H1".into(),
        block_id: Some('4'),
        downlink: true,
        msg_num: "M01A".into(),
        flight: "AB1234".into(),
        text: "a\"b\nc".into(),
        final_block: true,
        ..Acars::default()
    };
    let j = acars_json(&m, "test");
    for k in [
        "\"timestamp\":1760000000.000",
        "\"station_id\":\"test\"",
        "\"freq\":131.550",
        "\"level\":-23.4",
        "\"mode\":\"2\"",
        "\"label\":\"H1\"",
        "\"block_id\":\"4\"",
        "\"ack\":false",
        "\"tail\":\"N12345\"",
        "\"flight\":\"AB1234\"",
        "\"msgno\":\"M01A\"",
        "\"text\":\"a\\\"b\\nc\"",
        "\"end\":true",
    ] {
        assert!(j.contains(k), "{k}: {j}");
    }
    serde_json::from_str::<serde_json::Value>(&j).unwrap();
}

#[test]
fn gnss() {
    let fix = GnssFix {
        valid: true,
        lat: 54.6872,
        lon: 25.2797,
        height_m: 112.0,
        n_sats: 8,
        hdop: 1.2,
        time: Some((2026, 10, 14, 12, 34, 56.0)),
        ..GnssFix::default()
    };
    let rmc = gnss_rmc(&fix);
    assert!(
        rmc.starts_with("$GPRMC,123456.000,A,5441.2320,N,02516.7820,E,") && rmc.ends_with("\r\n"),
        "{rmc}"
    );
    assert!(rmc.contains(",141026,"));
    let gga = gnss_gga(&fix);
    assert!(
        gga.starts_with("$GPGGA,") && gga.contains(",08,1.2,112.0,M,"),
        "{gga}"
    );
    // the C++ test vectors
    let mut g = fix.clone();
    g.used_prns = vec![4, 5, 9, 12, 24];
    g.pdop = 2.5;
    g.hdop = 1.3;
    g.vdop = 2.1;
    assert_eq!(
        gnss_gsa(&g),
        "$GPGSA,A,3,04,05,09,12,24,,,,,,,,2.5,1.3,2.1*39\r\n"
    );
    g.used_prns = vec![4, 5, 67, 307];
    assert_eq!(
        gnss_gsa(&g),
        "$GNGSA,A,3,04,05,,,,,,,,,,,2.5,1.3,2.1,1*36\r\n$GNGSA,A,3,67,,,,,,,,,,,,2.5,1.3,2.1,2*35\r\n$GNGSA,A,3,07,,,,,,,,,,,,2.5,1.3,2.1,3*32\r\n"
    );
    let sky = |sys, prn, az, el, azd, cn| SkySat {
        sys,
        prn,
        has_az_el: az,
        el_deg: el,
        az_deg: azd,
        cn0: cn,
    };
    let mut v = fix.clone();
    v.sky = vec![
        sky(GPS, 22, true, 20.2, 90.4, 42.0),
        sky(GPS, 3, true, 45.2, 123.4, 40.0),
        sky(GLONASS, 5, true, 30.0, 100.0, 41.0),
        sky(GPS, 6, false, 0.0, 0.0, 0.0),
        sky(GPS, 13, true, 60.0, 300.0, 35.0),
        sky(GPS, 4, true, 15.0, 270.0, 38.0),
    ];
    assert_eq!(
        gnss_gsv(&v),
        "$GPGSV,2,1,5,03,45,123,40,04,15,270,38,06,,,,13,60,300,35,1*6D\r\n$GPGSV,2,2,5,22,20,90,42,1*5C\r\n$GLGSV,1,1,1,05,30,100,41,1*7B\r\n"
    );
    assert!(gnss_gsv(&GnssFix::default()).is_empty());
}

#[test]
fn json_lines() {
    let b = ble_json("C0:FF:EE:12:34:56", "Lock", -42.5);
    assert!(b.contains("\"type\":\"ble\"") && b.contains("\"rssi\":-42.5"));
    let l = lora_json(
        "meshtastic",
        "01 02 AA",
        9.5,
        869_525_000.0,
        11,
        "\"from\":\"!1a2b3c4d\"",
    );
    let v: serde_json::Value = serde_json::from_str(&l).unwrap();
    assert_eq!(
        (v["type"].as_str(), v["sf"].as_i64()),
        (Some("meshtastic"), Some(11))
    );
    assert_eq!(v["from"], "!1a2b3c4d");
    assert_eq!(from_hex("8d 1A:00"), Some(vec![0x8D, 0x1A, 0x00]));
    assert_eq!(from_hex("abc"), None);
    assert_eq!(from_hex("zz"), None);
}
