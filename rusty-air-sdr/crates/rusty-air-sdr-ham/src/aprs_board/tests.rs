// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn msg(to: &str, text: &str, no: &str, ack: bool, rej: bool) -> MsgInfo {
    MsgInfo {
        addressee: to.into(),
        text: text.into(),
        msg_no: no.into(),
        is_ack: ack,
        is_rej: rej,
    }
}
fn m(to: &str, text: &str, no: &str) -> MsgInfo {
    msg(to, text, no, false, false)
}

#[test]
fn kinds() {
    use AprsMsgKind::*;
    for (a, k) in [
        ("BLN0", Bulletin),
        ("BLN9     ", Bulletin),
        ("BLNA", Announcement),
        ("blnq", Announcement),
        ("BLN3WX", GroupBulletin),
        ("NWS-TSTRM", Nws),
        ("SKYMRX", Nws),
        ("CWAOKC", Nws),
        ("LY2XX-7", Message),
        ("BLN", Message),
        ("SKY", Message),
    ] {
        assert_eq!(addressee_kind(a), k, "{a}");
    }
    assert!(is_for_call("LY2XX-7", "LY2XX"));
    assert!(is_for_call("ly2xx", "LY2XX"));
    assert!(is_for_call("LY2XX  ", "LY2XX-0"));
    assert!(!is_for_call("LY2XX-7", "LY2XX-9"));
    assert!(is_for_call("LY2XX-9", "LY2XX-9"));
    assert!(!is_for_call("LY2XXA", "LY2XX"));
    assert!(!is_for_call("LY2XX", ""));
}

#[test]
fn messages() {
    let mut log = AprsMessageLog::default();
    log.set_my_call("LY2XX");
    assert_eq!(
        log.add(10.0, "LY1AB-9", &m("LY2XX-7", "hello", "12")),
        Added::New
    );
    assert!(log.list()[0].to_me && !log.list()[0].from_me);
    assert_eq!(
        log.add(40.0, "LY1AB-9", &m("LY2XX-7", "hello", "12")),
        Added::Again
    );
    assert!(log.list()[0].copies == 2 && log.list()[0].last_sec == 40.0);
    assert_eq!(
        log.add(41.0, "LY2XX-7", &msg("LY1AB-9", "", "13", true, false)),
        Added::No
    );
    assert_eq!(
        log.add(42.0, "LY3ZZ", &msg("LY1AB-9", "", "12", true, false)),
        Added::No
    );
    assert_eq!(
        log.add(43.0, "ly2xx-7", &msg("LY1AB-9", "", "12", true, false)),
        Added::Ack
    );
    assert!(log.list()[0].acked);
    assert_eq!(
        log.add(50.0, "LY2XX-7", &m("LY1AB-9", "hi back", "5")),
        Added::New
    );
    assert!(log.list()[1].from_me && !log.list()[1].to_me);
    assert_eq!(thread_key(&log.list()[0]), thread_key(&log.list()[1]));
    assert_eq!(
        log.add(51.0, "LY1AB-9", &msg("LY2XX-7", "", "5", false, true)),
        Added::Ack
    );
    assert!(log.list()[1].rejected && !log.list()[1].acked);
    assert_eq!(
        log.add(60.0, "LY4WX", &m("LY4WX", "PARM.Volt,Temp", "")),
        Added::No
    );
    assert_eq!(
        log.add(70.0, "LY1AB-9", &m("LY2XX-7", "hello", "12")),
        Added::Again
    );
    assert_eq!(
        log.add(3770.0, "LY1AB-9", &m("LY2XX-7", "hello", "12")),
        Added::New
    );
    assert_eq!(
        log.add(100.0, "LY5B", &m("BLN1", "Net tonight 20:00", "")),
        Added::New
    );
    assert!(log.list().last().unwrap().kind == AprsMsgKind::Bulletin);
    assert_eq!(
        log.add(
            100.0 + 6.0 * 3600.0,
            "LY5B",
            &m("BLN1", "Net tonight 20:00", "")
        ),
        Added::Again
    );
    assert_eq!(log.add(110.0, "LY5B", &m("", "x", "")), Added::No);
    let mut l2 = AprsMessageLog::default();
    l2.add(1.0, "A", &m("B-3", "x", "1"));
    assert!(!l2.list()[0].to_me);
    l2.set_my_call("b");
    assert!(l2.list()[0].to_me);
    let mut l3 = AprsMessageLog::default();
    l3.set_max(20);
    for i in 0..50 {
        l3.add(f64::from(i), "A", &m("B", &format!("m{i}"), &i.to_string()));
    }
    assert!(l3.list().len() == 20 && l3.list()[0].text == "m30");
}

fn near(a: f32, b: f64, tol: f64) -> bool {
    (f64::from(a) - b).abs() <= tol
}

#[test]
fn weather() {
    let w = rusty_air_sdr_ax25::aprs_wx::Weather {
        wind_dir_deg: 220.0,
        wind_mph: 4.0,
        gust_mph: 5.0,
        temp_f: 98.0,
        rain_1h_in: 0.10,
        rain_24h_in: 1.0,
        rain_midnight_in: 0.5,
        humidity_pct: 45.0,
        pressure_mbar: 1009.8,
        ..Default::default()
    };
    let x = AprsWx::from_report(&w, 100.0);
    assert!(
        near(x.temp_c, 36.67, 0.01)
            && near(x.wind_kmh, 6.437, 0.01)
            && near(x.gust_kmh, 8.047, 0.01)
    );
    assert!(
        near(x.rain_1h_mm, 2.54, 0.001)
            && near(x.rain_24h_mm, 25.4, 0.001)
            && near(x.rain_midnight_mm, 12.7, 0.001)
    );
    assert!(
        near(x.humidity_pct, 45.0, 0.0)
            && near(x.pressure_hpa, 1009.8, 0.01)
            && near(x.wind_dir_deg, 220.0, 0.0)
    );
    assert_eq!(x.label(), "36.7 \u{b0}C  SW 6 km/h");
    let bad = rusty_air_sdr_ax25::aprs_wx::Weather {
        temp_f: 400.0,
        humidity_pct: 140.0,
        pressure_mbar: 20.0,
        ..Default::default()
    };
    assert!(!AprsWx::from_report(&bad, 0.0).any());
    assert_eq!(compass(0.0), "N");
    assert_eq!(compass(359.0), "N");
    assert_eq!(compass(90.0), "E");
    assert_eq!(compass(f32::NAN), "");

    let mut last = AprsWx::default();
    let mut hist = Vec::new();
    wx_add(&mut last, &mut hist, &x);
    let w2 = rusty_air_sdr_ax25::aprs_wx::Weather {
        wind_mph: 10.0,
        ..Default::default()
    };
    wx_add(&mut last, &mut hist, &AprsWx::from_report(&w2, 1000.0));
    assert!(near(last.temp_c, 36.67, 0.01) && near(last.wind_kmh, 16.09, 0.01));
    assert!(hist.len() == 2 && hist[1].temp_c.is_nan());
    wx_add(
        &mut last,
        &mut hist,
        &AprsWx::from_report(&w2, 1000.0 + 3.0 * 3600.0),
    );
    assert!(last.temp_c.is_nan());

    let (mut l2, mut h2) = (AprsWx::default(), Vec::new());
    for i in 0..26 * 60 {
        let q = rusty_air_sdr_ax25::aprs_wx::Weather {
            temp_f: 50.0 + f64::from(i % 10),
            ..Default::default()
        };
        wx_add(
            &mut l2,
            &mut h2,
            &AprsWx::from_report(&q, f64::from(i) * 60.0),
        );
    }
    assert!(
        h2.len() <= (WX_HISTORY_SEC / WX_STEP_SEC) as usize + 1 && h2.len() >= 280,
        "{}",
        h2.len()
    );
    assert!(h2.last().unwrap().time_sec - h2[0].time_sec <= WX_HISTORY_SEC);
    assert!(h2.windows(2).all(|w| w[0].time_sec <= w[1].time_sec));

    let (mut l3, mut h3) = (AprsWx::default(), Vec::new());
    let q = rusty_air_sdr_ax25::aprs_wx::Weather {
        temp_f: 50.0,
        ..Default::default()
    };
    for t in [0.0, 1000.0, 500.0] {
        wx_add(&mut l3, &mut h3, &AprsWx::from_report(&q, t));
    }
    assert!(h3.len() == 3 && h3[1].time_sec == 500.0);
    wx_add(&mut l3, &mut h3, &AprsWx::default());
    assert_eq!(h3.len(), 3);
}

#[test]
fn board_from_decodes() {
    let mut b = AprsBoard::default();
    b.messages.set_my_call("LY2XX");
    let mk = |s: &str| {
        let mut d = Decode::new(rusty_air_sdr_core::ModeId("aprs"), s);
        d.time = std::time::UNIX_EPOCH + std::time::Duration::from_secs(1000);
        d
    };
    assert!(b.feed(&mk(
        "LY4WX>APRS,WIDE1-1:@092345z5440.00N/02516.00E_220/004g005t098r010p100P050h45b10098"
    )));
    assert!(b.feed(&mk("LY1AB-9>APRS::LY2XX-7  :hello{12")));
    assert!(b.feed(&mk("LY2XX-7>APRS::LY1AB-9  :ack12")));
    assert!(b.feed(&mk("N0CALL-9>APRS:!4903.50N/07201.75W>088/036 test")));
    assert!(!b.feed(&Decode::new(rusty_air_sdr_core::ModeId("ais"), "LY1>APRS:x")));
    assert!(!b.feed(&mk("no tnc2 line")));
    let wx = b.stations["LY4WX"].wx.unwrap();
    assert!(
        near(wx.temp_c, 36.67, 0.01) && near(wx.humidity_pct, 45.0, 0.0),
        "{wx:?}"
    );
    assert_eq!(b.weather_stations().count(), 1);
    let p = b.stations["N0CALL-9"].position.unwrap();
    assert!(
        (p.0 - 49.0583).abs() < 1e-3 && (p.1 + 72.0292).abs() < 1e-3,
        "{p:?}"
    );
    let msgs = b.messages.list();
    assert_eq!(msgs.len(), 1);
    assert!(
        msgs[0].to_me && msgs[0].acked && msgs[0].text == "hello",
        "{msgs:?}"
    );
    for junk in [
        "",
        ">",
        "A>B:",
        "A>B:\u{0101}\u{0102}",
        "A>B::",
        "A>B:!",
        "A>B:`",
    ] {
        b.feed_tnc2(0.0, junk);
    }
}
