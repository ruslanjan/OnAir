// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn generator_constructor_panic_is_reported() {
    let (mut f, _) = factories(tone_src(1000.0), 1, None);
    f.open_source = Box::new(|k: &SourceKind, _r: &crate::deps::OpenRequest| {
        rusty_air_sdr_source::open(k, &|_m: ModeId| -> Result<(
            Box<dyn Generator>,
            rusty_air_sdr_core::ModeInfo,
        )> { todo!() })
    });
    let e = Engine::spawn_with(cfg(ModeId("adsb"), 0.0, true), true, f);
    let s = wait_for(&e, 5.0, |s| s.error.is_some() && !s.running);
    assert_eq!(
        s.error.as_deref(),
        Some("source: ADS-B: mode not available yet"),
        "{s:?}"
    );
    e.join();
}

#[test]
fn radio_rate_follows_the_mode() {
    let modes = Arc::new(std::sync::Mutex::new(Vec::new()));
    let m2 = modes.clone();
    let (mut f, _) = factories(tone_src(0.0), 1, None);
    f.open_source = Box::new(move |_k: &SourceKind, r: &crate::deps::OpenRequest| {
        m2.lock().unwrap().push(r.mode);
        let mut c = tone_src(0.0);
        c.rate = r.rate;
        Ok(Box::new(FakeSource {
            c,
            n: 0,
            center: 100e6,
        }) as Box<dyn Source>)
    });
    f.rate_follows_mode = crate::deps::rate_follows_mode;
    let mut c = cfg(ModeId("ais"), 0.0, false);
    c.source = SourceKind::RtlTcp {
        host: "127.0.0.1".into(),
        port: 1234,
    };
    let e = Engine::spawn_with(c, true, f);
    wait_for(&e, 5.0, |s| s.sample_rate == 2.4e6);
    // same source rate: no reopen
    assert!(e.send(Command::SetMode(ModeId("nfm"))));
    wait_for(&e, 5.0, |s| {
        s.mode == Some(ModeId("nfm")) && s.status.decodes > 0
    });
    assert_eq!(*modes.lock().unwrap(), [ModeId("ais")]);
    // ADS-B wants 2 MS/s: the radio is reopened at that rate
    assert!(e.send(Command::SetMode(ModeId("adsb"))));
    wait_for(&e, 5.0, |s| s.sample_rate == 2e6 && s.running);
    assert_eq!(*modes.lock().unwrap(), [ModeId("ais"), ModeId("adsb")]);
}

/// Release-mode CPU check: `cargo test --release -p rusty-air-sdr-engine cpu_load -- --ignored --nocapture`.
/// A 2.4 MS/s source and an idle receiver, unpaced: signal seconds per wall second.
#[test]
#[ignore]
fn cpu_load_at_2_4_msps() {
    for mode in [ModeId("nfm"), ModeId("fm"), ModeId("adsb")] {
        let mut src = tone_src(30_000.0);
        src.rate = 2.4e6;
        let (f, _) = factories(src, 0, None);
        let e = Engine::spawn_with(cfg(mode, 100_000.0, true), true, f);
        let t0 = Instant::now();
        std::thread::sleep(Duration::from_secs(3));
        let (sig, wall) = (e.stream_seconds(), t0.elapsed().as_secs_f64());
        println!(
            "{}: {sig:.1} s of 2.4 MS/s signal in {wall:.1} s: {:.1}x real time, {:.0} % of a core",
            mode,
            sig / wall,
            100.0 * wall / sig
        );
    }
}

#[test]
fn drop_stops_the_thread() {
    let (f, _) = factories(tone_src(1000.0), 1, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), true, f);
    std::thread::sleep(Duration::from_millis(50));
    let t0 = Instant::now();
    drop(e);
    assert!(t0.elapsed() < Duration::from_secs(1));
}

#[test]
fn unknown_mode_is_an_error_not_a_panic() {
    let (f, _) = factories(tone_src(1000.0), 1, None);
    let mut c = cfg(ModeId("no-such-mode"), 0.0, true);
    c.source = SourceKind::TestSignal(ModeId("ais"));
    let e = Engine::spawn_with(c, true, f);
    let s = wait_for(&e, 5.0, |s| s.error.is_some() && s.spectrum_seq > 2);
    assert!(
        s.error.as_deref().unwrap().contains("unknown mode"),
        "{s:?}"
    );
    assert!(s.running, "the spectrum keeps running");
    // a known mode works again
    assert!(e.send(Command::SetMode(ModeId("nfm"))));
    wait_for(&e, 5.0, |s| s.error.is_none() && s.status.decodes > 0);
    assert!(e.send(Command::SetMode(ModeId::intern("still-unknown"))));
    wait_for(&e, 5.0, |s| {
        s.error
            .as_deref()
            .is_some_and(|e| e.contains("still-unknown"))
    });
}

#[test]
fn params_images_tables_and_text() {
    let (mut f, _) = factories(tone_src(1000.0), 1, None);
    f.make_receiver = Box::new(|_m| {
        Some(Box::new(OutRx {
            level: 1,
            n: 0,
            tune: (0.0, 0.0),
        }) as Box<dyn Receiver>)
    });
    let e = Engine::spawn_with(cfg(ModeId("ais"), 25_000.0, false), true, f);
    let s = wait_for(&e, 5.0, |s| s.images.len() == 2 && !s.tables.is_empty());
    assert_eq!(s.params.len(), 1);
    assert_eq!(s.params[0].value, "1");
    assert!(s.images.iter().all(|i| i.is_valid() && i.key != "bad"));
    assert!(s.dropped > 0, "the bad image is counted");
    // the receiver knows the absolute channel frequency: 100 MHz + 25 kHz
    assert_eq!(s.tables[0].rows[0][2], "100025000");

    assert!(e.send(Command::SetParam {
        key: "level".into(),
        value: "7".into()
    }));
    let s = wait_for(&e, 5.0, |s| {
        s.params.first().is_some_and(|p| p.value == "7") && s.tables[0].rows[0][1] == "7"
    });
    assert!(s.error.is_none());
    assert!(e.send(Command::SetParam {
        key: "level".into(),
        value: "70".into()
    }));
    let s = wait_for(&e, 5.0, |s| s.error.is_some());
    assert!(s.error.as_deref().unwrap().starts_with("setting level"));
    assert_eq!(s.params[0].value, "7");
    let t = e.take_text(1000);
    assert!(!t.is_empty() && t.iter().all(|t| t.channel == "rx"));

    // a new mode forgets the settings of the old one
    assert!(e.send(Command::SetMode(ModeId("nfm"))));
    wait_for(&e, 5.0, |s| {
        s.mode == Some(ModeId("nfm")) && s.params.first().is_some_and(|p| p.value == "1")
    });
}

#[test]
fn taps_see_events_and_can_be_removed() {
    let (f, _) = factories(tone_src(1000.0), 1, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), true, f);
    let (tap, seen) = count_tap(TapMask::ALL);
    let id = e.add_tap(tap).unwrap();
    let (only_state, state_seen) = count_tap(TapMask::STATE);
    e.add_tap(only_state).unwrap();
    wait_for(&e, 5.0, |s| s.taps.len() == 2);
    let t0 = Instant::now();
    while ![
        "iq", "channel", "spectrum", "decode", "status", "tuned", "started",
    ]
    .iter()
    .all(|w| has(&seen, w))
    {
        assert!(
            t0.elapsed() < Duration::from_secs(5),
            "{:?}",
            seen.lock().unwrap()
        );
        std::thread::sleep(Duration::from_millis(5));
    }
    // the UI still gets the decodes
    assert!(!e.take_decodes(10).is_empty());
    assert!(e.send(Command::SetOffset(2000.0)));
    wait_for(&e, 5.0, |_| has(&state_seen, "tuned 2000"));
    assert!(!has(&state_seen, "iq") && !has(&state_seen, "decode"));
    assert!(e.remove_tap(id));
    wait_for(&e, 5.0, |s| s.taps.len() == 1);
    assert!(e.send(Command::Stop));
    wait_for(&e, 5.0, |_| has(&state_seen, "stopped"));
}

#[test]
fn a_tap_that_panics_is_removed() {
    let (f, _) = factories(tone_src(1000.0), 1, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, true), true, f);
    let (mut tap, _) = count_tap(TapMask::DECODES);
    tap.panic_on_decode = true;
    e.add_tap(tap).unwrap();
    let s = wait_for(&e, 5.0, |s| {
        s.error
            .as_deref()
            .is_some_and(|m| m.contains("tap count failed"))
    });
    assert!(s.taps.is_empty());
    let seq = s.spectrum_seq;
    wait_for(&e, 5.0, |s| s.spectrum_seq > seq + 3); // still running
}

#[test]
fn a_tap_can_retune_and_the_ui_sees_it() {
    let (f, _) = factories(tone_src(1000.0), 0, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), true, f);
    let (mut tap, _) = count_tap(TapMask::STATUS);
    tap.command = Some(Command::SetOffset(-5000.0));
    e.add_tap(tap).unwrap();
    let s = wait_for(&e, 5.0, |s| s.offset == -5000.0);
    assert!(s.tune_seq >= 1);
}

#[test]
fn flush_at_end_of_file_and_end_event() {
    let mut src = tone_src(1000.0);
    src.len = Some(RATE as u64 / 4);
    let (f, _) = factories(src, 0, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, true), false, f);
    let (tap, seen) = count_tap(TapMask::DECODES | TapMask::STATE);
    e.add_tap(tap).unwrap();
    assert!(e.send(Command::Start));
    wait_for(&e, 10.0, |s| s.finished);
    let d = e.take_decodes(10);
    assert_eq!(d.len(), 1);
    assert_eq!(d[0].summary, "flushed");
    wait_for(&e, 5.0, |_| has(&seen, "end"));
    let seen = seen.lock().unwrap().clone();
    let flushed = seen.iter().position(|s| s == "decode flushed").unwrap();
    let end = seen.iter().position(|s| s == "end").unwrap();
    assert!(flushed < end, "{seen:?}");
}

#[test]
fn injected_decodes_reach_the_ui_and_the_taps() {
    let (f, _) = factories(tone_src(1000.0), 0, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), false, f);
    let (tap, seen) = count_tap(TapMask::DECODES);
    e.add_tap(tap).unwrap();
    let inj = e.decode_injector();
    // also while stopped
    assert!(inj.send(Decode::new(ModeId("ais"), "from far")));
    let t0 = Instant::now();
    let mut got = Vec::new();
    while got.is_empty() {
        assert!(t0.elapsed() < Duration::from_secs(5));
        got = e.take_decodes(10);
        std::thread::sleep(Duration::from_millis(5));
    }
    assert_eq!(got[0].summary, "from far");
    assert!(has(&seen, "decode from far"));
}

#[test]
fn receiver_retune_requests_and_station() {
    let (mut f, _) = factories(tone_src(1000.0), 0, None);
    f.make_receiver = Box::new(|_| {
        Some(Box::new(RetuneRx {
            asks: vec![
                RetuneRequest::Channel(100.03e6),
                RetuneRequest::Channel(101e6),
                RetuneRequest::Channel(f64::NAN),
            ],
            tuned: (0.0, 0.0),
            station: String::new(),
        }) as Box<dyn Receiver>)
    });
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), false, f);
    assert!(e.send(Command::SetStation(Station::default().at(54.6872, 25.2797))));
    assert!(e.send(Command::Start));
    // the first ask moves the offset, the second the centre (the offset stays)
    let s = wait_for(&e, 5.0, |s| s.tune_seq >= 3);
    assert_eq!(s.center, 101e6 - 30_000.0);
    assert!((s.offset - 30_000.0).abs() < 1e-3, "{}", s.offset);
    assert!(s.error.is_none(), "{:?}", s.error);
    let s = wait_for(&e, 5.0, |s| s.status.text.ends_with("KO24pq"));
    assert!(
        s.status.text.starts_with("100970000 30000"),
        "{}",
        s.status.text
    );
    assert_eq!(s.station.locator().as_deref(), Some("KO24pq"));
}
