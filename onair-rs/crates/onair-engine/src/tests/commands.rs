// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn spectrum_peak_at_the_right_bin() {
    // tone at +rate/8 -> bin 512 + 128 of 1024
    let (f, _) = factories(tone_src(RATE / 8.0), 0, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, true), true, f);
    let s = wait_for(&e, 5.0, |s| s.spectrum_seq >= 2 && s.spectrum.len() == 1024);
    let peak = s
        .spectrum
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.total_cmp(b.1))
        .map(|p| p.0);
    assert_eq!(peak, Some(640));
    assert!(s.spectrum[640] > -1.0, "{}", s.spectrum[640]);
    assert_eq!(s.sample_rate, RATE);
    assert!(s.running);
}

#[test]
fn decodes_flow_and_mixer_moves_channel_to_baseband() {
    // tone at +25 kHz, offset +25 kHz: the receiver sees about 0 Hz
    let (f, _) = factories(tone_src(25_000.0), 1, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 25_000.0, true), true, f);
    let t0 = Instant::now();
    let mut got = Vec::new();
    while got.len() < 20 && t0.elapsed() < Duration::from_secs(5) {
        got.extend(e.take_decodes(100));
        std::thread::sleep(Duration::from_millis(2));
    }
    assert!(got.len() >= 20);
    let freq: f32 = got[5].fields[0].1.parse().unwrap();
    assert!(freq.abs() < 50.0, "receiver saw {freq} Hz");
    let s = wait_for(&e, 5.0, |s| s.status.decodes > 0);
    assert!(s.status.locked);
}

#[test]
fn commands_work() {
    let (f, _) = factories(tone_src(10_000.0), 1, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), false, f);
    assert!(e.is_idle());
    std::thread::sleep(Duration::from_millis(50));
    assert!(!e.snapshot().running);
    assert!(e.send(Command::Start));
    wait_for(&e, 5.0, |s| {
        s.running && s.spectrum_seq > 0 && s.status.text == "10000"
    });
    // the offset moves the tone the receiver sees
    assert!(e.send(Command::SetOffset(4_000.0)));
    wait_for(&e, 5.0, |s| s.offset == 4_000.0 && s.status.text == "6000");
    // the mode change rebuilds the pipeline; the thread lives on
    assert!(e.send(Command::SetMode(ModeId("nfm"))));
    let s = wait_for(&e, 5.0, |s| {
        s.mode == Some(ModeId("nfm")) && s.status.decodes > 0
    });
    assert_eq!(s.status.text, "6000");
    assert!(e.send(Command::SetFftSize(4096)));
    wait_for(&e, 5.0, |s| s.spectrum.len() == 4096);
    assert!(e.send(Command::SetCenter(123e6)));
    wait_for(&e, 5.0, |s| s.center == 123e6);
    // the radio's controls: the fake source has none, so the engine says so
    let s = wait_for(&e, 5.0, |s| s.adc_peak_db.is_some());
    assert_eq!(s.controls, Some(onair_core::SourceControls::default()));
    assert!(s.dc_removal);
    assert!(e.send(Command::SetDcRemoval(false)));
    wait_for(&e, 5.0, |s| !s.dc_removal && s.adc_peak_db.is_some());
    assert!(e.send(Command::SetBiasTee(true)));
    wait_for(&e, 5.0, |s| {
        s.error
            .as_deref()
            .is_some_and(|t| t.starts_with("antenna power"))
    });
    assert!(e.send(Command::SetDcRemoval(true)));
    assert!(!s.iq_correction && e.send(Command::SetIqCorrection(true)));
    wait_for(&e, 5.0, |s| s.iq_correction);
    assert!(
        e.send(Command::SetVolume(0.3))
            && e.send(Command::SetMute(true))
            && e.send(Command::SetGain(Some(20.0)))
    );
    assert!(e.send(Command::SetSource(SourceKind::TestSignal(ModeId("nfm")))));
    wait_for(&e, 5.0, |s| s.running && s.source == "fake");
    // B5: the snapshot says the gain in use, also automatic gain
    wait_for(&e, 5.0, |s| s.gain == Some(20.0));
    assert!(e.send(Command::SetGain(None)));
    wait_for(&e, 5.0, |s| s.gain.is_none() && s.running);
    assert!(e.send(Command::Stop));
    wait_for(&e, 5.0, |s| !s.running);
    // The engine publishes the last snapshot and then says that it is idle (so that an idle engine always has
    // its final snapshot): between the two, the snapshot is "not running" and the engine is not idle yet.
    // A slow runner (Windows CI) stopped here in that moment.
    wait_for(&e, 5.0, |_| e.is_idle());
    assert!(e.send(Command::Start));
    wait_for(&e, 5.0, |s| s.running);
}

#[test]
fn paced_source_runs_at_real_time() {
    let (f, _) = factories(tone_src(0.0), 0, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), true, f);
    std::thread::sleep(Duration::from_millis(500));
    let s = e.stream_seconds();
    assert!((0.3..0.7).contains(&s), "{s} s of signal in 0.5 s");
}

#[test]
fn file_end_sets_finished_and_join_returns() {
    let mut src = tone_src(1000.0);
    src.len = Some(RATE as u64); // one second
    let (f, _) = factories(src, 1, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, true), true, f);
    let s = wait_for(&e, 10.0, |s| s.finished);
    assert!(!s.running);
    assert!(s.error.is_none(), "{:?}", s.error);
    assert!((e.stream_seconds() - 1.0).abs() < 1e-6);
    wait_for(&e, 5.0, |_| e.is_idle()); // idle comes just after the last snapshot
    let t0 = Instant::now();
    e.join();
    assert!(t0.elapsed() < Duration::from_secs(2));
}

#[test]
fn slow_consumer_drops_not_blocks() {
    let (f, _) = factories(tone_src(1000.0), 500, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, true), true, f);
    let s = wait_for(&e, 20.0, |s| s.dropped > 1000);
    let seq = s.spectrum_seq;
    wait_for(&e, 5.0, |s| s.spectrum_seq > seq + 5); // still running
    // (the engine keeps producing while we take, so take at most one queue)
    let d = e.take_decodes(DECODE_QUEUE);
    assert!(d.len() > DECODE_QUEUE / 2, "{}", d.len());
    // the newest ones are kept: numbers go up
    let n = |d: &Decode| d.summary[2..].parse::<u64>().unwrap();
    assert!(n(&d[d.len() - 1]) > n(&d[0]));
    assert!(n(&d[0]) > 1000);
}

#[test]
fn source_error_triggers_retry_with_backoff() {
    let mut src = tone_src(1000.0);
    src.realtime = true;
    src.fail_read = true;
    let (f, counts) = factories(src, 1, None);
    let mut c = cfg(ModeId("ais"), 0.0, true);
    c.source = SourceKind::RtlTcp {
        host: "127.0.0.1".into(),
        port: 1234,
    };
    let e = Engine::spawn_with(c, true, f);
    let s = wait_for(&e, 2.0, |s| s.error.is_some());
    assert!(s.error.as_deref().unwrap_or("").contains("cable pulled"));
    assert!(s.running);
    assert!(!e.is_idle());
    assert_eq!(counts.opens.load(Ordering::SeqCst), 1);
    std::thread::sleep(Duration::from_millis(1300)); // first retry after 1 s
    assert_eq!(counts.opens.load(Ordering::SeqCst), 2);
    std::thread::sleep(Duration::from_millis(1000)); // second after 2 more s: not yet
    assert_eq!(counts.opens.load(Ordering::SeqCst), 2);
    std::thread::sleep(Duration::from_millis(1200));
    assert_eq!(counts.opens.load(Ordering::SeqCst), 3);
    // Stop ends the retries
    assert!(e.send(Command::Stop));
    wait_for(&e, 2.0, |s| !s.running);
    wait_for(&e, 5.0, |_| e.is_idle()); // idle comes just after the last snapshot
}

#[test]
fn file_open_failure_is_reported_and_idle() {
    let f = Factories {
        open_source: Box::new(|_k: &SourceKind, _r: &crate::deps::OpenRequest| {
            Err(Error::Format("no such file".into()))
        }),
        make_receiver: Box::new(|_m| panic!("not called: the source does not open")),
        rate_follows_mode: |_| false,
        open_audio: Box::new(crate::audio::AudioOut::open),
    };
    let mut c = cfg(ModeId("ais"), 0.0, true);
    c.source = SourceKind::File {
        path: "/nope.cu8".into(),
        rate: Some(1e6),
        center: None,
        looped: false,
    };
    let e = Engine::spawn_with(c, true, f);
    let s = wait_for(&e, 2.0, |s| s.error.is_some() && !s.running);
    assert!(s.error.as_deref().unwrap_or("").contains("no such file"));
    e.join();
}

#[test]
fn receiver_panic_is_an_error_not_a_crash() {
    let (f, _) = factories(tone_src(1000.0), 1, Some(ModeId("ais")));
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, true), true, f);
    let s = wait_for(&e, 5.0, |s| s.error.is_some());
    assert!(
        s.error
            .as_deref()
            .unwrap_or("")
            .contains("fake receiver bug"),
        "{:?}",
        s.error
    );
    // the thread lives: a mode change gives a working receiver
    assert!(e.send(Command::SetMode(ModeId("pocsag"))));
    wait_for(&e, 5.0, |s| {
        s.mode == Some(ModeId("pocsag")) && s.error.is_none() && s.status.decodes > 0
    });
}

#[test]
fn a_receiver_that_always_panics_is_stopped_not_restarted_for_ever() {
    let made = Arc::new(AtomicUsize::new(0));
    let (mut f, _) = factories(tone_src(1000.0), 1, None);
    let m2 = made.clone();
    f.make_receiver = Box::new(move |mode| {
        if mode == ModeId("ais") {
            m2.fetch_add(1, Ordering::SeqCst);
        }
        Some(Box::new(FakeRx {
            mode,
            per_block: 1,
            freq: 0.0,
            count: 0,
            panic_now: mode == ModeId("ais"),
        }) as Box<dyn Receiver>)
    });
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, true), true, f);
    // the first failure: a new receiver that waits
    let s = wait_for(&e, 5.0, |s| s.error.is_some());
    let text = s.error.clone().unwrap_or_default();
    assert!(
        text.contains("fake receiver bug") && text.contains("restarted it"),
        "{text}"
    );
    // five failures (0.5 + 1 + 2 + 4 s of signal between them), then it is stopped
    let s = wait_for(&e, 20.0, |s| {
        s.error.as_deref().is_some_and(|t| t.contains("stopped it"))
    });
    let text = s.error.clone().unwrap_or_default();
    assert!(
        text.contains("failed 5 times (fake receiver bug)"),
        "{text}"
    );
    // the first receiver and one after each failure; then no more, however long the signal goes on
    assert_eq!(made.load(Ordering::SeqCst), 6);
    let t = e.stream_seconds();
    wait_for(&e, 10.0, |_| e.stream_seconds() > t + 20.0);
    assert_eq!(made.load(Ordering::SeqCst), 6);
    assert!(e.snapshot().running, "the engine goes on (spectrum, taps)");
    // a new frequency is a new input: it may try again (and fails again, once)
    assert!(e.send(Command::SetOffset(1000.0)));
    wait_for(&e, 5.0, |_| made.load(Ordering::SeqCst) >= 7);
    // another mode works at once
    assert!(e.send(Command::SetMode(ModeId("pocsag"))));
    wait_for(&e, 5.0, |s| {
        s.mode == Some(ModeId("pocsag")) && s.error.is_none() && s.status.decodes > 0
    });
}

#[test]
fn audio_failure_is_soft() {
    // With a sound device this plays silence; without one (CI), the error goes
    // into the snapshot and the engine keeps decoding.
    let (f, _) = factories(tone_src(1000.0), 1, None);
    let mut c = cfg(ModeId("nfm"), 0.0, false);
    c.audio = true;
    let e = Engine::spawn_with(c, true, f);
    wait_for(&e, 10.0, |s| s.status.decodes > 5);
    assert!(e.send(Command::SetVolume(0.5)));
    let s = e.snapshot();
    assert!(s.running);
    if let Some(err) = &s.error {
        assert!(err.starts_with("audio"), "{err}");
    }
}

#[test]
fn real_test_signal_source_with_fake_modes() {
    let (mut f, _) = factories(tone_src(0.0), 1, None);
    f.open_source =
        Box::new(|k: &SourceKind, _r: &crate::deps::OpenRequest| onair_source::open(k, &fake_gen));
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, true), true, f);
    let rate = info(ModeId("ais")).sample_rate;
    let s = wait_for(&e, 5.0, |s| s.spectrum_seq > 2 && s.status.decodes > 0);
    assert_eq!(s.sample_rate, rate);
    assert!(s.error.is_none(), "{:?}", s.error);
    // the carrier at rate/4 is at bin 512 + 256 of 1024
    let peak = s
        .spectrum
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.total_cmp(b.1))
        .map(|p| p.0);
    assert_eq!(peak, Some(768));
}

#[test]
fn real_file_source_with_fake_receiver() {
    let dir = std::env::temp_dir().join(format!("onair-engine-file-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let p = dir.join("x.cf32");
    // 0.25 s at 192 kS/s: a tone at +20 kHz
    let n = (RATE / 4.0) as usize;
    let mut b = Vec::with_capacity(8 * n);
    for i in 0..n {
        let ph = std::f64::consts::TAU * 20_000.0 * i as f64 / RATE;
        b.extend_from_slice(&(ph.cos() as f32).to_le_bytes());
        b.extend_from_slice(&(ph.sin() as f32).to_le_bytes());
    }
    std::fs::write(&p, &b).unwrap();
    let (mut f, _) = factories(tone_src(0.0), 1, None);
    f.open_source = Box::new(crate::deps::open_source);
    let mut c = cfg(ModeId("ais"), 20_000.0, true);
    c.source = SourceKind::File {
        path: p.to_string_lossy().into_owned(),
        rate: Some(RATE),
        center: Some(162e6),
        looped: false,
    };
    let e = Engine::spawn_with(c, true, f);
    let s = wait_for(&e, 10.0, |s| s.finished);
    assert!(s.error.is_none(), "{:?}", s.error);
    assert_eq!(s.center, 162e6);
    assert!((e.stream_seconds() - 0.25).abs() < 1e-6);
    let ds = e.take_decodes(1000);
    let freq: f32 = ds[ds.len() / 2].fields[0].1.parse().unwrap();
    assert!(freq.abs() < 50.0, "receiver saw {freq} Hz");
    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn receiver_constructor_panic_is_reported() {
    let (mut f, _) = factories(tone_src(1000.0), 1, None);
    f.make_receiver = Box::new(|m| {
        if m == ModeId("ais") {
            todo!()
        }
        Some(Box::new(FakeRx {
            mode: m,
            per_block: 1,
            freq: 0.0,
            count: 0,
            panic_now: false,
        }) as Box<dyn Receiver>)
    });
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, true), true, f);
    let s = wait_for(&e, 5.0, |s| s.error.is_some() && s.spectrum_seq > 2);
    assert_eq!(s.error.as_deref(), Some("AIS: mode not available yet"));
    assert!(s.running, "the spectrum keeps running");
    // another mode works
    assert!(e.send(Command::SetMode(ModeId("nfm"))));
    wait_for(&e, 5.0, |s| s.error.is_none() && s.status.decodes > 0);
}

#[test]
fn auto_fft_size_follows_the_rate_and_gives_the_rbw() {
    // finding F7: Auto takes the C++ size (8192 or more), but at most 8192
    // bins (larger sizes cost too much on small computers)
    for rate in [48e3, 250e3, 2.4e6, 2.56e6, 20e6] {
        assert_eq!(crate::worker::step_auto_fft_size(rate), 8192, "{rate}");
    }
    let (f, _) = factories(tone_src(10_000.0), 0, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), true, f);
    assert!(e.send(Command::SetFftSize(0)));
    let s = wait_for(&e, 5.0, |s| s.fft_auto && s.spectrum.len() == 8192);
    let bin = RATE / 8192.0;
    assert!(
        (s.spectrum_rbw_hz / bin - 2.0).abs() < 0.01,
        "{}",
        s.spectrum_rbw_hz
    );
    assert!(e.send(Command::SetFftSize(1024)));
    wait_for(&e, 5.0, |s| !s.fft_auto && s.spectrum.len() == 1024);
}
