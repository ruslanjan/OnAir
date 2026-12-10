// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The engine with a sound card that the test plays: a file waits for the
//! device and answers commands meanwhile; a radio never waits.

use super::*;
use crate::audio::AudioOut;
use std::sync::Mutex;

/// An engine on a fake FM source with a ring of 0.5 s and no device. The
/// result is the engine and the reader of the ring (the device's side).
fn engine(realtime: bool) -> (Engine, crate::audio::RingReader) {
    let mut src = tone_src(10e3);
    src.realtime = realtime;
    let (mut f, _) = factories(src, 0, None);
    let reader = Arc::new(Mutex::new(None));
    let r2 = reader.clone();
    f.open_audio = Box::new(move |_ctl| {
        let (out, r) = AudioOut::for_test(48_000, 24_000);
        *r2.lock().unwrap() = Some(r);
        Ok(out)
    });
    let mut c = cfg(ModeId("fm"), 0.0, false);
    c.audio = true;
    let e = Engine::spawn_with(c, true, f);
    wait_for(&e, 5.0, |_| reader.lock().unwrap().is_some());
    let r = reader.lock().unwrap().take().unwrap();
    (e, r)
}

#[test]
fn a_file_answers_commands_while_it_waits_for_a_stalled_device() {
    // the device takes nothing: the ring fills and the file waits for it
    let (e, _reader) = engine(false);
    let t0 = Instant::now();
    let mut slowest = Duration::ZERO;
    let mut n = 0;
    while t0.elapsed() < Duration::from_millis(1500) {
        n += 1;
        let offset = f64::from(n) * 100.0;
        let t = Instant::now();
        assert!(e.send(Command::SetOffset(offset)));
        wait_for(&e, 2.0, |s| s.offset == offset);
        slowest = slowest.max(t.elapsed());
        std::thread::sleep(Duration::from_millis(10));
    }
    // the wait for the device is 500 ms: an engine that sleeps through it
    // answers after that time
    assert!(slowest < Duration::from_millis(250), "{slowest:?}");
    // the stalled device made the engine drop sound, and it runs on
    let s = wait_for(&e, 2.0, |s| s.dropped > 0);
    assert!(s.running);
}

#[test]
fn a_file_is_paced_by_the_device_and_loses_no_sound() {
    let (e, mut reader) = engine(false);
    // the device plays 2 s of sound in 2 s
    let t0 = Instant::now();
    let (mut played, mut silent) = (0usize, 0usize);
    while played < 96_000 {
        let got = reader.take(480).count();
        played += got;
        if played > 0 {
            silent += 480 - got;
        }
        std::thread::sleep(Duration::from_millis(10));
        assert!(t0.elapsed() < Duration::from_secs(20), "{played} frames");
    }
    let s = e.snapshot();
    assert_eq!(s.dropped, 0);
    // a file gets no reserve of silence and its sound has few holes
    assert!(silent < 9600, "{silent} frames of silence");
}

#[test]
fn a_radio_gets_a_reserve_and_never_waits() {
    let (e, mut reader) = engine(true);
    // the device runs before the sound: an underrun
    assert_eq!(reader.take(480).count(), 0);
    let s0 = e.stream_seconds();
    std::thread::sleep(Duration::from_millis(300));
    // the device is stalled, but the engine reads on
    assert!(e.stream_seconds() > s0);
    // the ring holds the reserve of silence and then sound
    let got = reader.take(24_000).count();
    assert!(got >= 4800, "{got} frames");
}
