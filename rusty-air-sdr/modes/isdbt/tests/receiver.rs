// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The modes through the `Receiver` trait: test signal to services, block sizes, junk input and settings.

use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};
use rusty_air_sdr_mode_isdbt::MODES;

fn run_mode(idx: usize, seconds: f64, block: usize) -> (Vec<String>, Box<dyn Receiver>) {
    let m = &MODES[idx];
    let mut g = (m.generator.unwrap())();
    let mut rx = (m.receiver)();
    let n = (seconds * m.info.sample_rate) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); block];
    let mut out = RxOutput::default();
    let mut dec = Vec::new();
    let mut done = 0;
    while done < n {
        g.generate(&mut buf);
        out.clear();
        rx.process(&buf, &mut out);
        dec.extend(out.decodes.iter().map(|d| d.summary.clone()));
        done += block;
    }
    (dec, rx)
}

#[test]
fn isdbt_test_signal_gives_services() {
    let (d, rx) = run_mode(0, 2.2, 65536);
    eprintln!("{d:#?}\n{:?}", rx.status());
    assert!(
        d.iter()
            .any(|s| s.starts_with("Signal: ISDB-T, mode 3, GI 1/8"))
    );
    assert!(d.iter().any(|s| s.contains("RustyAirSDR One")), "{d:?}");
    assert!(d.iter().any(|s| s.contains("RustyAirSDR Two")), "{d:?}");
    assert!(rx.status().locked);
}

#[test]
fn isdbtsb_test_signal_gives_services() {
    let (d, rx) = run_mode(1, 3.0, 4096);
    eprintln!("{d:#?}\n{:?}", rx.status());
    assert!(
        d.iter()
            .any(|s| s.starts_with("Signal: ISDB-TSB 3 segments"))
    );
    assert!(d.iter().any(|s| s.contains("RustyAirSDR One")), "{d:?}");
}

#[test]
fn isdbs_test_signal_gives_services() {
    let t = std::time::Instant::now();
    let (d, rx) = run_mode(2, 0.6, 65536);
    eprintln!("{d:#?}\n{:?}\n{:?}", rx.status(), t.elapsed());
    assert!(d.iter().any(|s| {
        s.starts_with("Signal: ISDB-S, 3 stream(s): *TS 0 id 0x4010 TC8PSK 2/3 36 slots")
    }));
    assert!(d.iter().any(|s| s.contains("RustyAirSDR One")), "{d:?}");
    assert!(rx.status().locked);
}

#[test]
fn junk_does_not_panic() {
    for m in MODES {
        let mut rx = (m.receiver)();
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        let mut x = 1u64;
        let mut v = vec![Complex32::new(0.0, 0.0); 300_000];
        for s in v.iter_mut() {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            *s = Complex32::new((x as i32 as f32) / 1e9, ((x >> 32) as i32 as f32) / 1e9);
        }
        for blk in v.chunks(1000) {
            rx.process(blk, &mut out);
        }
        v[5] = Complex32::new(f32::NAN, f32::INFINITY);
        v[9] = Complex32::new(1e30, -1e30);
        rx.process(&v, &mut out);
        rx.process(&vec![Complex32::new(f32::NAN, f32::NAN); 50_000], &mut out);
        let _ = rx.status();
        // (the recording file and the stream-out address are left alone)
        for p in rx
            .params()
            .iter()
            .filter(|p| p.key != "record" && p.key != "stream_out")
        {
            let _ = rx.set_param(&p.key, "nonsense");
        }
        if m.info.id.0 == "isdb_s_bs" {
            assert!(rx.set_param("stream", "2").is_ok());
        } else {
            assert!(rx.set_param("layers", "B").is_ok());
        }
        assert!(rx.set_param("nope", "1").is_err());
        rx.reset();
    }
}
