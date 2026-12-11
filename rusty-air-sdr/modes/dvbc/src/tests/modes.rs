// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The modes as the application sees them: generator, receiver, decodes, status; bad settings and junk input.

use crate::MODES;
use rusty_air_sdr_core::{Complex32, Decode, ModeDef, RxOutput};

pub fn mode(id: &str) -> &'static ModeDef {
    MODES.iter().find(|m| m.info.id.0 == id).expect("mode")
}

pub fn receive(
    id: &str,
    x: &[Complex32],
    block: usize,
    params: &[(&str, &str)],
) -> (Vec<Decode>, String, bool) {
    let mut rx = (mode(id).receiver)();
    for (k, v) in params {
        rx.set_param(k, v).expect("param");
    }
    let mut out = RxOutput::default();
    for c in x.chunks(block.max(1)) {
        rx.process(c, &mut out);
    }
    let st = rx.status();
    (out.decodes, st.text, st.locked)
}

pub fn generated(id: &str, seconds: f64) -> Vec<Complex32> {
    let m = mode(id);
    let mut g = (m.generator.expect("generator"))();
    let mut x = vec![Complex32::new(0.0, 0.0); (seconds * m.info.sample_rate) as usize];
    g.generate(&mut x);
    x
}

#[test]
fn modes_are_listed() {
    for m in MODES {
        assert!(rusty_air_sdr_core::GROUPS.contains(&m.info.group));
        assert_eq!((m.receiver)().mode(), m.info.id);
        assert_eq!((m.generator.unwrap())().mode(), m.info.id);
    }
}

#[test]
fn dvbc_receives_its_generator() {
    let x = generated("dvb_c", 1.2);
    let (d, text, locked) = receive("dvb_c", &x, 4096, &[]);
    let s: Vec<String> = d.iter().map(|d| d.summary.clone()).collect();
    eprintln!("{s:#?}\n{text}");
    assert_eq!(
        s.iter()
            .filter(|v| v.starts_with("Signal: DVB-C 64-QAM 6.952 Msym/s"))
            .count(),
        1,
        "{s:?}"
    );
    assert!(s.iter().any(|v| v.contains("RustyAirSDR One")), "{s:?}");
    assert!(locked, "{text}");
}

#[test]
fn junk_and_bad_settings() {
    for m in MODES {
        let mut rx = (m.receiver)();
        for p in rx.params() {
            let _ = rx.set_param(&p.key, "nonsense");
            let _ = rx.set_param(&p.key, "-1e300");
            let _ = rx.set_param(&p.key, "NaN");
        }
        rx.reset();
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        let mut s = 7u32;
        let x: Vec<Complex32> = (0..300_000)
            .map(|i| {
                s = s.wrapping_mul(1103515245).wrapping_add(12345);
                if i % 5000 == 0 {
                    Complex32::new(f32::NAN, f32::INFINITY)
                } else {
                    Complex32::new(
                        (s >> 16) as f32 / 65536.0 - 0.5,
                        (s & 0xFFFF) as f32 / 65536.0 - 0.5,
                    )
                }
            })
            .collect();
        for c in x.chunks(4093) {
            rx.process(c, &mut out);
        }
        let _ = rx.status();
    }
}

#[test]
fn dvbc2_receives_its_generator() {
    // no set_tuning: the receiver has to find the absolute carrier index itself
    let x = generated("dvb_c2", 1.0);
    let (d, text, locked) = receive("dvb_c2", &x, 8192, &[]);
    let s: Vec<String> = d.iter().map(|d| d.summary.clone()).collect();
    eprintln!("{s:#?}\n{text}");
    assert_eq!(
        s.iter()
            .filter(|v| v
                .starts_with("Signal: DVB-C2 GI 1/64, data slice 1 (Type 1) PLP 1 256-QAM 5/6"))
            .count(),
        1,
        "{s:?}"
    );
    assert!(s.iter().any(|v| v.contains("RustyAirSDR One")), "{s:?}");
    assert!(locked, "{text}");
}
