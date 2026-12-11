// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

fn find(o: &rusty_air_sdr_core::RxOutput, id: &str, frag: &str) -> bool {
    o.decodes
        .iter()
        .any(|d| d.summary.starts_with(&format!("Packet {id}:")) && d.summary.contains(frag))
}
fn mix(x: &mut [C32], hz: f64) {
    let mut ph = 0.6f64;
    for v in x.iter_mut() {
        ph += 2.0 * PI * hz / RATE;
        *v *= C32::new(ph.cos() as f32, ph.sin() as f32);
    }
}
/// noise sigma per real/imag part for a carrier-to-noise ratio in 10 kHz
fn sigma(cnr: f64) -> f64 {
    (10f64.powf(-cnr / 10.0) * RATE / 10e3 / 2.0).sqrt()
}

#[test]
fn all_messages() {
    let o = run(
        receiver().as_mut(),
        &qi_signal(QiSig::default(), &packets(), RATE),
        4096,
    );
    assert_eq!(o.decodes.len(), 9, "{:?}", o.decodes);
    assert!(find(&o, "Signal strength", "160"));
    assert!(find(&o, "End power transfer", "charge complete"));
    assert!(find(&o, "Control error", "-10"));
    assert!(find(&o, "Received power", "80"));
    assert!(find(&o, "Charge status", "100 %"));
    assert!(find(&o, "Power control hold-off", "10 ms"));
    assert!(find(
        &o,
        "Configuration",
        "power class 0, maximum power value 12"
    ));
    assert!(find(&o, "Identification", "version 1.1"));
    assert!(find(&o, "Identification", "manufacturer code 001D"));
    assert!(find(&o, "Identification", "12345678"));
}

#[test]
fn impairments() {
    let n = |q: QiSig, x: Option<Vec<C32>>| {
        let x = x.unwrap_or_else(|| qi_signal(q, &packets(), RATE));
        run(receiver().as_mut(), &x, 4096).decodes.len()
    };
    let d = QiSig::default();
    for ppm in [40000.0, -40000.0] {
        assert_eq!(
            n(
                QiSig {
                    clock_ppm: ppm,
                    ..d
                },
                None
            ),
            9,
            "clock {ppm}"
        );
    }
    for depth in [0.10, 0.03] {
        assert_eq!(n(QiSig { depth, ..d }, None), 9, "depth {depth}");
    }
    for off in [3000.0, -3000.0] {
        let mut x = qi_signal(d, &packets(), RATE);
        mix(&mut x, off);
        assert_eq!(n(d, Some(x)), 9, "offset {off}");
    }
    assert_eq!(
        n(
            QiSig {
                wander_hz: 0.5,
                wander_depth: 0.04,
                ..d
            },
            None
        ),
        9,
        "wander"
    );
    // a wrong checksum and a wrong parity: nothing
    let mut p = qi_packet(&[0x04, 0x30], 12);
    let k = p.len() - 3;
    p[k] ^= 1;
    let mut p2 = qi_packet(&[0x04, 0x31], 12);
    p2[12 + 9] ^= 1;
    assert_eq!(n(d, Some(qi_signal(d, &[p, p2], RATE))), 0);
}

#[test]
fn noise_blocks_robust() {
    // 55 dB carrier to noise in 10 kHz (the load modulation is 5 %, so about 29 dB for the modulation): all 9, no extra
    for s in 1..=3 {
        let mut x = qi_signal(QiSig::default(), &packets(), RATE);
        add_noise(&mut x, sigma(55.0), s);
        mix(&mut x, 1000.0);
        assert_eq!(
            run(receiver().as_mut(), &x, 4096).decodes.len(),
            9,
            "seed {s}"
        );
    }
    let x = qi_signal(QiSig::default(), &packets(), RATE);
    let want = events_of(&run(receiver().as_mut(), &x, 4096));
    for b in [1, 37] {
        assert_eq!(
            events_of(&run(receiver().as_mut(), &x, b)),
            want,
            "block {b}"
        );
    }
    for k in 0..4 {
        let mut x = vec![C32::new((k % 2) as f32, 0.0); (RATE * 60.0) as usize];
        add_noise(&mut x, sigma(45.0), 200 + k);
        assert!(
            run(receiver().as_mut(), &x, 4096).decodes.is_empty(),
            "false packets, run {k}"
        );
    }
    robustness(receiver(), RATE);
}

fn events_of(o: &rusty_air_sdr_core::RxOutput) -> Vec<String> {
    o.decodes.iter().map(|d| d.summary.clone()).collect()
}
