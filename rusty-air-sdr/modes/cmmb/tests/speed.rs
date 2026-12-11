// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Speed of the generator and the receiver (ignored; run with --ignored --nocapture).

use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};
use rusty_air_sdr_mode_cmmb::receiver::*;
use rusty_air_sdr_mode_cmmb::signal::*;
#[test]
#[ignore]
fn speed() {
    for snr in [30.0, 4.0, -30.0] {
        let mut g = CmmbGen::new(
            SignalConfig {
                snr_db: snr,
                ..Default::default()
            },
            test_packet_source(1),
        );
        let mut buf = vec![Complex32::new(0.0, 0.0); 10_000_000];
        let t = std::time::Instant::now();
        g.generate_into(&mut buf);
        let tg = t.elapsed().as_secs_f64();
        let mut rx = CmmbReceiver::new();
        let t = std::time::Instant::now();
        let mut o = RxOutput::default();
        for c in buf.chunks(4096) {
            rx.process(c, &mut o);
            o.clear();
        }
        eprintln!(
            "snr {snr}: generator {tg:.2} s, receiver {:.2} s per second of signal",
            t.elapsed().as_secs_f64()
        );
    }
}
