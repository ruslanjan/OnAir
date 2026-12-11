// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// DVB-NIP over the air: the mode's test signal at Es/N0 7 dB (QPSK 2/3), +150 kHz, +35 ppm gives the announcement
/// channel, the NIF, the service list and every file of the three FLUTE sessions, MD5 checked.
#[test]
pub(super) fn nip_mode_over_the_air() {
    use crate::nip::{NipReceiver, make_test_stream, nip_signal};
    use rusty_air_sdr_core::{Receiver, RxOutput};
    let mut sig = nip_signal(SignalConfig {
        sample_rate: crate::receiver::RATE,
        symbol_rate: 2e6,
        esn0_db: 7.0,
        cfo_hz: 150e3,
        clock_ppm: 35.0,
        seed: 22,
        ..Default::default()
    });
    let mut rx = NipReceiver::new();
    let mut out = RxOutput::default();
    let mut x = vec![Complex32::new(0.0, 0.0); 37 * 1000];
    let mut decodes = Vec::new();
    for _ in 0..(1.4 * crate::receiver::RATE / x.len() as f64) as usize {
        sig.generate(&mut x);
        out.clear();
        rx.process(&x, &mut out);
        decodes.extend(out.decodes.drain(..).map(|d| d.summary));
    }
    eprintln!("{decodes:#?}\n{}", rx.status().text);
    let t = make_test_stream();
    for f in t
        .announce
        .iter()
        .chain(&t.config_files)
        .chain(&t.media_files)
    {
        assert_eq!(
            rx.stack().file_data(&f.location),
            Some(&f.data[..]),
            "{}",
            f.location
        );
    }
    assert!(
        decodes
            .iter()
            .any(|d| d.starts_with("Service list Test FTA: Test One HD, Test Two"))
    );
    assert!(
        decodes
            .iter()
            .any(|d| d.starts_with("Network information: TestSat (2 streams), Other (1 streams)"))
    );
    assert!(rx.status().locked);
}
