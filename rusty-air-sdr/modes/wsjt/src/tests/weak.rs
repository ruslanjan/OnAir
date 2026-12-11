// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The slot decoders at the two ends of their range: signals with no noise at all (where the sync search once took the
//! keying sidebands of a signal for sync tones) and signals near the decoding limit; and a receiver whose stream does
//! not start at the start of a slot.

use super::*;

#[test]
fn clean_signals_decode_without_false_decodes() {
    // no noise, and 40 dB over the noise: every station, and nothing that was not sent
    for mode in [Mode::Jt65, Mode::Jt9, Mode::Q65, Mode::Fst4] {
        check(Make::new(mode, 99.0), -99.0);
        check(Make::new(mode, 40.0), -99.0);
    }
}

#[test]
fn jt65_one_strong_station() {
    // one station alone and no noise: the bins beside it hold nothing but its own sidebands
    let sp = spec_cfg(Mode::Jt65, 0, 0.0);
    let n = ((sp.period + 6.0) * AUDIO_RATE) as usize;
    let mut c = vec![Complex32::default(); n];
    let msg = "W9XYZ K1ABC RRR";
    assert!(add_transmission(
        Mode::Jt65,
        msg,
        1276.0,
        0.5,
        AUDIO_RATE,
        3.0 + sp.t0 - 0.25,
        0,
        sp.period,
        &mut c
    ));
    let sl = Slot::new(Mode::Jt65, c.iter().map(|v| v.re).collect(), -3.0);
    let d = decode_slot(&sl, &mut DecState::default());
    assert_eq!(
        msgs(&d).into_iter().collect::<Vec<_>>(),
        vec![msg.to_owned()]
    );
}

#[test]
fn fst4_near_the_limit() {
    // the 0 dB station at -23 dB in 2500 Hz (FST4-60); the others are 3 dB and more below it
    check(Make::new(Mode::Fst4, -23.0), -0.5);
}

#[test]
fn receiver_stream_that_starts_mid_slot() {
    // a recording that starts 20 s into a minute: with the time of its first sample the 60 s slots are found
    let mut x = baseband(Mode::Jt9, 20.0 + 60.0 + 60.0 + 8.0, -5.0, 11);
    x.drain(..(20.0 * AUDIO_RATE) as usize);
    let mut rx = WsjtRx::new(ModeId("jt9")).inline();
    assert!(rx.set_param("stream_utc", "soon").is_err());
    rx.set_param("stream_utc", &format!("{}", T0 + 20.0))
        .expect("stream_utc");
    assert!(
        rx.params()
            .iter()
            .any(|p| p.key == "clock" && p.value == "stream")
    );
    let (mut out, mut tables) = (Vec::new(), 0);
    feed(&mut rx, &x, 600, &mut out, &mut tables);
    let sent: BTreeSet<&str> = test_stations(Mode::Jt9).iter().map(|s| s.msg).collect();
    let got: BTreeSet<String> = out
        .iter()
        .filter_map(|d| {
            d.fields
                .iter()
                .find(|(k, _)| k == "message")
                .map(|(_, v)| v.clone())
        })
        .collect();
    assert_eq!(got.len(), sent.len(), "{got:?}");
    assert!(got.iter().all(|m| sent.contains(m.as_str())), "{got:?}");
    // T0 = 22:14:00 UTC: the first whole slot of the stream is the one of 22:15:00
    assert!(out.iter().all(|d| {
        d.fields
            .iter()
            .any(|(k, v)| k == "slot_utc" && v == "221500")
    }));
}

#[test]
fn fst4_gives_nothing_for_the_tones_of_other_modes() {
    // Steady 4-FSK of another mode gives soft bits of mostly one sign, and the all-zero word is a codeword with a
    // good CRC: strong WSPR and JT4 signals, read as FST4 and FST4W of each period that fits, decode to nothing.
    for (from, periods) in [
        (Mode::Wspr, &[30.0, 60.0, 120.0][..]),
        (Mode::Jt4, &[15.0, 30.0, 60.0][..]),
    ] {
        for snr in [99.0, 0.0] {
            let mut sl = make_slot(Make::new(from, snr));
            for &period in periods {
                for mode in [Mode::Fst4, Mode::Fst4w] {
                    if mode == Mode::Fst4w && period < 120.0 {
                        continue;
                    }
                    sl.mode = mode;
                    sl.period = period;
                    sl.dt_min = -crate::wave::dt_low(mode, period);
                    sl.dt_max = crate::wave::dt_range(mode, period);
                    let d = decode_slot(&sl, &mut DecState::default());
                    assert!(
                        d.is_empty(),
                        "{from:?} at {snr} dB as {mode:?}-{period}: {:?}",
                        msgs(&d)
                    );
                }
            }
        }
    }
}
