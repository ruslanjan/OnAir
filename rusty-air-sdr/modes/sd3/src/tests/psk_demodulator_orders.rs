// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn qo(
    fs: f64,
    c: crate::qo100::Qo100GenCfg,
    rx_lo: &str,
    secs: f64,
    block: usize,
) -> (crate::qo100::Qo100Receiver, Vec<Decode>, RxOutput) {
    use crate::qo100::*;
    let mut g = Qo100Gen::new(fs, c);
    let mut rx = Qo100Receiver::new(fs);
    rx.set_param("lo", rx_lo).unwrap();
    let (d, o) = run(&mut g, &mut rx, (secs * fs) as usize, block);
    eprintln!("{} | {}", rx.status().text, rx.plain_status());
    (rx, d, o)
}

#[test]
fn qo100_beacon_lock() {
    use crate::qo100::*;
    for lo in ["9750", "10600"] {
        let c = Qo100GenCfg {
            lo: lo.parse::<f64>().unwrap() * 1e6,
            err_offset_hz: -4000.0,
            ..Default::default()
        };
        let truth = c.err_hz(5.0);
        let (rx, d, o) = qo(2.5e6, c, lo, 5.0, 4096);
        let e = rx.lnb_error().expect("locked");
        eprintln!(
            "LO {lo}: LNB error {e:.1} Hz, truth {truth:.1} Hz, {} signals",
            rx.signals().len()
        );
        assert_eq!(rx.state(), 2);
        assert!((e - truth).abs() < 15.0, "{e} vs {truth}");
        assert!(d.iter().any(|d| d.fields.iter().any(|f| f.1 == "lock")));
        let tc = rx
            .signals()
            .iter()
            .find(|s| (s.rf - TEST_CARRIER_HZ).abs() < 200.0)
            .expect("test carrier");
        assert!((tc.rf - TEST_CARRIER_HZ).abs() < 60.0, "{}", tc.rf);
        assert!(rx.beacons()[1].found, "PSK beacon");
        // the SSB stations' tones (650 Hz and more apart: listed one by one)
        let tones = rx
            .signals()
            .iter()
            .filter(|s| SSB_DIALS_HZ.iter().any(|&d| s.rf > d && s.rf < d + 2300.0))
            .count();
        assert!(tones >= 8, "{tones} SSB tones");
        assert!(
            o.tables
                .iter()
                .any(|t| t.key == "signals" && !t.rows.is_empty())
        );
    }
}

#[test]
fn qo100_whole_downlink_datv() {
    use crate::qo100::*;
    let (rx, _, o) = qo(10e6, Qo100GenCfg::default(), "9750", 3.0, 8192);
    for d in rx.datv() {
        eprintln!(
            "DATV {:.3} MHz bw {:.0} kHz sym {:.0} k {:.1} dB {}",
            d.rf / 1e6,
            d.bw3 / 1e3,
            d.sym / 1e3,
            d.snr_db,
            d.looks_dvbs
        );
    }
    assert_eq!(rx.state(), 2);
    let b = rx.datv().iter().find(|d| d.beacon).expect("DATV beacon");
    assert!((b.rf - DATV_BEACON_HZ).abs() < 30e3 && (b.sym - DATV_BEACON_SYM).abs() < 0.2e6);
    let d2 = rx
        .datv()
        .iter()
        .find(|d| (d.rf - DATV2_HZ).abs() < 30e3)
        .expect("333 ksym/s carrier");
    assert!((d2.sym - DATV2_SYM).abs() < 60e3, "{}", d2.sym);
    assert!((b.iff - if_of(DATV_BEACON_HZ - SYNTH_ERR_HZ, 9750e6)).abs() < 40e3);
    assert!(o.tables.iter().any(|t| t.key == "datv"));
}

#[test]
fn qo100_listen_and_dropout() {
    use crate::qo100::*;
    use rusty_air_sdr_dsp::goertzel::tone_amplitude;
    let c = Qo100GenCfg {
        drop_at: 3.5,
        drop_sec: 4.0,
        ..Default::default()
    };
    let fs = 2.5e6;
    let mut g = Qo100Gen::new(fs, c.clone());
    let mut rx = Qo100Receiver::new(fs);
    rx.set_param("listen", "true").unwrap();
    rx.set_param("dial_mhz", "10489.540").unwrap();
    let mut buf = vec![Complex32::default(); 8192];
    let mut out = RxOutput::default();
    let (mut audio, mut events, mut held) = (Vec::new(), Vec::new(), false);
    for _ in 0..(10.0 * fs / 8192.0) as usize {
        g.generate(&mut buf);
        out.clear();
        rx.process(&buf, &mut out);
        events.append(&mut out.decodes);
        if let Some(a) = out.audio.take() {
            assert_eq!(a.rate, 48_000);
            audio.extend(a.samples);
        }
        held |= rx.state() == 3;
    }
    eprintln!("{}", rx.status().text);
    // audio of the first station (tones 450, 1100, 2100 Hz over its dial), once the correction is in
    let a = &audio[audio.len() - 96_000..];
    let (t1, t2, off) = (
        tone_amplitude(a, 48e3, 1100.0),
        tone_amplitude(a, 48e3, 2100.0),
        tone_amplitude(a, 48e3, 1600.0),
    );
    eprintln!("tones {t1:.4} {t2:.4}, between {off:.4}");
    assert!(t1 > 5.0 * off && t2 > 5.0 * off);
    assert!(held, "held while the beacons were off");
    assert!(
        events
            .iter()
            .any(|d| d.fields.iter().any(|f| f.1 == "lost"))
    );
    assert_eq!(rx.state(), 2, "locked again");
    assert!((rx.lnb_error().unwrap() - c.err_hz(10.0)).abs() < 20.0);
}

#[test]
fn qo100_block_sizes() {
    let mut res = Vec::new();
    for b in [1usize, 37, 4096] {
        let (_, d, _) = qo(2.5e6, crate::qo100::Qo100GenCfg::default(), "9750", 3.0, b);
        res.push(d.iter().map(|d| d.fields.clone()).collect::<Vec<_>>());
    }
    assert!(!res[0].is_empty());
    assert_eq!(res[0], res[1]);
    assert_eq!(res[0], res[2]);
}

pub(super) fn psk(
    c: crate::pskrx::PskGenCfg,
    sync: &str,
    scr: &str,
    diff: &str,
    secs: f64,
    block: usize,
) -> (
    crate::pskrx::PskReceiver,
    Vec<Decode>,
    Vec<crate::pskd::Bits>,
) {
    use crate::pskrx::*;
    let fs = RATE;
    let mut g = PskGen::new(fs, c);
    let mut rx = PskReceiver::new(fs);
    rx.set_param("sync", sync).unwrap();
    rx.set_param("scrambler", scr).unwrap();
    rx.set_param("diff", diff).unwrap();
    let (d, _) = run(&mut g, &mut rx, (secs * fs) as usize, block);
    eprintln!("{} | cfo {:+.1} Hz", rx.status().text, rx.cfo_hz());
    if let Some(a) = rx.analysis() {
        eprintln!("{:?}", a.log);
    }
    let p = g.payloads.clone();
    (rx, d, p)
}

/// Frames whose bits are one of the payloads sent.
pub(super) fn psk_frames_ok(d: &[Decode], payloads: &[crate::pskd::Bits]) -> usize {
    let packed: Vec<String> = payloads
        .iter()
        .map(|p| {
            crate::pskd::pack_bits(p)
                .iter()
                .map(|b| format!("{b:02X}"))
                .collect()
        })
        .collect();
    d.iter()
        .filter(|d| {
            d.fields
                .iter()
                .any(|f| f.0 == "hex" && packed.contains(&f.1))
        })
        .count()
}

#[test]
fn psk_demodulator_orders() {
    use crate::pskd::{Diff, Order, Scrambler};
    use crate::pskrx::PskGenCfg;
    let cases = [
        (
            Order::Bpsk,
            1200.0,
            Diff::None,
            Scrambler::None,
            "none",
            "none",
            10.0,
            1500.0,
        ),
        (
            Order::Qpsk,
            9600.0,
            Diff::None,
            Scrambler::Ccsds,
            "CCSDS",
            "none",
            12.0,
            -8000.0,
        ),
        (
            Order::Psk8,
            4800.0,
            Diff::None,
            Scrambler::None,
            "none",
            "none",
            18.0,
            3000.0,
        ),
        (
            Order::Bpsk,
            2400.0,
            Diff::NrzM,
            Scrambler::G3ruh,
            "G3RUH",
            "NRZ-M",
            10.0,
            -20000.0,
        ),
        (
            Order::Oqpsk,
            4800.0,
            Diff::None,
            Scrambler::None,
            "none",
            "none",
            16.0,
            800.0,
        ),
    ];
    for (o, baud, diff, scr, s, df, snr, cfo) in cases {
        let c = PskGenCfg {
            order: o,
            baud,
            diff,
            scr,
            snr_db: snr,
            cfo_hz: cfo,
            clock_ppm: 50.0,
            ..Default::default()
        };
        let (rx, d, p) = psk(c, "1ACFFC1D", s, df, 4.0, 4096);
        let ok = psk_frames_ok(&d, &p);
        eprintln!(
            "{o:?} {baud} Bd at {snr} dB: {ok} frames right of {}",
            d.len()
        );
        assert!(rx.locked() && rx.order() == o, "{o:?}");
        assert!((rx.baud() - baud).abs() < 0.01 * baud);
        assert!(
            (rx.cfo_hz() - cfo).abs() < 0.02 * baud + 20.0,
            "{}",
            rx.cfo_hz()
        );
        assert!(ok >= 2, "{o:?}: {ok} frames");
    }
}

#[test]
fn psk_doppler_and_block_sizes() {
    use crate::pskrx::PskGenCfg;
    // a satellite's Doppler ramp (as the C++ test: 4800 Bd, 150 Hz/s), and a narrow signal in the 200 kHz span (the zoom)
    let c = PskGenCfg {
        baud: 4800.0,
        snr_db: 16.0,
        doppler: 150.0,
        ..Default::default()
    };
    let (rx, d, p) = psk(c, "1ACFFC1D", "none", "none", 6.0, 4096);
    assert!(rx.locked());
    assert!(psk_frames_ok(&d, &p) >= 10);
    let c = PskGenCfg {
        baud: 300.0,
        snr_db: 16.0,
        cfo_hz: 4000.0,
        ..Default::default()
    };
    let (rx, d, p) = psk(c, "1ACFFC1D", "none", "none", 10.0, 4096);
    assert!(rx.locked() && (rx.baud() - 300.0).abs() < 3.0);
    assert!(psk_frames_ok(&d, &p) >= 1);
    // noise alone never locks
    let mut g = crate::pskrx::PskGen::new(
        crate::pskrx::RATE,
        PskGenCfg {
            snr_db: -60.0,
            ..Default::default()
        },
    );
    let mut rx = crate::pskrx::PskReceiver::new(crate::pskrx::RATE);
    let _ = run(&mut g, &mut rx, (4.0 * crate::pskrx::RATE) as usize, 4096);
    assert!(!rx.locked());
    let mut res = Vec::new();
    for b in [1usize, 37, 4096] {
        let c = PskGenCfg {
            baud: 2400.0,
            snr_db: 14.0,
            cfo_hz: 500.0,
            ..Default::default()
        };
        let (_, d, _) = psk(c, "1ACFFC1D", "none", "none", 3.0, b);
        res.push(d.iter().map(|d| d.fields.clone()).collect::<Vec<_>>());
    }
    assert!(res[0].len() > 1);
    assert_eq!(res[0], res[1]);
    assert_eq!(res[0], res[2]);
}
