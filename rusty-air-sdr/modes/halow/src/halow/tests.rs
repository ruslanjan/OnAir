// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The HaLow test schedule through the receiver.

use super::mac::*;
use super::phy::*;
use super::rx::HalowReceiver;
use super::testsig::{GenCfg, GenFrame, HalowGen, frame_seconds};
use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput};

fn run_with(c: GenCfg, secs: f64, block: usize, set: &[(&str, &str)]) -> Vec<Decode> {
    let rate = c.rate;
    let mut g = HalowGen::new(c);
    let mut rx = HalowReceiver::new(rate);
    for (k, v) in set {
        rx.set_param(k, v).unwrap();
    }
    rx.set_tuning(863.5e6, 0.0);
    let total = (secs * rate) as usize;
    let mut buf = vec![Complex32::default(); 65536];
    let mut out = RxOutput::default();
    let mut d = Vec::new();
    let mut done = 0;
    while done < total {
        let n = buf.len().min(total - done);
        g.generate(&mut buf[..n]);
        for c in buf[..n].chunks(block) {
            out.clear();
            rx.process(c, &mut out);
            d.append(&mut out.decodes);
        }
        done += n;
    }
    d
}

fn cycle(c: &GenCfg) -> f64 {
    c.frames
        .iter()
        .map(|f| frame_seconds(f) + f.gap_sec)
        .sum::<f64>()
        + 0.002
}

fn sums(d: &[Decode]) -> Vec<String> {
    d.iter().map(|x| x.summary.clone()).collect()
}

fn check(d: &[Decode], want: &[&str]) {
    for w in want {
        assert!(
            d.iter().any(|x| x.summary.contains(w)),
            "missing {w}: {:#?}",
            sums(d)
        );
    }
}

const SCHEDULE: &[&str] = &[
    "S1G beacon 24:0A:C4:12:34:56 \"HaLow-Home\" (Espressif), WPA3-SAE, 1 MHz 1M MCS 0",
    "ch 3 864.5 MHz / 1 MHz",
    "S1G beacon 00:15:6D:AA:BB:01 \"Farm-Sensors\" (Ubiquiti), WPA2-PSK, 2 MHz short MCS 0",
    "S1G beacon 4C:5E:0C:00:11:22 \"OpenCam\" (MikroTik), Open, 4 MHz short MCS 0",
    "S1G beacon 02:11:22:33:44:55 \"c:",
    "1 MHz 1M MCS 10",
    "Probe response 02:11:22:33:44:55 \"Meter-Net\"",
    "data 24:0A:C4:12:34:56, 88 bytes, 2 MHz",
    "PPDU 2 MHz short MCS 3 (16-QAM 1/2), 2 streams, 90 bytes: SIG field read, spatial streams not decoded",
];

#[test]
fn schedule_at_10_db_with_offsets() {
    let mut c = GenCfg::new(super::RATE);
    c.snr_db = 10.0;
    c.cfo_hz = 2500.0;
    c.clock_ppm = 20.0;
    let secs = cycle(&c) * 2.0;
    let d = run_with(c, secs, 4096, &[]);
    check(&d, SCHEDULE);
    // the second pass knows the compressed SSID's name from the probe response
    check(&d, &["S1G beacon 02:11:22:33:44:55 \"Meter-Net\""]);
}

#[test]
fn every_mcs_at_34_db() {
    let sta = [0xB8, 0x27, 0xEB, 9, 9, 9];
    let mut frames = Vec::new();
    for w in [W1, W2, W4] {
        for mcs in 0..=10 {
            if data_bits_per_sym(w, mcs, 1) == 0 {
                continue;
            }
            for sgi in [false, true] {
                frames.push(GenFrame {
                    psdu: make_data_frame(
                        &[2, 0, 0, w as u8, mcs as u8, sgi as u8],
                        &sta,
                        40 + 7 * mcs as usize,
                    ),
                    width: w,
                    mcs,
                    sgi,
                    cfo_hz: -1500.0,
                    gap_sec: 0.001,
                    ..GenFrame::default()
                });
            }
        }
    }
    let n = frames.len();
    let mut c = GenCfg::new(super::RATE);
    c.frames = frames;
    c.snr_db = 34.0; // in 1 MHz: about 28 dB in the 4 MHz channel, what 256-QAM 5/6 needs
    c.clock_ppm = -10.0;
    c.looping = false;
    let secs = cycle(&c) + 0.01;
    let d = run_with(c, secs, 4096, &[("sub_scan", "false")]);
    let got = d
        .iter()
        .filter(|x| x.summary.starts_with("data 02:00:00:"))
        .count();
    assert_eq!(got, n, "{:#?}", sums(&d));
}

#[test]
fn eight_mhz_long_preamble_at_10_msps() {
    let mut c = GenCfg::new(10e6);
    c.frames.retain(|f| f.width == W8 || f.width == W1);
    c.snr_db = 20.0;
    c.cfo_hz = -3000.0;
    c.echo_delay_sec = 2e-6;
    c.echo_gain_db = -10.0;
    let secs = cycle(&c) + 0.01;
    let d = run_with(c, secs, 4096, &[("sub_scan", "false")]);
    check(&d, &["\"Lab-8MHz\"", "8 MHz long MCS 2", "\"HaLow-Home\""]);
}

#[test]
fn block_sizes_agree() {
    let mut c = GenCfg::new(super::RATE);
    c.frames.truncate(2);
    c.snr_db = 20.0;
    let secs = cycle(&c);
    let a = sums(&run_with(c.clone(), secs, 4096, &[]));
    assert_eq!(a.len(), 2, "{a:?}");
    for b in [1, 37] {
        assert_eq!(sums(&run_with(c.clone(), secs, b, &[])), a);
    }
}

#[test]
fn bad_input_does_not_panic() {
    let mut rx = HalowReceiver::new(super::RATE);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut r = crate::util::Rng::new(3);
    let x: Vec<Complex32> = (0..300_000)
        .map(|i| match i % 5000 {
            0 => Complex32::new(f32::NAN, 1.0),
            1 => Complex32::new(1e30, -1e30),
            _ => Complex32::new(r.gauss() as f32, r.gauss() as f32),
        })
        .collect();
    rx.process(&x, &mut out);
    for p in rx.params() {
        let v = match &p.kind {
            rusty_air_sdr_core::ParamKind::Choice(c) => c[2].clone(),
            _ => p.value.clone(),
        };
        rx.set_param(&p.key, &v).unwrap();
    }
    assert!(rx.set_param("width", "3 MHz").is_err());
    rx.process(&x, &mut out);
    // a tone and silence at other rates
    for rate in [2.4e6, 1e6, 20e6] {
        let mut rx = HalowReceiver::new(rate);
        let t: Vec<Complex32> = (0..50_000)
            .map(|i| Complex32::new((i as f32 * 0.1).cos(), (i as f32 * 0.1).sin()))
            .collect();
        rx.process(&t, &mut out);
    }
}

#[test]
fn sixteen_mhz_at_20_msps() {
    let mut c = GenCfg::new(20e6);
    c.frames.retain(|f| f.width == W16);
    c.snr_db = 25.0;
    c.cfo_hz = 4000.0;
    c.clock_ppm = 15.0;
    let secs = cycle(&c) + 0.002;
    let d = run_with(c, secs, 4096, &[("sub_scan", "false")]);
    check(
        &d,
        &[
            "\"Wide-16MHz\"",
            "16 MHz short MCS 1",
            "ch 16 910.0 MHz / 16 MHz",
        ],
    );
}
