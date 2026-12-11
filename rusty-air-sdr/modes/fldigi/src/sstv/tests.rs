// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
use super::*;
use crate::common::testutil::{Opt, abuse, run};
use rusty_air_sdr_core::Receiver;

/// Mean absolute error per channel between the last finished picture and the test picture (`grey`: compare luminance).
fn picture_error(out: &[RxOutput], mode: usize, grey: bool) -> Option<(f64, String)> {
    let sp = &table()[mode];
    let im = out
        .iter()
        .flat_map(|o| o.images.iter())
        .rfind(|i| !i.partial)?;
    assert_eq!(
        (im.width as usize, im.height as usize),
        (sp.width, sp.height)
    );
    let want = test_picture(sp.width, sp.height);
    let (mut e, mut n) = (0.0, 0usize);
    // skip the first and last rows: the receiver may start a line late
    for y in 4..sp.height - 4 {
        for x in 0..sp.width {
            let i = y * sp.width + x;
            let (a, b) = (&im.rgba[i * 4..i * 4 + 3], &want[i * 3..i * 3 + 3]);
            if grey {
                let l = |p: &[u8]| 0.299 * p[0] as f64 + 0.587 * p[1] as f64 + 0.114 * p[2] as f64;
                e += (l(a) - l(b)).abs();
                n += 1;
            } else {
                for c in 0..3 {
                    e += (a[c] as f64 - b[c] as f64).abs();
                    n += 1;
                }
            }
        }
    }
    let summary = out
        .iter()
        .flat_map(|o| o.decodes.iter())
        .map(|d| d.summary.clone())
        .collect::<Vec<_>>()
        .join(" | ");
    Some((e / n as f64, summary))
}

#[test]
fn robot36_vis_noise() {
    let mut g = SstvGen::new(0, true, 0.0, 0.0);
    let mut rx = SstvReceiver::new();
    let r = run(
        &mut g,
        &mut rx,
        &Opt {
            seconds: 39.0,
            snr_db: Some(10.0),
            ..Default::default()
        },
    );
    let (err, sum) = picture_error(&r.out, 0, false).expect("no picture");
    assert!(sum.contains("Robot 36"), "{sum}");
    assert!(err < 20.0, "error {err}: {sum}");
    let d = r.out.iter().flat_map(|o| o.decodes.iter()).next().unwrap();
    assert!(
        d.fields.iter().any(|(k, v)| k == "vis" && v == "8"),
        "{:?}",
        d.fields
    );
    assert!(
        r.out
            .iter()
            .flat_map(|o| o.images.iter())
            .filter(|i| i.partial)
            .count()
            > 20
    );
    assert_eq!(r.out.iter().map(|o| o.decodes.len()).sum::<usize>(), 1);
}

#[test]
fn robot12_offset_clock_no_vis() {
    // no VIS header: the picture starts from the sync pulses; 60 Hz off and a 300 ppm clock error
    let mut g = SstvGen::new(15, false, 60.0, 300.0);
    let mut rx = SstvReceiver::new();
    let r = run(
        &mut g,
        &mut rx,
        &Opt {
            seconds: 16.0,
            snr_db: Some(15.0),
            ..Default::default()
        },
    );
    let (err, sum) = picture_error(&r.out, 15, true).expect("no picture");
    assert!(sum.contains("Robot 12 B&W"), "{sum}");
    assert!(err < 25.0, "error {err}: {sum}");
}

#[test]
fn martin_m1_vis_offset() {
    let mut g = SstvGen::new(2, true, -40.0, 100.0);
    let mut rx = SstvReceiver::new();
    let r = run(
        &mut g,
        &mut rx,
        &Opt {
            seconds: 117.0,
            snr_db: Some(12.0),
            ..Default::default()
        },
    );
    let (err, sum) = picture_error(&r.out, 2, false).expect("no picture");
    assert!(sum.contains("Martin M1"), "{sum}");
    assert!(err < 20.0, "error {err}: {sum}");
}

#[test]
fn block_sizes() {
    let mut sums = Vec::new();
    for block in [1, 37, 4096] {
        let mut g = SstvGen::new(14, true, 0.0, 0.0);
        let mut rx = SstvReceiver::new();
        let r = run(
            &mut g,
            &mut rx,
            &Opt {
                seconds: 10.5,
                snr_db: Some(15.0),
                block,
                ..Default::default()
            },
        );
        let (err, sum) = picture_error(&r.out, 14, true).expect("no picture");
        assert!(err < 25.0, "block {block}: error {err}");
        sums.push(sum);
    }
    assert_eq!(sums[0], sums[1]);
    assert_eq!(sums[0], sums[2]);
}

#[test]
fn bad_input_and_noise() {
    let mut rx = SstvReceiver::new();
    abuse(&mut rx);
    struct Silent;
    impl Generator for Silent {
        fn mode(&self) -> ModeId {
            ID
        }
        fn generate(&mut self, out: &mut [Complex32]) {
            out.fill(Complex32::default());
        }
    }
    let mut rx = SstvReceiver::new();
    let r = run(
        &mut Silent,
        &mut rx,
        &Opt {
            seconds: 30.0,
            snr_db: Some(0.0),
            ..Default::default()
        },
    );
    assert_eq!(r.out.iter().map(|o| o.decodes.len()).sum::<usize>(), 0);
    assert!(rx.set_param("noise_filter", "false").is_ok());
    assert!(rx.set_param("noise_filter", "x").is_err());
}

#[test]
fn tuned_beside_the_signal_no_vis() {
    // 250 Hz off either way: the sync pulses are at 1450 or 950 Hz, black at 1750 or 1250 Hz
    for off in [250.0, -250.0, 180.0, -120.0] {
        let mut g = SstvGen::new(15, false, off, 0.0);
        let mut rx = SstvReceiver::new();
        let r = run(
            &mut g,
            &mut rx,
            &Opt {
                seconds: 16.0,
                snr_db: Some(15.0),
                ..Default::default()
            },
        );
        let (err, sum) =
            picture_error(&r.out, 15, true).unwrap_or_else(|| panic!("no picture at {off} Hz"));
        assert!(sum.contains("Robot 12 B&W"), "{off} Hz: {sum}");
        assert!(err < 25.0, "{off} Hz: error {err}: {sum}");
        let d = r.out.iter().flat_map(|o| o.decodes.iter()).next().unwrap();
        let got: f64 = d
            .fields
            .iter()
            .find(|(k, _)| k == "offset_hz")
            .unwrap()
            .1
            .parse()
            .unwrap();
        assert!((got - off).abs() < 25.0, "{off} Hz: measured {got}");
    }
}

#[test]
fn samples_lost_on_the_way() {
    // a receiver or a recording that drops samples: the lines come 5 ms and then 11 ms early, and 8 ms late
    for mode in [15, 4] {
        let sp = &table()[mode];
        let secs = sp.total_lines as f64 * sp.line_ms / 1e3 + 3.0;
        let mut g = SstvGen::new(mode, false, 30.0, 0.0);
        let mut iq = vec![Complex32::default(); (secs * 12000.0) as usize];
        g.generate(&mut iq);
        let at = |part: f64| (part * sp.total_lines as f64 * sp.line_ms * 12.0) as usize;
        iq.drain(at(0.7)..at(0.7) + 132);
        let quiet = vec![Complex32::default(); 96];
        iq.splice(at(0.45)..at(0.45), quiet);
        iq.drain(at(0.2)..at(0.2) + 60);
        let mut rx = SstvReceiver::new();
        let mut out = Vec::new();
        for c in iq.chunks(4096) {
            let mut o = RxOutput::default();
            rx.process(c, &mut o);
            out.push(o);
        }
        let decodes: Vec<_> = out.iter().flat_map(|o| o.decodes.iter()).collect();
        assert_eq!(
            decodes.len(),
            1,
            "{}: {:?}",
            sp.name,
            decodes.iter().map(|d| &d.summary).collect::<Vec<_>>()
        );
        // one picture, complete; the few lines at each jump are displaced, the rest is in place
        let (err, sum) = picture_error(&out, mode, true).expect("no complete picture");
        assert!(
            sum.contains(&format!("{} of {} lines", sp.height, sp.height)),
            "{sum}"
        );
        assert!(err < 12.0, "{}: error {err}", sp.name);
    }
}

#[test]
fn a_picture_that_stops_half_way_ends() {
    // the transmitter goes off after 5 of 12 seconds; noise goes on
    struct Stops(SstvGen, usize);
    impl Generator for Stops {
        fn mode(&self) -> ModeId {
            ID
        }
        fn generate(&mut self, out: &mut [Complex32]) {
            self.0.generate(out);
            let on = self.1.min(out.len());
            out[on..].fill(Complex32::default());
            self.1 -= on;
        }
    }
    let mut g = Stops(SstvGen::new(15, false, 0.0, 0.0), 5 * 12000);
    let mut rx = SstvReceiver::new();
    let r = run(
        &mut g,
        &mut rx,
        &Opt {
            seconds: 12.0,
            snr_db: Some(15.0),
            ..Default::default()
        },
    );
    let sums: Vec<_> = r
        .out
        .iter()
        .flat_map(|o| o.decodes.iter())
        .map(|d| d.summary.clone())
        .collect();
    assert_eq!(sums.len(), 1, "{sums:?}");
    assert!(sums[0].contains("(cut off)"), "{sums:?}");
    assert!(!rx.status().locked);
}
