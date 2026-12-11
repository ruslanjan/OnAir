// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! HF beacon detection on synthetic signals (port of tests/hfbeacon/test_hfbeacon_dsp.cpp): keyed carriers of known
//! frequency, level and time in Gaussian noise. What this verifies: detection, identity (keying, schedule arithmetic)
//! and SNR measurement on signals built from the specified rules; not the real beacons' exact timing.

use super::dsp::{Analyzer, HfbState, HfbTelemetry};
use super::list::{Beacon, Kind};
use super::signal::{Gen, GenSrc, SrcKind};
use super::*;
use rusty_air_sdr_core::Complex32;

const RATE_T: f64 = 192e3;
const FC: f64 = 7.0e6;
const VAR: f64 = 0.04;

fn mk(kind: Kind, off_hz: f64, letter: char, idx: i32, band: i32) -> Beacon {
    let khz = (FC + off_hz) / 1e3;
    Beacon {
        name: format!("{} {:.1}", kind.name(), khz),
        khz,
        kind,
        letter,
        ncdxf_idx: if kind == Kind::Ncdxf { idx } else { -1 },
        ncdxf_band: band,
        dash_idx: if kind == Kind::Dashes { idx } else { -1 },
        ..Beacon::default()
    }
}
fn letter(off: f64, c: char) -> Beacon {
    mk(Kind::Letter, off, c, -1, -1)
}
fn dashes(off: f64, i: i32) -> Beacon {
    mk(Kind::Dashes, off, '\0', i, -1)
}
fn ncdxf(off: f64, i: i32, b: i32) -> Beacon {
    mk(Kind::Ncdxf, off, '\0', i, b)
}

fn feed_for(an: &mut Analyzer, g: &mut Gen, sec: f64) {
    let mut buf = vec![Complex32::default(); 65536];
    let mut left = (sec * RATE_T) as usize;
    while left > 0 {
        let n = left.min(buf.len());
        g.generate(&mut buf[..n]);
        an.feed(&buf[..n]);
        left -= n;
    }
}
fn snap(an: &Analyzer) -> HfbTelemetry {
    an.fill()
}
fn heard_by_keying(s: &HfbState) -> bool {
    s.heard && s.conf == 2
}

#[test]
fn noise_only_hears_nothing() {
    let mut an = Analyzer::new();
    an.set_beacons(vec![
        letter(20000.0, 'D'),
        letter(20100.0, 'P'),
        dashes(30000.0, 0),
        dashes(40000.0, 2),
        ncdxf(50000.0, 3, 0),
        ncdxf(-20000.0, 3, 1),
        mk(Kind::Carrier, -40000.0, '\0', -1, -1),
    ]);
    let t0 = 1e9 - 1e9f64.rem_euclid(180.0);
    an.configure(RATE_T, FC, t0, true);
    let mut g = Gen::new(RATE_T, FC, t0, VAR, 1);
    feed_for(&mut an, &mut g, 300.0);
    let t = snap(&an);
    assert_eq!(t.channels, 7);
    let heard = t.beacons.iter().filter(|b| b.heard).count();
    let conf: i32 = t.beacons.iter().map(|b| b.conf).sum();
    assert!(
        heard == 0 && conf == 0,
        "noise: {heard} heard, conf sum {conf}"
    );
    assert!(
        an.false_runs() < 30,
        "noise: {} runs started in 300 s on 7 channels",
        an.false_runs()
    );
}

#[test]
fn single_letters_identity_and_snr() {
    let mut an = Analyzer::new();
    an.set_beacons(vec![
        letter(20000.0, 'D'),
        letter(20100.0, 'P'),
        letter(20200.0, 'S'),
        letter(20300.0, 'C'),
        letter(20400.0, 'K'),
    ]);
    an.configure(RATE_T, FC, 5000.0, false);
    let mut g = Gen::new(RATE_T, FC, 5000.0, VAR, 2);
    let l = |f: f64, c: char, snr: f64, unit: f64| GenSrc {
        kind: SrcKind::Letter,
        freq_hz: FC + f,
        letter: c,
        snr100_db: snr,
        unit,
        ..GenSrc::default()
    };
    g.add(l(20000.0, 'D', 12.0, 0.08)); // D at 12 dB
    g.add(l(20200.0, 'S', 9.0, 0.11)); // S at 9 dB, slower
    g.add(GenSrc {
        freq_hz: FC + 20300.0,
        snr100_db: 15.0,
        ..GenSrc::default()
    }); // steady carrier on C's channel
    g.add(l(20400.0, 'D', 12.0, 0.08)); // D keyed on K's channel
    feed_for(&mut an, &mut g, 60.0);
    let t = snap(&an);
    let b = &t.beacons;
    assert!(heard_by_keying(&b[0]), "D: {:?}", b[0]);
    assert!(
        (b[0].snr - 12.0).abs() < 2.0,
        "D SNR {} dB, sent 12",
        b[0].snr
    );
    assert!(!b[1].heard, "P (not sent) heard");
    assert!(heard_by_keying(&b[2]), "S: {:?}", b[2]);
    assert!(
        (b[2].snr - 9.0).abs() < 1.5,
        "S SNR {} dB, sent 9",
        b[2].snr
    );
    assert!(!b[3].heard, "steady carrier taken for C");
    assert!(!b[4].heard, "wrong letter taken for K");
}

#[test]
fn ppm_setting_finds_an_offset_radio() {
    // 15 ppm of 3.5948 MHz is 54 Hz; the ppm setting puts the channel on it
    let run = |ppm: f64| {
        let mut an = Analyzer::new();
        let mut b = letter(0.0, 'P');
        b.khz = 3594.8;
        an.set_beacons(vec![b]);
        an.set_ppm(ppm);
        let fc = 3.65e6;
        an.configure(RATE_T, fc, 0.0, false);
        let mut g = Gen::new(RATE_T, fc, 0.0, VAR, 3);
        g.add(GenSrc {
            kind: SrcKind::Letter,
            letter: 'P',
            snr100_db: 12.0,
            unit: 0.09,
            freq_hz: 3594.8e3 * (1.0 + 15e-6),
            ..GenSrc::default()
        });
        feed_for(&mut an, &mut g, 45.0);
        snap(&an).beacons[0].clone()
    };
    let (off, on) = (run(0.0), run(15.0));
    assert!(
        on.heard && (on.snr - 12.0).abs() < 1.5,
        "with 15 ppm: {on:?}"
    );
    assert!(
        !off.heard || off.snr < on.snr - 2.5,
        "without the ppm setting: {} vs {}",
        off.snr,
        on.snr
    );
}

#[test]
fn long_dashes_ladder_and_repeat() {
    // three frequencies of the ladder with the carrier 300 Hz off the listed frequency; confirmed across frequencies
    let mut an = Analyzer::new();
    an.set_beacons(vec![
        dashes(15000.0, 0),
        dashes(25000.0, 2),
        dashes(35000.0, 3),
        dashes(45000.0, 4),
    ]);
    an.configure(RATE_T, FC, 100.0, false);
    let mut g = Gen::new(RATE_T, FC, 100.0, VAR, 4);
    let d = |i: i32, f: f64, snr: f64, fade: f64| GenSrc {
        kind: SrcKind::Dashes,
        cycle0: 105.0,
        dash_idx: i,
        freq_hz: FC + f,
        snr100_db: snr,
        fade_depth_db: fade,
        ..GenSrc::default()
    };
    g.add(d(0, 15300.0, 20.0, 0.0));
    g.add(d(2, 25300.0, 15.0, 6.0));
    g.add(d(3, 35300.0, 12.0, 0.0));
    feed_for(&mut an, &mut g, 24.0); // less than one 27 s cycle after the first dash at 105 s
    let t = snap(&an);
    let b = &t.beacons;
    assert!(
        b[0].heard && b[1].heard && b[2].heard,
        "after 24 s: {:?}",
        (&b[0].note, &b[1].note, &b[2].note)
    );
    assert!(!b[3].heard, "step 4 (silent) heard");
    assert!(
        (b[0].snr - 20.0).abs() < 2.5,
        "dash 0 SNR {}, sent 20",
        b[0].snr
    );
    assert!(
        (b[2].snr - 12.0).abs() < 2.5,
        "dash 3 SNR {}, sent 12",
        b[2].snr
    );

    // a lone beacon: one dash is not enough, the repeat 27 s later confirms; a single random burst never does
    let mut an = Analyzer::new();
    an.set_beacons(vec![dashes(15000.0, 4), dashes(30000.0, 5)]);
    an.configure(RATE_T, FC, 0.0, false);
    let mut g = Gen::new(RATE_T, FC, 0.0, VAR, 5);
    g.add(GenSrc {
        kind: SrcKind::Dashes,
        snr100_db: 18.0,
        dash_idx: 4,
        freq_hz: FC + 15000.0,
        to: 100.0,
        ..GenSrc::default()
    });
    g.add(GenSrc {
        freq_hz: FC + 30000.0,
        snr100_db: 18.0,
        from: 20.0,
        to: 22.9,
        ..GenSrc::default()
    });
    feed_for(&mut an, &mut g, 20.0);
    let t = snap(&an);
    assert!(
        !t.beacons[0].heard && t.beacons[0].conf <= 1,
        "one dash: {:?}",
        t.beacons[0]
    );
    feed_for(&mut an, &mut g, 25.0);
    let t = snap(&an);
    assert!(heard_by_keying(&t.beacons[0]), "repeat: {:?}", t.beacons[0]);
    assert!(!t.beacons[1].heard, "single 2.9 s burst confirmed");
}

#[test]
fn fading_letter_keeps_its_peak() {
    let mut an = Analyzer::new();
    an.set_beacons(vec![letter(20000.0, 'M')]);
    an.configure(RATE_T, FC, 0.0, false);
    let mut g = Gen::new(RATE_T, FC, 0.0, VAR, 6);
    g.add(GenSrc {
        kind: SrcKind::Letter,
        letter: 'M',
        freq_hz: FC + 20000.0,
        snr100_db: 18.0,
        unit: 0.1,
        fade_depth_db: 18.0,
        fade_period_sec: 20.0,
        ..GenSrc::default()
    });
    let mut best = -99f32;
    let mut heard = 0;
    for _ in 0..80 {
        feed_for(&mut an, &mut g, 1.0);
        let t = snap(&an);
        if t.beacons[0].heard {
            heard += 1;
            best = best.max(t.beacons[0].best24h);
        }
    }
    assert!(heard > 40, "QSB: heard in {heard} of 80 seconds");
    assert!((best - 18.0).abs() < 2.0, "QSB peak {best} dB, sent 18");
    assert!(!snap(&an).beacons[0].spark.is_empty());
}

#[test]
fn ncdxf_slots_power_steps_and_clock_offset() {
    for variant in 0..3 {
        // 0: dashes back to back from 4.4 s; 1: 0.2 s gaps from 4.6 s; 2: the computer clock 4 s ahead, corrected
        let t0 = 180.0 * 5_000_000.0;
        let mut an = Analyzer::new();
        an.set_beacons(vec![
            ncdxf(20000.0, 5, 0),
            ncdxf(20000.0, 6, 0),
            ncdxf(40000.0, 7, 1),
            ncdxf(40000.0, 8, 1),
            ncdxf(-30000.0, 2, 2),
        ]);
        let ahead = if variant == 2 { 4.0 } else { 0.0 };
        an.configure(RATE_T, FC, t0 + ahead, true);
        if variant == 2 {
            an.set_clock_offset(4.0);
        }
        let mut g = Gen::new(RATE_T, FC, t0, VAR, 7);
        let (t4, gap) = if variant == 1 { (4.6, 0.2) } else { (4.4, 0.0) };
        let s = |idx: i32, band: i32, f: f64, snr: f64| GenSrc {
            kind: SrcKind::Ncdxf,
            ncdxf_idx: idx,
            band,
            freq_hz: FC + f,
            snr100_db: snr,
            t4,
            dash_gap: gap,
            ..GenSrc::default()
        };
        g.add(s(5, 0, 20000.0, 24.0)); // 24, 14, 4, -6 dB: 3 steps
        g.add(s(7, 1, 40000.0, 12.0)); // 12, 2, -8, -18 dB: 2 steps
        g.add(s(2, 2, -30000.0, 2.0)); // weak, 100 W at +2 dB: 1 step
        feed_for(&mut an, &mut g, 100.0);
        let t = snap(&an);
        let (a, b, c, d, e) = (
            &t.beacons[0],
            &t.beacons[1],
            &t.beacons[2],
            &t.beacons[3],
            &t.beacons[4],
        );
        assert!(
            a.heard && a.conf == 2 && a.steps == 3,
            "v{variant} beacon 5: {a:?}"
        );
        assert!(
            (a.snr - 24.0).abs() < 1.5,
            "v{variant} beacon 5 SNR {}, sent 24",
            a.snr
        );
        assert!(
            (a.step_snr[1] - 14.0).abs() < 1.5 && (a.step_snr[2] - 4.0).abs() < 2.0,
            "v{variant} steps {:?} (14, 4 sent)",
            a.step_snr
        );
        assert!(!b.heard, "v{variant} beacon 6 (the next slot) heard");
        assert!(
            c.heard && c.steps == 2 && (c.snr - 12.0).abs() < 1.5,
            "v{variant} beacon 7: {c:?}"
        );
        assert!(!d.heard, "v{variant} beacon 8 heard");
        assert!(e.heard && e.steps == 1, "v{variant} weak beacon 2: {e:?}");
        if variant == 0 {
            an.set_selected(Some(0));
            let u = an.fill();
            assert_eq!(u.history.len(), 1);
            assert!(u.history[0].heard);
        }
    }
    // the clock 14 s ahead and NOT corrected: the slot is attributed to the next beacon
    let t0 = 180.0 * 5_000_000.0;
    let mut an = Analyzer::new();
    an.set_beacons(vec![ncdxf(20000.0, 5, 0), ncdxf(20000.0, 6, 0)]);
    an.configure(RATE_T, FC, t0 + 14.0, true);
    let mut g = Gen::new(RATE_T, FC, t0, VAR, 8);
    g.add(GenSrc {
        kind: SrcKind::Ncdxf,
        ncdxf_idx: 5,
        band: 0,
        freq_hz: FC + 20000.0,
        snr100_db: 20.0,
        ..GenSrc::default()
    });
    feed_for(&mut an, &mut g, 70.0);
    assert!(
        !snap(&an).beacons[0].heard,
        "clock 14 s ahead, not corrected: beacon 5 heard"
    );
    // a steady carrier on an NCDXF frequency is no beacon
    let mut an = Analyzer::new();
    an.set_beacons(vec![ncdxf(20000.0, 5, 0)]);
    an.configure(RATE_T, FC, t0, true);
    let mut g = Gen::new(RATE_T, FC, t0, VAR, 9);
    g.add(GenSrc {
        freq_hz: FC + 20000.0,
        snr100_db: 25.0,
        ..GenSrc::default()
    });
    feed_for(&mut an, &mut g, 80.0);
    let t = snap(&an);
    assert!(
        !t.beacons[0].heard,
        "steady carrier taken for an NCDXF beacon ({})",
        t.beacons[0].note
    );
}

#[test]
fn list_edit_keeps_stats_and_clear_forgets() {
    let mut an = Analyzer::new();
    an.set_beacons(vec![letter(40000.0, 'D')]);
    an.configure(RATE_T, FC, 0.0, false);
    let mut g = Gen::new(RATE_T, FC, 0.0, VAR, 10);
    g.add(GenSrc {
        kind: SrcKind::Letter,
        letter: 'D',
        freq_hz: FC + 40000.0,
        snr100_db: 14.0,
        ..GenSrc::default()
    });
    feed_for(&mut an, &mut g, 20.0);
    assert!(snap(&an).beacons[0].heard);
    let mut l2 = an.beacons().to_vec();
    l2.insert(0, mk(Kind::Carrier, -50000.0, '\0', -1, -1));
    an.set_beacons(l2);
    let t = snap(&an);
    assert!(t.beacons[1].last_heard > 0.0 && t.beacons[0].last_heard == 0.0);
    an.clear();
    assert_eq!(snap(&an).beacons[1].last_heard, 0.0);
}

/// The mode's own test signal through the receiver, on the stream clock: D and K on 13.5277 MHz and the NCDXF beacons
/// of 14.100 MHz in their slots; the carrier at 13528.45 kHz is on no listed channel. Blocks of 1, 37 and 4096
/// samples give the same decodes.
#[test]
fn receiver_on_the_test_signal() {
    let rate = 1_000_000.0;
    let centre = 13.8e6;
    let t0 = 180.0 * 9_000_000.0 - 2.0;
    let run = |block: usize, secs: f64| {
        let mut rx = HfbReceiver::with_rate(rate);
        rx.set_origin(Some(t0), true);
        rx.set_tuning(centre, 0.0);
        let mut g = HfbGen::new(rate, centre, t0);
        let mut sums = Vec::new();
        let x_len = (secs * rate) as usize;
        let mut buf = vec![Complex32::default(); 65536];
        let mut left = x_len;
        let mut o = RxOutput::default();
        while left > 0 {
            let n = left.min(buf.len());
            g.generate(&mut buf[..n]);
            for c in buf[..n].chunks(block) {
                o.clear();
                rx.process(c, &mut o);
                sums.extend(o.decodes.iter().map(|d| d.summary.clone()));
            }
            left -= n;
        }
        (sums, rx)
    };
    let (a, rx) = run(4096, 40.0);
    assert!(
        a.iter().any(|s| s.starts_with("D Sevastopol 13527.7")),
        "{a:?}"
    );
    assert!(
        a.iter()
            .any(|s| s.starts_with("K Petropavlovsk-Kamchatsky 13528.3")),
        "{a:?}"
    );
    // the NCDXF beacons of the first four slots (0..3) on 14.100 MHz
    for call in ["4U1UN", "VE8AT", "W6WX"] {
        assert!(
            a.iter()
                .any(|s| s.starts_with(call) && s.contains("14100.0")),
            "{call}: {a:?}"
        );
    }
    assert!(!a.iter().any(|s| s.contains("13528.4")), "{a:?}");
    let st = rx.status();
    assert!(st.locked && st.text.contains("heard now"), "{}", st.text);
    let (b, _) = run(37, 12.0);
    let (c, _) = run(4096, 12.0);
    assert_eq!(b, c);
    let (d, _) = run(1, 3.0);
    let (e, _) = run(4096, 3.0);
    assert_eq!(d, e);
}

#[test]
fn receiver_survives_abuse() {
    let mut rx = HfbReceiver::with_rate(250_000.0);
    rx.set_tuning(13.8e6, 0.0);
    crate::common::abuse(&mut rx);
    assert!(rx.set_param("locator", "KO24").is_ok());
    assert!(rx.set_param("locator", "Q").is_err());
    assert!(rx.set_param("beacon_file", "/no/such/file").is_err());
    assert!(rx.set_param("listen_khz", "13780").is_ok());
    let mut out = RxOutput::default();
    let mut g = HfbGen::new(250_000.0, 13.8e6, 0.0);
    let mut buf = vec![Complex32::default(); 25_000];
    g.generate(&mut buf);
    rx.process(&buf, &mut out);
    assert!(
        out.audio
            .as_ref()
            .is_some_and(|a| !a.samples.is_empty() && a.samples.iter().all(|v| v.is_finite()))
    );
}
