// SPDX-License-Identifier: GPL-3.0-or-later
//! The general receiver parts: CW / CW-L in the SSB modes, mono FM broadcast.

use super::*;

/// A keyed carrier `offset_hz` from the dial frequency, in noise.
fn carrier(offset_hz: f64, secs: f64, snr_db: f64, seed: u64) -> Vec<Complex32> {
    let n = (secs * 48_000.0) as usize;
    let mut x = vec![Complex32::new(0.3, 0.0); n];
    shift(&mut x, offset_hz, 48_000.0);
    noisy(x, snr_db, seed)
}

fn tail(a: &[f32]) -> &[f32] {
    &a[a.len() - 24_000..]
}

#[test]
fn cw_gives_the_pitch_and_cw_l_mirrors() {
    // USB + CW: a carrier on the dial gives the pitch; 100 Hz higher gives pitch + 100
    let mut rx = SsbReceiver::new(USB);
    rx.set_param("detector", "CW").unwrap();
    let r = run(&mut rx, &carrier(0.0, 2.0, 10.0, 1), 4096);
    assert!(r.status.locked, "{}", r.status.text);
    let (on, off) = (
        tone_amplitude(tail(&r.audio), 48_000.0, 700.0),
        tone_amplitude(tail(&r.audio), 48_000.0, 1_100.0),
    );
    assert!(on > 0.2 && on > 20.0 * off, "700 Hz {on}, 1100 Hz {off}");
    rx.reset();
    let r = run(&mut rx, &carrier(100.0, 2.0, 10.0, 2), 4096);
    assert!(tone_amplitude(tail(&r.audio), 48_000.0, 800.0) > 0.2);

    // LSB + CW (CW-L): the note falls as the signal rises
    let mut rx = SsbReceiver::new(LSB);
    rx.set_param("detector", "CW").unwrap();
    rx.set_param("cw_pitch_hz", "600").unwrap();
    let r = run(&mut rx, &carrier(100.0, 2.0, 10.0, 3), 4096);
    assert!(tone_amplitude(tail(&r.audio), 48_000.0, 500.0) > 0.2);
    assert_eq!(rx.mode(), LSB);
}

#[test]
fn cw_filter_rejects_a_near_signal() {
    // a carrier 600 Hz away: heard with the voice detector, not with the 100 Hz CW filter
    let x = carrier(600.0, 2.0, 20.0, 4);
    let mut rx = SsbReceiver::new(USB);
    let voice = run(&mut rx, &x, 4096);
    assert!(voice.status.locked);
    rx.set_param("detector", "CW").unwrap();
    rx.set_param("cw_width_hz", "100").unwrap();
    let cw = run(&mut rx, &x, 4096);
    assert!(!cw.status.locked, "snr {:?}", cw.status.snr_db);
    assert!(cw.audio.iter().all(|v| v.is_finite()));
}

#[test]
fn cw_settings_round_trip_and_survive_a_reset() {
    let mut rx = SsbReceiver::new(USB);
    for p in rx.params() {
        rx.set_param(&p.key, &p.value).unwrap();
        if let rusty_air_sdr_core::ParamKind::Choice(options) = &p.kind {
            for o in options {
                rx.set_param(&p.key, o).unwrap();
            }
        }
    }
    rx.set_param("detector", "CW").unwrap();
    rx.set_param("cw_width_hz", "250").unwrap();
    rx.reset();
    let v = |k: &str| {
        let p = rx.params();
        p.into_iter().find(|p| p.key == k).unwrap().value
    };
    assert_eq!(
        (v("detector"), v("cw_width_hz")),
        ("CW".into(), "250".into())
    );
    for (k, val) in [
        ("detector", "FM"),
        ("cw_width_hz", "300"),
        ("cw_pitch_hz", "50"),
    ] {
        assert!(rx.set_param(k, val).is_err(), "{k}={val}");
    }
}

#[test]
fn fm_mono_setting_gives_the_same_audio_on_both_channels() {
    let cfg = FmGenConfig {
        left: vec![(1_000.0, 0.8)],
        right: vec![],
        swell: 0.0,
        ..FmGenConfig::default()
    };
    let x = noisy(generate(&mut FmGenerator::new(cfg), 1.5), 30.0, 2);
    let mut rx = WfmReceiver::new();
    rx.set_param("mono", "true").unwrap();
    rx.reset(); // a retune keeps the setting
    let r = run(&mut rx, &x, 4096);
    assert_eq!(r.channels, 2);
    assert!(r.status.text.starts_with("mono"), "{}", r.status.text);
    let t = &r.audio[r.audio.len() - 2 * 24_000..];
    assert!(t.chunks(2).all(|c| c[0] == c[1]));
    // (L + R) / 2 of a left-only tone of 0.8
    let l: Vec<f32> = t.iter().step_by(2).copied().collect();
    let a = tone_amplitude(&l, 48_000.0, 1_000.0);
    assert!((a - 0.4).abs() < 0.06, "{a}");
    assert!(rx.set_param("mono", "yes").is_err());
}
