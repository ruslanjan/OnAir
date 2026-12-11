// SPDX-License-Identifier: GPL-3.0-or-later
//! The fine tuning (AFC) of the FM broadcast receiver.

use super::*;
use rusty_air_sdr_core::{Complex32, Generator, Receiver, RetuneRequest, RxOutput};

/// The test signal moved by `shift` Hz, at 240 kHz.
fn shifted(shift: f64, secs: f64) -> Vec<Complex32> {
    let mut g = FmGenerator::new(FmGenConfig::default());
    let mut v = vec![Complex32::default(); (secs * FM_RATE) as usize];
    for c in v.chunks_mut(4096) {
        g.generate(c);
    }
    for (i, s) in v.iter_mut().enumerate() {
        let p = std::f64::consts::TAU * shift * i as f64 / FM_RATE;
        *s *= Complex32::new(p.cos() as f32, p.sin() as f32);
    }
    v
}

/// The retune requests of the receiver over `x`.
fn asks(rx: &mut WfmReceiver, x: &[Complex32]) -> Vec<RetuneRequest> {
    let mut v = Vec::new();
    for c in x.chunks(4096) {
        let mut out = RxOutput::default();
        rx.process(c, &mut out);
        v.extend(out.retune);
    }
    v
}

#[test]
fn fm_afc_moves_onto_a_carrier_off_the_channel() {
    let mut rx = WfmReceiver::new();
    rx.set_tuning(100e6, 1000.0);
    let a = asks(&mut rx, &shifted(15_000.0, 1.5));
    let Some(RetuneRequest::Offset(o)) = a.first().copied() else {
        panic!("no retune: {a:?}");
    };
    // the mean of the discriminator is still settling at the first move
    assert!(o > 9_000.0 && o < 18_000.0, "moved to {o}");
    assert_eq!(a.len(), 1, "one move per hold time: {a:?}");
}

#[test]
fn fm_afc_keeps_a_carrier_in_tune_and_can_be_off() {
    let mut rx = WfmReceiver::new();
    assert!(asks(&mut rx, &shifted(1_000.0, 1.5)).is_empty());
    let mut rx = WfmReceiver::new();
    rx.set_param("afc", "false").unwrap();
    assert!(rx.set_param("afc", "maybe").is_err());
    assert!(asks(&mut rx, &shifted(20_000.0, 1.5)).is_empty());
    rx.reset();
    assert_eq!(
        rx.params()
            .iter()
            .find(|p| p.key == "afc")
            .map(|p| p.value.as_str()),
        Some("false")
    );
    assert_eq!(rx.station_width(), Some(200_000.0));
}

#[test]
fn fm_afc_does_not_follow_noise() {
    let mut s = 7u64;
    let x: Vec<Complex32> = (0..360_000)
        .map(|_| {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            // Gaussian noise (Box-Muller): a Rayleigh envelope
            let u = ((s & 0xffff_ffff) as f32 + 0.5) / 4_294_967_296.0;
            let v = (s >> 32) as f32 / 4_294_967_296.0;
            Complex32::from_polar(0.1 * (-2.0 * u.ln()).sqrt(), std::f32::consts::TAU * v)
        })
        .collect();
    let mut rx = WfmReceiver::new();
    assert!(asks(&mut rx, &x).is_empty());
    assert!(!rx.carrier());
}
