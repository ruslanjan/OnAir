// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn tone_amp(x: &[f32], f: f64) -> f64 {
    2.0 * goertzel(x, f, 48_000.0) / x.len() as f64
}

#[test]
fn nicam_stereo_round_trip() {
    let fs = 10e6;
    let mut tx = NicamTx::new(fs, false, 0, 0.05);
    let mut rx = NicamRx::new(fs, 1.0e6, false);
    let mut rng = crate::util::Prng::new(3);
    let (mut l, mut r) = (Vec::new(), Vec::new());
    let mut buf = vec![Complex32::new(0.0, 0.0); 50_000];
    for _ in 0..60 {
        buf.iter_mut().for_each(|z| *z = Complex32::new(0.0, 0.0));
        tx.add(&mut buf, 1.0e6);
        rng.add_noise(&mut buf, 0.004);
        rx.process(&buf, 0, &mut l, &mut r);
    }
    assert!(rx.audio_valid(), "{:?}", rx.st);
    assert_eq!(rx.st.mode, 0);
    let n = l.len();
    assert!(n > 10_000);
    let (lt, rt) = (&l[n / 2..], &r[n / 2..]);
    let (l1, l15) = (tone_amp(lt, 1000.0), tone_amp(lt, 1500.0));
    let (r1, r15) = (tone_amp(rt, 1000.0), tone_amp(rt, 1500.0));
    assert!(l1 > 0.15 && l15 < 0.02, "{l1} {l15}");
    assert!(r15 > 0.15 && r1 < 0.02, "{r1} {r15}");
}

#[test]
fn a2_stereo_round_trip() {
    let fs = 10e6;
    let c1 = 0.5e6;
    let mut tx = A2Tx::new(fs, 1, 0.03);
    let mut main = FmChain::new(fs, c1);
    let mut a2 = A2Rx::new(fs, c1);
    let (mut l, mut r) = (Vec::new(), Vec::new());
    let mut buf = vec![Complex32::new(0.0, 0.0); 50_000];
    let mut n = 0u64;
    let mut ph = 0.0f64;
    for _ in 0..80 {
        for z in buf.iter_mut() {
            let t = n as f64 / fs;
            ph += 2.0 * PI * (c1 + 50e3 * tx.first_audio(t)) / fs;
            *z = Complex32::from_polar(0.05, ph as f32);
            n += 1;
        }
        ph %= 2.0 * PI;
        tx.add(&mut buf, c1);
        let mut a1 = Vec::new();
        main.process(&buf, &mut a1);
        a2.process(&buf, &a1, 0, &mut l, &mut r);
    }
    assert_eq!(a2.mode, 1);
    let k = l.len();
    let (lt, rt) = (&l[k / 2..], &r[k / 2..]);
    assert!(tone_amp(lt, 1000.0) > 3.0 * tone_amp(lt, 1500.0));
    assert!(tone_amp(rt, 1500.0) > 3.0 * tone_amp(rt, 1000.0));
}
