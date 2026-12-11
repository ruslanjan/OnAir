// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Tests of the collision search: two bursts on top of each other in one slot (coast), and with satellite Doppler shifts.

use super::collide::{burst_wave, burst_wave_at, cancel_burst};
use super::rx::AisReceiver;
use super::tx::{burst_line_bits, encode_position, fleet};
use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};
use std::collections::BTreeSet;

struct Rng(u64);
impl Rng {
    fn uniform(&mut self) -> f64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        ((self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    fn gauss(&mut self) -> f32 {
        let (u, v) = (self.uniform(), self.uniform());
        ((-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()) as f32
    }
}

/// One burst on the 96 kHz stream: (ship, amplitude, carrier offset Hz, start s). Channel A is at -25 kHz.
type Burst = (usize, f32, f64, f64);

/// The stream of `pairs` slots, each with its bursts, 0.25 s apart, noise of power `noise` per sample.
fn stream(slots: &[Vec<Burst>], noise: f32) -> (Vec<Complex32>, BTreeSet<u32>) {
    const RATE: f64 = 96_000.0;
    let ships = fleet();
    let n = ((0.4 + 0.25 * slots.len() as f64) * RATE) as usize;
    let mut x = vec![Complex32::default(); n];
    let mut sent = BTreeSet::new();
    for (k, slot) in slots.iter().enumerate() {
        for (j, &(ship, amp, cfo, dt)) in slot.iter().enumerate() {
            let s = &ships[ship];
            sent.insert(s.mmsi);
            let line = burst_line_bits(&encode_position(1, s, k as f64, 0x1000 + j as u32));
            let start = (0.3 + 0.25 * k as f64 + dt) * RATE;
            let ph = Complex32::new(
                (1.3 * j as f32 + 0.4 * k as f32).cos(),
                (1.3 * j as f32 + 0.4 * k as f32).sin(),
            ) * amp;
            for (v, b) in x
                .iter_mut()
                .zip(burst_wave_at(RATE, &line, start, -25_000.0 + cfo, n))
            {
                *v += b * ph;
            }
        }
    }
    let mut r = Rng(77);
    let s = (noise / 2.0).sqrt();
    for v in &mut x {
        *v += Complex32::new(r.gauss() * s, r.gauss() * s);
    }
    (x, sent)
}

fn heard(x: &[Complex32], set: impl Fn(&mut AisReceiver)) -> (BTreeSet<u32>, usize) {
    let mut rx = AisReceiver::new();
    set(&mut rx);
    let mut out = RxOutput::default();
    let mut got = BTreeSet::new();
    let mut all = 0;
    for c in x.chunks(4096) {
        out.clear();
        rx.process(c, &mut out);
        for d in &out.decodes {
            all += 1;
            let m = d
                .fields
                .iter()
                .find(|(k, _)| k == "mmsi")
                .map(|(_, v)| v.parse::<u32>().unwrap())
                .unwrap();
            got.insert(m);
        }
    }
    (got, all)
}

/// Two ships in each slot, the second 6 dB weaker, starting 4 - 10 ms into the first.
fn coast_slots() -> Vec<Vec<Burst>> {
    vec![
        vec![(0, 0.5, 0.0, 0.0), (1, 0.25, 400.0, 0.004)],
        vec![(2, 0.5, -300.0, 0.0), (3, 0.25, 300.0, 0.010)],
        vec![(3, 0.5, 200.0, 0.0), (0, 0.25, -500.0, 0.007)],
    ]
}

#[test]
fn coast_collisions_are_separated() {
    let (x, sent) = stream(&coast_slots(), 1e-4);
    let (plain, _) = heard(&x, |r| r.collision_cancel = false);
    let (sep, n) = heard(&x, |_| {});
    assert_eq!(sep, sent, "with cancellation");
    assert!(plain.len() < sent.len(), "without cancellation: {plain:?}");
    assert!(n <= 6, "{n} decodes of 6 bursts");
}

#[test]
fn satellite_doppler_and_collisions() {
    // each ship with its own Doppler shift (up to +-4 kHz), the bursts overlapping
    let slots = vec![
        vec![(0, 0.5, 3200.0, 0.0), (1, 0.3, -1800.0, 0.006)],
        vec![(2, 0.5, -3600.0, 0.0), (3, 0.3, 1200.0, 0.009)],
        vec![(3, 0.5, 2500.0, 0.0)],
    ];
    let (x, sent) = stream(&slots, 1e-4);
    let (coast, _) = heard(&x, |_| {});
    let (sat, _) = heard(&x, |r| {
        r.set_param("satellite", "true").unwrap();
    });
    assert_eq!(sat, sent, "satellite mode");
    assert!(coast.len() < sat.len(), "coast mode: {coast:?}");
    let mut r = AisReceiver::new();
    assert!(r.set_param("satellite", "maybe").is_err());
    assert!(r.params().iter().any(|p| p.key == "satellite"));
}

#[test]
fn noise_gives_nothing_in_either_mode() {
    let (x, _) = stream(&[vec![], vec![], vec![]], 1e-3);
    assert_eq!(heard(&x, |_| {}).1, 0);
    assert_eq!(
        heard(&x, |r| r.set_param("satellite", "true").unwrap()).1,
        0
    );
}

#[test]
fn cancel_removes_the_burst() {
    let ships = fleet();
    let p = encode_position(1, &ships[0], 0.0, 0x55);
    let line = burst_line_bits(&p);
    let n = 2000;
    let mut x: Vec<Complex32> = burst_wave(&line, 300.4, 350.0, n)
        .iter()
        .map(|v| v * Complex32::new(0.3, -0.2))
        .collect();
    let e0: f32 = x.iter().map(|v| v.norm_sqr()).sum();
    // the first frequency is near the true one, as the decoder gives it (the parts of the fit turn less than half a cycle)
    let fit = cancel_burst(&mut x, &p, 300.0, 0, n, &[]).expect("a fit");
    let e1: f32 = x.iter().map(|v| v.norm_sqr()).sum();
    assert!(e1 < 0.01 * e0, "left {e1} of {e0}");
    assert!(
        (fit.start - 300.4).abs() < 0.2 && (fit.cfo_hz - 350.0).abs() < 20.0,
        "{fit:?}"
    );
}
