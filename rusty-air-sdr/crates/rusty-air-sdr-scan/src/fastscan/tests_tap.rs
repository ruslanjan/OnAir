// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The scan tap against a made-up band: a fake engine loop that retunes a
//! simulated radio with tones at known frequencies.

use super::*;
use rusty_air_sdr_core::{Complex32, ModeId};
use rusty_air_sdr_engine::{Command, TapEvent, Tuning};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};

const RATE: f64 = 2.4e6;
const BLOCK: usize = 16384;

struct World {
    tones: Vec<(f64, f32)>,
    centre: f64,
    offset: f64,
    /// The radio follows `SetCenter`.
    retunes: bool,
    /// Samples after a retune that are still of the old centre.
    lag: usize,
    old: f64,
    lag_left: usize,
    n: u64,
    seed: u64,
    told: Option<Tuning>,
    centres: Vec<f64>,
}

impl World {
    fn new(tones: &[(f64, f32)], centre: f64, retunes: bool) -> World {
        World {
            tones: tones.to_vec(),
            centre,
            offset: 0.0,
            retunes,
            lag: 20_000,
            old: centre,
            lag_left: 0,
            n: 0,
            seed: 7,
            told: None,
            centres: Vec::new(),
        }
    }
    fn tuning(&self) -> Tuning {
        Tuning {
            mode: ModeId("fm"),
            center: self.centre,
            offset: self.offset,
            source_rate: RATE,
            channel_rate: 48e3,
            dc_shift: 0.0,
        }
    }
    fn noise(&mut self) -> f32 {
        let mut s = 0.0;
        for _ in 0..4 {
            self.seed = self
                .seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1);
            s += (self.seed >> 40) as f32 / (1u64 << 24) as f32 - 0.5;
        }
        s * 0.002
    }
    fn block(&mut self) -> Vec<Complex32> {
        let mut v = Vec::with_capacity(BLOCK);
        for _ in 0..BLOCK {
            let c = if self.lag_left > 0 {
                self.lag_left -= 1;
                self.old
            } else {
                self.centre
            };
            let t = self.n as f64 / RATE;
            self.n += 1;
            let mut x = Complex32::new(self.noise(), self.noise());
            for &(f, a) in &self.tones {
                let d = f - c;
                if d.abs() < RATE / 2.0 {
                    let ph = (std::f64::consts::TAU * d * t) % std::f64::consts::TAU;
                    x += Complex32::from_polar(a, ph as f32);
                }
            }
            v.push(x);
        }
        v
    }
    fn apply(&mut self, out: Vec<Command>) {
        for c in out {
            match c {
                Command::SetCenter(f) => {
                    self.centres.push(f);
                    if self.retunes && f != self.centre {
                        self.old = self.centre;
                        self.centre = f;
                        self.lag_left = self.lag;
                    }
                }
                Command::SetOffset(o) => self.offset = o,
                _ => {}
            }
        }
    }
}

fn clock() -> (crate::scanner::Clock, Arc<AtomicU64>) {
    let t = Arc::new(AtomicU64::new(1_700_000_000_000_000));
    let t2 = t.clone();
    (Arc::new(move || t2.load(Ordering::Relaxed) as f64 / 1e6), t)
}

/// Run the fake engine until the scan stops or `max_blocks` pass.
fn run(tap: &mut FastScanTap, h: &FastScanHandle, w: &mut World, t: &AtomicU64, max_blocks: usize) {
    let us = (BLOCK as f64 / RATE * 1e6) as u64;
    for i in 0..max_blocks {
        let tu = w.tuning();
        if w.told != Some(tu) {
            w.told = Some(tu);
            let mut out = Vec::new();
            tap.step(&TapEvent::Tuned(&tu), &mut out);
            w.apply(out);
        }
        let b = w.block();
        let tu = w.tuning();
        let mut out = Vec::new();
        tap.step(
            &TapEvent::Iq {
                samples: &b,
                tuning: &tu,
            },
            &mut out,
        );
        w.apply(out);
        t.fetch_add(us, Ordering::Relaxed);
        if i > 2 && !h.snapshot().running {
            return;
        }
    }
}

fn start(bands: &str, passes: u64) -> FastScanStart {
    let mut s = FastScanStart::bands(bands, radio_profile("rtlsdr"));
    s.profile.min_dur_s = 0.0;
    s.max_passes = passes;
    s
}

const TONES: [(f64, f32); 3] = [(100.5e6, 0.05), (102.3e6, 0.1), (104.9e6, 0.03)];

#[test]
fn sweep_finds_tones_and_restores_centre() {
    let (c, t) = clock();
    let (mut tap, h) = FastScanTap::with_clock(c);
    let mut w = World::new(&TONES, 98e6, true);
    assert!(h.start(start("100-106", 2)));
    run(&mut tap, &h, &mut w, &t, 2000);
    let s = h.snapshot();
    assert!(!s.running, "{:?}", s.phase);
    assert_eq!(s.pass, 2);
    let plan = s.plan.unwrap();
    assert!(plan.hops >= 3, "{plan:?}");
    // the trace covers the whole range
    let tr = s.traces.clone().unwrap();
    assert!(tr.start_hz <= 100e6 + 1.0);
    assert!(tr.freq_of(tr.bins() - 1) >= 106e6 - tr.bin_hz);
    assert!(tr.max.iter().all(|&v| v > NO_DB), "a bin was not measured");
    assert!(tr.min.iter().zip(&tr.max).all(|(a, b)| a <= b));
    assert!(tr.coverage.iter().all(|&c| c == 1.0));
    // each tone is a confirmed channel within one bin, and nothing else is
    let rel: Vec<_> = s.channels.iter().filter(|c| c.reliable()).collect();
    for (f, _) in TONES {
        assert!(
            rel.iter().any(|c| (c.hit.freq_hz - f).abs() <= plan.bin_hz),
            "{f} not found in {:?}",
            rel.iter().map(|c| c.hit.freq_hz).collect::<Vec<_>>()
        );
    }
    assert_eq!(rel.len(), TONES.len());
    let strong = rel
        .iter()
        .find(|c| (c.hit.freq_hz - 102.3e6).abs() < 1e4)
        .unwrap();
    assert!(strong.hit.snr_db > 20.0);
    assert_eq!(strong.sweeps, 2);
    assert!(!strong.type_text().is_empty());
    // stop went back to the centre from before
    assert_eq!(w.centres.last(), Some(&98e6));
    assert_eq!(w.centre, 98e6);
    assert_eq!(s.restored_center, Some(98e6));
    let ev = h.take_events(100);
    assert!(
        ev.iter()
            .any(|e| matches!(e, FastScanEvent::PassDone { pass: 1, .. }))
    );
    assert!(ev.contains(&FastScanEvent::Stopped));
}

#[test]
fn stop_in_the_middle_restores_centre() {
    let (c, t) = clock();
    let (mut tap, h) = FastScanTap::with_clock(c);
    let mut w = World::new(&TONES, 97.1e6, true);
    w.offset = 1234.0;
    h.start(start("100-106", 0));
    run(&mut tap, &h, &mut w, &t, 12);
    assert!(h.snapshot().running);
    assert_ne!(w.centre, 97.1e6);
    h.stop();
    run(&mut tap, &h, &mut w, &t, 3);
    let s = h.snapshot();
    assert!(!s.running);
    assert_eq!(w.centre, 97.1e6);
    assert_eq!(w.offset, 1234.0);
    assert_eq!(s.restored_center, Some(97.1e6));
}

#[test]
fn lock_prio_and_remove() {
    let (c, t) = clock();
    let (mut tap, h) = FastScanTap::with_clock(c);
    let mut w = World::new(&TONES, 98e6, true);
    h.start(start("100-106", 0));
    run(&mut tap, &h, &mut w, &t, 400);
    let s = h.snapshot();
    let id = |f: f64| {
        s.channels
            .iter()
            .find(|c| (c.hit.freq_hz - f).abs() < 2e4)
            .map(|c| c.hit.id)
            .unwrap()
    };
    h.send(FastScanCmd::Lock(id(102.3e6)));
    h.send(FastScanCmd::Prio(id(100.5e6)));
    run(&mut tap, &h, &mut w, &t, 200);
    let s = h.snapshot();
    assert_eq!(s.locked.len(), 1);
    assert!(
        !s.channels
            .iter()
            .any(|c| (c.hit.freq_hz - 102.3e6).abs() < 2e4)
    );
    assert!(s.channels.iter().any(|c| c.hit.priority));
    h.send(FastScanCmd::Unlock(s.locked[0]));
    h.stop();
    run(&mut tap, &h, &mut w, &t, 2);
    assert!(h.snapshot().locked.is_empty());
}

#[test]
fn source_that_does_not_retune() {
    let (c, t) = clock();
    let (mut tap, h) = FastScanTap::with_clock(c);
    let mut w = World::new(&TONES, 102.0e6, false);
    let mut s = start("100-106", 2);
    s.radio = radio_for_source(&rusty_air_sdr_core::SourceKind::TestSignal(ModeId("fm")));
    h.start(s);
    run(&mut tap, &h, &mut w, &t, 2000);
    let s = h.snapshot();
    assert!(!s.running);
    assert!(s.fixed_source);
    assert!(
        s.channels
            .iter()
            .any(|c| (c.hit.freq_hz - 102.3e6).abs() < 2e4)
    );
    assert!(
        !s.channels
            .iter()
            .any(|c| (c.hit.freq_hz - 104.9e6).abs() < 2e4)
    );
    let tr = s.traces.unwrap();
    let seen = tr.coverage.iter().filter(|&&c| c > 0.0).count();
    assert!(seen > 0 && seen < tr.bins());
    assert_eq!(w.centre, 102.0e6);
}
