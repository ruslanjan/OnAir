// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the bank, the tap, the queue and the worker on synthetic spans.

use crate::*;
use rusty_air_sdr_core::{Complex32, Decode, ModeId, ModeInfo, Receiver, RxOutput, RxStatus};
use rusty_air_sdr_dsp::{Mixer, Resampler};
use rusty_air_sdr_engine::{Tap, TapCtx, TapEvent, Tuning};
use std::time::Duration;

mod auto_wide;
mod beside;
mod worker;

const CENTER: f64 = 100.0e6;

/// A span at `rate` with the test signal of each (mode, offset) on it, and
/// white noise (amplitude `noise` per component).
fn span(signals: &[(ModeId, f64)], rate: f64, secs: f64, noise: f32) -> Vec<Complex32> {
    let n = (rate * secs) as usize;
    let mut sum = vec![Complex32::default(); n];
    for &(mode, off) in signals {
        let info = rusty_air_sdr_modes::registry::info(mode).unwrap();
        let mut g = rusty_air_sdr_modes::registry::generator(mode).unwrap();
        let mut base = vec![Complex32::default(); (info.sample_rate * secs) as usize + 4096];
        g.generate(&mut base);
        let mut up = Vec::new();
        Resampler::new(info.sample_rate, rate).process(&base, &mut up);
        let mut mixed = Vec::new();
        Mixer::new(rate, off).process(&up, &mut mixed);
        for (s, x) in sum.iter_mut().zip(&mixed) {
            *s += *x;
        }
    }
    let mut seed = 0x1234_5678_9abc_def0u64;
    let mut rnd = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 40) as f32 / (1u64 << 24) as f32 - 0.5
    };
    for s in &mut sum {
        *s += Complex32::new(rnd(), rnd()) * (noise * 3.46);
    }
    sum
}

fn decodes_of(rx: &crossbeam_channel::Receiver<Decode>) -> Vec<Decode> {
    rx.try_iter().collect()
}

fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
    d.fields
        .iter()
        .find(|(a, _)| a == k)
        .map(|(_, v)| v.as_str())
}

const THREE: [(ModeId, f64); 3] = [
    (ModeId("pocsag"), -300e3),
    (ModeId("aprs"), 100e3),
    (ModeId("ais"), 400e3),
];

fn bank_with_three() -> (Bank, crossbeam_channel::Receiver<Decode>) {
    let mut b = Bank::new();
    let (tx, rx) = crossbeam_channel::bounded(10_000);
    b.set_output(Some(Box::new(tx)));
    for (i, (m, off)) in THREE.iter().enumerate() {
        b.add(
            ChannelId(i as u32 + 1),
            ChannelSpec::new(*m, CENTER + off).named(m.0),
        )
        .unwrap();
    }
    (b, rx)
}

fn per_mode(ds: &[Decode]) -> [usize; 3] {
    let mut n = [0; 3];
    for d in ds {
        for (i, (m, off)) in THREE.iter().enumerate() {
            if d.mode == *m {
                assert_eq!(field(d, FIELD_CHANNEL), Some(m.0));
                assert_eq!(
                    field(d, FIELD_FREQ),
                    Some(format!("{:.0}", CENTER + off).as_str())
                );
                n[i] += 1;
            }
        }
    }
    n
}

struct Bomb {
    after: usize,
    seen: usize,
}

impl Receiver for Bomb {
    fn mode(&self) -> ModeId {
        ModeId("bomb")
    }
    fn process(&mut self, iq: &[Complex32], _out: &mut RxOutput) {
        self.seen += iq.len();
        if self.seen > self.after {
            panic!("bomb");
        }
    }
    fn status(&self) -> RxStatus {
        RxStatus::default()
    }
    fn reset(&mut self) {}
}

static BOMB_INFO: ModeInfo = ModeInfo {
    id: ModeId("bomb"),
    name: "Bomb",
    group: "Custom Modes",
    blurb: "panics",
    default_frequency: 0.0,
    sample_rate: 48_000.0,
    source_rate: 48_000.0,
    bandwidth: 10_000.0,
    band_center: 0.0,
    audio: false,
    keys: "",
};

fn tuning(rate: f64) -> Tuning {
    Tuning {
        mode: ModeId("fm"),
        center: CENTER,
        offset: 0.0,
        source_rate: rate,
        channel_rate: 48e3,
        dc_shift: 0.0,
    }
}

/// The automatic search on a bank: the carriers of a span get channels.
fn auto_run(auto: &mut crate::auto::Auto, b: &mut Bank, x: &[Complex32], rate: f64) {
    auto.wait_for_identification(true);
    for blk in x.chunks(16_384) {
        auto.process(blk, CENTER, rate, b);
        b.process(blk, CENTER, rate);
    }
}

/// Locked with a fixed SNR.
struct Steady(f32);

impl Receiver for Steady {
    fn mode(&self) -> ModeId {
        ModeId("bomb")
    }
    fn process(&mut self, _iq: &[Complex32], _out: &mut RxOutput) {}
    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.0 > 0.0,
            snr_db: Some(self.0),
            text: format!("snr {}", self.0),
            ..RxStatus::default()
        }
    }
    fn reset(&mut self) {}
}

/// Keeps the reports of the bank.
struct Reports(std::sync::Arc<std::sync::Mutex<Vec<Option<rusty_air_sdr_engine::SpanStatus>>>>);

impl DecodeOut for Reports {
    fn send(&self, _d: Decode) -> bool {
        true
    }
    fn report(&self, s: Option<rusty_air_sdr_engine::SpanStatus>) {
        self.0.lock().unwrap().push(s);
    }
}

/// The bank reports its best locked channel after each block (the main
/// window shows it while the tuned receiver finds nothing: F8, F15, F22).
#[test]
fn bank_reports_its_best_locked_channel() {
    let mut b = Bank::new();
    let got = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    b.set_output(Some(Box::new(Reports(got.clone()))));
    for (i, (snr, off)) in [(12.0, -200e3), (25.0, 100e3), (-1.0, 300e3)]
        .iter()
        .enumerate()
    {
        b.add_receiver(
            ChannelId(i as u32 + 1),
            ChannelSpec::new(ModeId("bomb"), CENTER + off),
            &BOMB_INFO,
            Box::new(Steady(*snr)),
        )
        .unwrap();
    }
    let x = vec![Complex32::new(0.01, 0.0); 48_000];
    for blk in x.chunks(8192) {
        b.process(blk, CENTER, 1.0e6);
    }
    let last = got.lock().unwrap().last().cloned().flatten();
    let s = last.expect("a report");
    assert_eq!(s.freq_hz, CENTER + 100e3);
    assert_eq!(s.status.snr_db, Some(25.0));
    assert_eq!(s.locked, 2);
    b.clear();
    b.process(&x[..8192], CENTER, 1.0e6);
    assert!(got.lock().unwrap().last().is_some_and(Option::is_none));
}

/// The bank reports at most each 100 ms, not after each block, but at once
/// when the locked state changes.
#[test]
fn bank_reports_at_most_each_100_ms() {
    let mut b = Bank::new();
    let got = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    b.set_output(Some(Box::new(Reports(got.clone()))));
    b.add_receiver(
        ChannelId(1),
        ChannelSpec::new(ModeId("bomb"), CENTER),
        &BOMB_INFO,
        Box::new(Steady(20.0)),
    )
    .unwrap();
    let x = vec![Complex32::new(0.01, 0.0); 1024];
    let t0 = std::time::Instant::now();
    for _ in 0..200 {
        b.process(&x, CENTER, 1.0e6);
    }
    let blocks_ms = t0.elapsed().as_millis() as usize;
    let n = got.lock().unwrap().len();
    assert!(
        n >= 1 && n <= 1 + blocks_ms / 100,
        "{n} reports in {blocks_ms} ms"
    );
    b.clear();
    b.process(&x, CENTER, 1.0e6);
    assert!(got.lock().unwrap().last().is_some_and(Option::is_none));
    std::thread::sleep(std::time::Duration::from_millis(110));
    b.process(&x, CENTER, 1.0e6);
    assert_eq!(got.lock().unwrap().len(), n + 2);
}
