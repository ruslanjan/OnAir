// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the bank, the tap, the queue and the worker on synthetic spans.

use crate::*;
use onair_core::{Complex32, Decode, ModeId, ModeInfo, Receiver, RxOutput, RxStatus};
use onair_dsp::{Mixer, Resampler};
use onair_engine::{Tap, TapCtx, TapEvent, Tuning};
use std::time::Duration;

mod auto_wide;
mod worker;

const CENTER: f64 = 100.0e6;

/// A span at `rate` with the test signal of each (mode, offset) on it, and
/// white noise (amplitude `noise` per component).
fn span(signals: &[(ModeId, f64)], rate: f64, secs: f64, noise: f32) -> Vec<Complex32> {
    let n = (rate * secs) as usize;
    let mut sum = vec![Complex32::default(); n];
    for &(mode, off) in signals {
        let info = onair_modes::registry::info(mode).unwrap();
        let mut g = onair_modes::registry::generator(mode).unwrap();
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
    }
}

/// The automatic search on a bank: the carriers of a span get channels.
fn auto_run(auto: &mut crate::auto::Auto, b: &mut Bank, x: &[Complex32], rate: f64) {
    for blk in x.chunks(16_384) {
        auto.process(blk, CENTER, rate, b);
        b.process(blk, CENTER, rate);
    }
}
