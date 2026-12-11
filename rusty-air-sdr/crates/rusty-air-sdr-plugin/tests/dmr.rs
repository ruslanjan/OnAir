// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The DMR example plugin (`rusty-air-sdr/plugins/example-dmr`): the DMR receiver of the program,
//! built for WebAssembly, must give the same decodes, tables and voice as the built-in
//! receiver on the same signal.

mod common;

use rusty_air_sdr_core::codec::{SpeechCodecs, SpeechDecoder};
use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};
use rusty_air_sdr_plugin::Plugin;
use std::sync::Arc;
use std::time::Instant;

/// A speech codec for the test: each AMBE+2 frame (12 bytes) gives 160 samples of its first byte.
struct Fake;
impl SpeechDecoder for Fake {
    fn sample_rate(&self) -> u32 {
        8000
    }
    fn decode(&mut self, coded: &[u8]) -> Vec<i16> {
        vec![i16::from(coded[0]) * 64; 160]
    }
}
impl SpeechCodecs for Fake {
    fn decoder(&self, id: &str) -> Option<Box<dyn SpeechDecoder>> {
        (id == "ambe2").then(|| Box::new(Fake) as Box<dyn SpeechDecoder>)
    }
    fn available(&self, id: &str) -> bool {
        id == "ambe2"
    }
}

/// What a receiver gave for the whole signal.
#[derive(Default)]
struct Got {
    decodes: Vec<(String, Vec<(String, String)>)>,
    tables: std::collections::BTreeMap<String, rusty_air_sdr_core::TableOut>,
    audio: Vec<f32>,
    audio_rate: u32,
    seconds: f64,
}

fn run(rx: &mut dyn Receiver, iq: &[Complex32]) -> Got {
    let mut got = Got::default();
    let t = Instant::now();
    let mut take = |out: RxOutput| {
        got.decodes
            .extend(out.decodes.into_iter().map(|d| (d.summary, d.fields)));
        for t in out.tables {
            got.tables.insert(t.key.clone(), t);
        }
        if let Some(a) = out.audio {
            assert_eq!(a.channels, 1);
            got.audio_rate = a.rate;
            got.audio.extend(a.samples);
        }
    };
    for block in iq.chunks(4096) {
        let mut out = RxOutput::default();
        rx.process(block, &mut out);
        take(out);
    }
    take(rx.flush());
    got.seconds = t.elapsed().as_secs_f64();
    got
}

fn signal(seconds: f64) -> Vec<Complex32> {
    let mut generator = rusty_air_sdr_mode_dmr::dmr::generator();
    let mut iq = vec![Complex32::default(); (seconds * 48_000.0) as usize];
    generator.generate(&mut iq);
    iq
}

fn dmr_plugin_gives_the_same_result_as_the_built_in_receiver() {
    let Some(dir) = common::dmr_plugin() else {
        return;
    };
    let plugin = Plugin::load(dir).expect("the DMR plugin loads");
    assert_eq!(plugin.manifest.modes[0].id, "dmr_plugin");
    assert_eq!(plugin.manifest.signatures[0].mode, "dmr_plugin");
    // the voice codec of the program for this thread: the two receivers use it
    let _codecs = rusty_air_sdr_core::codec::install_local(Arc::new(Fake));
    let iq = signal(12.0);

    let mut built_in = rusty_air_sdr_mode_dmr::dmr::receiver();
    let want = run(built_in.as_mut(), &iq);
    let mut rx = plugin.receiver(0).unwrap();
    let got = run(&mut rx, &iq);
    assert_eq!(rx.error(), "", "the plugin must not stop");

    assert!(
        want.decodes.len() >= 10,
        "the test signal has decodes: {}",
        want.decodes.len()
    );
    assert_eq!(got.decodes.len(), want.decodes.len());
    for (g, w) in got.decodes.iter().zip(&want.decodes) {
        assert_eq!(g, w);
    }
    assert!(!want.tables.is_empty());
    assert_eq!(got.tables, want.tables);
    // voice: the plugin got the codec of the program through the host functions
    assert!(
        want.audio.len() > 8000,
        "the test signal has voice: {} samples",
        want.audio.len()
    );
    assert_eq!(got.audio_rate, want.audio_rate);
    assert_eq!(got.audio, want.audio);
    let (a, b) = (rx.status(), built_in.status());
    assert_eq!((a.text, a.locked, a.decodes), (b.text, b.locked, b.decodes));

    println!(
        "DMR ({}), 12 s of 48 kHz IQ: built-in {:.3} s, plugin {:.3} s ({:.1} times slower, {:.1} x real time)",
        rusty_air_sdr_plugin::Runtime::selected().name(),
        want.seconds,
        got.seconds,
        got.seconds / want.seconds,
        12.0 / got.seconds
    );
}

fn dmr_plugin_without_a_codec_decodes_the_data() {
    let Some(dir) = common::dmr_plugin() else {
        return;
    };
    let plugin = Plugin::load(dir).unwrap();
    let mut rx = plugin.receiver(0).unwrap();
    let got = run(&mut rx, &signal(6.0));
    assert_eq!(rx.error(), "");
    assert!(
        got.decodes.len() >= 5 && got.audio.is_empty(),
        "{} decodes",
        got.decodes.len()
    );
    // a reset makes the receiver new; it decodes again
    rx.reset();
    assert!(run(&mut rx, &signal(6.0)).decodes.len() >= 5);
}

on_each_runtime!(
    dmr_plugin_gives_the_same_result_as_the_built_in_receiver
    dmr_plugin_without_a_codec_decodes_the_data
);
