// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The example plugin (`rusty-air-sdr/plugins/example-tone`), built for WebAssembly and run in
//! the host: its mode, its codec and its signature.

mod common;

use common::{bursts, example_plugin};
use rusty_air_sdr_core::codec::SpeechCodecs;
use rusty_air_sdr_core::{Receiver, RxOutput};
use rusty_air_sdr_plugin::{Plugin, PluginDir, PluginSet};
use std::time::Instant;

fn load() -> Option<Plugin> {
    Some(Plugin::load(example_plugin()?).expect("the example plugin loads"))
}

fn run(rx: &mut dyn Receiver, iq: &[rusty_air_sdr_core::Complex32], block: usize) -> RxOutput {
    let mut all = RxOutput::default();
    for b in iq.chunks(block) {
        let mut out = RxOutput::default();
        rx.process(b, &mut out);
        all.decodes.append(&mut out.decodes);
        all.tables.append(&mut out.tables);
    }
    all.decodes.append(&mut rx.flush().decodes);
    all
}

fn offset_hz(d: &rusty_air_sdr_core::Decode) -> f64 {
    d.fields
        .iter()
        .find(|f| f.0 == "offset_hz")
        .unwrap()
        .1
        .parse()
        .unwrap()
}

fn manifest_of_the_example() {
    let Some(p) = load() else { return };
    let m = &p.manifest;
    assert_eq!(
        (
            m.id.as_str(),
            m.modes.len(),
            m.codecs.len(),
            m.signatures.len()
        ),
        ("example_tone", 1, 1, 1)
    );
    assert_eq!(m.modes[0].params[0].key, "threshold_db");
    assert_eq!(m.signatures[0].mode, "example_tone");
    assert_eq!(m.signatures[0].bands, [(433.05, 434.79)]);
}

fn mode_finds_the_bursts_and_their_frequency() {
    let Some(p) = load() else { return };
    // 2 s: 10 bursts at +3000 Hz, 20 dB above the noise in 48 kHz
    let iq = bursts(2.0, 3000.0, 0.1);
    for block in [4096, 37, 1, 48_000] {
        let mut rx = p.receiver(0).unwrap();
        assert_eq!(rx.error(), "");
        let out = run(&mut rx, &iq, block);
        assert_eq!(out.decodes.len(), 10, "block size {block}");
        for d in &out.decodes {
            assert_eq!(d.mode.0, "example_tone");
            assert!((offset_hz(d) - 3000.0).abs() < 20.0, "{}", d.summary);
        }
        let st = rx.status();
        assert!(
            st.locked && st.decodes == 10 && st.text.contains("10 bursts"),
            "{st:?}"
        );
        assert!(
            st.snr_db.is_some_and(|s| (15.0..30.0).contains(&s)),
            "{st:?}"
        );
        let table = out.tables.last().unwrap();
        assert_eq!(
            (table.key.as_str(), table.columns.len(), table.rows.len()),
            ("bursts", 4, 10)
        );
    }
    // a negative offset
    let mut rx = p.receiver(0).unwrap();
    let out = run(&mut rx, &bursts(1.0, -7250.0, 0.05), 2400);
    assert_eq!(out.decodes.len(), 5);
    assert!(
        out.decodes
            .iter()
            .all(|d| (offset_hz(d) + 7250.0).abs() < 20.0)
    );
}

fn settings_are_checked_and_reach_the_plugin() {
    let Some(p) = load() else { return };
    let mut rx = p.receiver(0).unwrap();
    assert_eq!(rx.params()[0].value, "10");
    assert!(rx.set_param("threshold_db", "abc").is_err());
    assert!(
        rx.set_param("threshold_db", "99").is_err(),
        "above the maximum of the manifest"
    );
    assert!(rx.set_param("no_such", "1").is_err());
    assert_eq!(rx.params()[0].value, "10");
    // 40 dB above the noise: the 20 dB bursts are not reported
    rx.set_param("threshold_db", "40").unwrap();
    assert_eq!(rx.params()[0].value, "40");
    assert_eq!(
        run(&mut rx, &bursts(1.0, 3000.0, 0.1), 4096).decodes.len(),
        0
    );
    // after a reset the setting stays, and a lower one finds the bursts again
    rx.reset();
    rx.set_param("threshold_db", "10").unwrap();
    assert_eq!(
        run(&mut rx, &bursts(1.0, 3000.0, 0.1), 4096).decodes.len(),
        5
    );
}

fn bad_samples_do_no_harm() {
    let Some(p) = load() else { return };
    let mut rx = p.receiver(0).unwrap();
    let mut out = RxOutput::default();
    let junk = vec![rusty_air_sdr_core::Complex32::new(f32::NAN, f32::INFINITY); 5000];
    rx.process(&junk, &mut out);
    rx.process(&[], &mut out);
    rx.set_tuning(f64::NAN, 0.0);
    rx.set_tuning(433.92e6, 12_500.0);
    assert_eq!(rx.error(), "");
    assert!(rx.status().level_db.is_finite());
}

fn codec_decodes_mu_law() {
    let Some(p) = load() else { return };
    let mut d = p.decoder(0).unwrap();
    use rusty_air_sdr_core::codec::SpeechDecoder;
    assert_eq!(d.sample_rate(), 8000);
    assert_eq!(
        d.decode(&[0xFF, 0x7F, 0x00, 0x80, 0xE7]),
        [0, 0, -32124, 32124, 260]
    );
    assert!(d.decode(&[]).is_empty());
    // a frame longer than the host permits is cut, not refused
    assert_eq!(d.decode(&vec![0xFF; 10_000]).len(), 4096);
    // two decoders do not share state
    let mut d2 = p.decoder(0).unwrap();
    assert_eq!(d2.decode(&[0x80]), [32124]);
    assert!(p.decoder(1).is_err());
}

fn set_gives_modes_codecs_and_signatures() {
    let Some(dir) = example_plugin() else { return };
    let dirs = vec![PluginDir {
        path: dir.parent().unwrap().to_path_buf(),
        source: "test",
    }];
    let mut set = PluginSet::load(dirs);
    assert!(set.rejected.is_empty(), "{:?}", set.rejected);
    assert_eq!(set.codec_ids(), ["example_ulaw"]);
    assert!(set.available("example_ulaw") && !set.available("imbe"));
    assert_eq!(
        set.decoder("example_ulaw").unwrap().decode(&[0x00]),
        [-32124]
    );
    assert!(set.decoder("imbe").is_none());
    assert_eq!(set.signatures()[0].name, "Example tone bursts");
    // the entry of the mode list: a plain function makes the receiver
    let defs = set.mode_defs();
    assert_eq!(defs.len(), 1);
    let i = &defs[0].info;
    assert_eq!(
        (i.id.0, i.group, i.sample_rate, i.source_rate),
        ("example_tone", "Plugins", 48_000.0, 1_024_000.0)
    );
    let mut rx = (defs[0].receiver)();
    assert_eq!(rx.mode(), i.id);
    assert_eq!(
        run(rx.as_mut(), &bursts(1.0, 1000.0, 0.1), 4096)
            .decodes
            .len(),
        5
    );
    let text = rusty_air_sdr_plugin::report(&set);
    assert!(
        text.contains("example_tone 0.1.0") && text.contains("codecs: example_ulaw"),
        "{text}"
    );
}

fn c_example_reports_a_carrier() {
    let Some(dir) = common::c_example_plugin() else {
        return;
    };
    let p = Plugin::load(&dir).expect("the C example loads");
    let mut rx = p.receiver(0).unwrap();
    let mut out = RxOutput::default();
    rx.process(&vec![rusty_air_sdr_core::Complex32::new(0.01, 0.0); 4096], &mut out);
    assert_eq!(rx.status().text, "no signal");
    for _ in 0..2 {
        rx.process(&vec![rusty_air_sdr_core::Complex32::new(0.9, 0.0); 4096], &mut out);
    }
    assert_eq!(rx.error(), "");
    assert_eq!(out.decodes.len(), 1, "one decode when the carrier comes on");
    assert_eq!(out.decodes[0].summary, "carrier on");
    assert_eq!(
        out.decodes[0].fields,
        [("kind".to_owned(), "carrier".to_owned())]
    );
    assert!(rx.status().locked && rx.status().snr_db.is_none());
}

/// Not a pass / fail test of speed: it prints how fast each runtime runs the example mode.
fn speed_of_the_example_mode() {
    let Some(p) = load() else { return };
    let iq = bursts(10.0, 3000.0, 0.1);
    let mut rx = p.receiver(0).unwrap();
    let t = Instant::now();
    let out = run(&mut rx, &iq, 4096);
    let secs = t.elapsed().as_secs_f64();
    assert_eq!(out.decodes.len(), 50);
    println!(
        "example mode ({}): 10 s of 48 kHz IQ in {secs:.3} s ({:.1} x real time)",
        rusty_air_sdr_plugin::Runtime::selected().name(),
        10.0 / secs
    );
}

on_each_runtime!(
    manifest_of_the_example
    mode_finds_the_bursts_and_their_frequency
    settings_are_checked_and_reach_the_plugin
    bad_samples_do_no_harm
    codec_decodes_mu_law
    set_gives_modes_codecs_and_signatures
    c_example_reports_a_carrier
    speed_of_the_example_mode
);
