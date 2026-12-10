// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! End to end: a mode's test signal -> its receiver -> the voice frames ->
//! the FAKE codec plug-in (loaded from a file as a real one) -> audio. The
//! fake makes a 1 kHz tone whose peak is 100 x the frame size in bytes, so
//! the test also sees that the mode passed frames of the right size.

mod common;

use rusty_air_sdr_codecs::Codecs;
use rusty_air_sdr_core::{Complex32, ModeDef, RxOutput, RxStatus};
use std::sync::Arc;

struct Run {
    samples: Vec<f32>,
    rate: u32,
    status: RxStatus,
    summaries: Vec<String>,
}

fn run(modes: &[ModeDef], id: &str, seconds: f64) -> Run {
    let m = modes
        .iter()
        .find(|m| m.info.id.as_str() == id)
        .unwrap_or_else(|| panic!("no mode {id}"));
    let mut g = (m.generator.expect("generator"))();
    let mut rx = (m.receiver)();
    let total = (seconds * m.info.sample_rate) as usize;
    let block = 4096;
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let mut r = Run {
        samples: Vec::new(),
        rate: 0,
        status: RxStatus::default(),
        summaries: Vec::new(),
    };
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        out.clear();
        rx.process(&buf[..n], &mut out);
        if let Some(a) = out.audio.take() {
            r.rate = a.rate;
            r.samples.extend(a.samples);
        }
        r.summaries.extend(out.decodes.drain(..).map(|d| d.summary));
        if done % (block * 8) == 0 {
            let st = rx.status();
            if st.text.contains("voice codec") {
                r.status = st;
            }
        }
        done += n;
    }
    if r.status.text.is_empty() {
        r.status = rx.status();
    }
    r
}

/// The codecs folder with the fake plug-in under `ids`.
fn fake_codecs(tag: &str, ids: &[&str]) -> Arc<Codecs> {
    let dir = common::temp_dir(tag);
    for id in ids {
        common::put(common::fake(), &dir, id);
    }
    Arc::new(Codecs::with_dirs(vec![dir]))
}

fn peak(s: &[f32]) -> f32 {
    s.iter().fold(0.0f32, |a, &v| a.max(v.abs()))
}

/// Checks the audio of the fake: about `bytes` x 100 peak, at the 8 kHz codec rate.
fn check_tone(r: &Run, bytes: usize, min_seconds: f64) {
    assert!(r.rate > 0, "no audio; {:?}", r.summaries);
    let secs = r.samples.len() as f64 / f64::from(r.rate);
    assert!(secs >= min_seconds, "{secs:.2} s of audio");
    let want = 100.0 * bytes as f32 / 32768.0;
    let p = peak(&r.samples);
    assert!((p - want).abs() < want * 0.1, "peak {p}, want {want}");
}

#[test]
fn dmr_voice_through_the_fake_codec() {
    let c = fake_codecs("dmr", &["ambe2"]);
    let _g = rusty_air_sdr_core::codec::install_local(c);
    let r = run(rusty_air_sdr_mode_dmr::MODES, "dmr", 12.0);
    check_tone(&r, 12, 0.5);
    assert!(!r.status.text.contains("missing"), "{}", r.status.text);
}

#[test]
fn dmr_without_codec_says_missing() {
    let c = fake_codecs("dmr-none", &[]);
    let _g = rusty_air_sdr_core::codec::install_local(c);
    let r = run(rusty_air_sdr_mode_dmr::MODES, "dmr", 6.0);
    assert!(r.samples.is_empty());
    assert!(
        r.status.text.contains("voice codec ambe2 missing"),
        "{}",
        r.status.text
    );
}

#[test]
fn p25_voice_through_the_fake_codec() {
    let c = fake_codecs("p25", &["imbe"]);
    let _g = rusty_air_sdr_core::codec::install_local(c);
    let r = run(rusty_air_sdr_mode_dmr::MODES, "p25", 12.0);
    check_tone(&r, 23, 0.5);
}

#[test]
fn nxdn_voice_through_the_fake_codec() {
    let c = fake_codecs("nxdn", &["ambe2"]);
    let _g = rusty_air_sdr_core::codec::install_local(c);
    let r = run(rusty_air_sdr_mode_chanvoice::MODES, "nxdn", 10.0);
    check_tone(&r, 12, 0.5);
}

#[test]
fn dpmr_voice_through_the_fake_codec() {
    let c = fake_codecs("dpmr", &["ambe2"]);
    let _g = rusty_air_sdr_core::codec::install_local(c);
    let r = run(rusty_air_sdr_mode_chanvoice::MODES, "dpmr_pmr446", 10.0);
    check_tone(&r, 12, 0.5);
}

#[test]
fn p25p2_voice_through_the_fake_codec() {
    let c = fake_codecs("p25p2", &["ambe2"]);
    let _g = rusty_air_sdr_core::codec::install_local(c);
    let r = run(rusty_air_sdr_mode_chanvoice::MODES, "p25_phase_2", 10.0);
    check_tone(&r, 12, 0.3);
}

#[test]
fn dstar_voice_through_the_fake_codec() {
    let c = fake_codecs("dstar", &["ambe"]);
    let _g = rusty_air_sdr_core::codec::install_local(c);
    let r = run(
        rusty_air_sdr_mode_general::MODES,
        rusty_air_sdr_mode_general::dstar::rx::ID.as_str(),
        8.0,
    );
    check_tone(&r, 12, 0.5);
}

#[test]
fn fusion_voice_through_the_fake_codec() {
    // only `ysf`: every frame goes to it as sent (9, 7 or 18 bytes): the loudest is the 18 byte voice FR frame
    let c = fake_codecs("ysf", &["ysf"]);
    let _g = rusty_air_sdr_core::codec::install_local(c);
    let r = run(rusty_air_sdr_mode_general::MODES, "yaesu_fusion", 12.0);
    check_tone(&r, 18, 0.5);
    // with `ambe2` too, V/D mode 1 frames go to it in the DMR layout (12 bytes)
    let c = fake_codecs("ysf2", &["ysf", "ambe2"]);
    let _g = rusty_air_sdr_core::codec::install_local(c);
    let r = run(rusty_air_sdr_mode_general::MODES, "yaesu_fusion", 12.0);
    let has12 = r
        .samples
        .iter()
        .any(|v| (v.abs() - 1200.0 / 32768.0).abs() < 0.002);
    assert!(has12, "no V/D mode 1 audio through ambe2");
}
