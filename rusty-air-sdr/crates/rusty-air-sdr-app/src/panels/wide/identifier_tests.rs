// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Headless kittest tests of the Signal identifier window: what it shows
//! for a TETRA carrier and what its buttons ask the app to do.

use super::*;
use crate::panels::Requests;
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_engine::Snapshot;

const RATE: f64 = 2.0e6;
const CENTER: f64 = 392.75e6;
const OFF: f64 = 25e3;

struct State {
    panel: Identifier,
    /// Where the radio is now.
    center: f64,
    req: Requests,
}

/// The TETRA test signal `OFF` Hz from the centre of a 2 MHz span, in noise.
fn tetra_span() -> Vec<Complex32> {
    let info = registry::info(ModeId("tetra")).expect("the tetra mode");
    let mut g = registry::generator(info.id).expect("its generator");
    let mut x = vec![Complex32::default(); (info.sample_rate * 1.6) as usize];
    g.generate(&mut x);
    let (mut y, mut z) = (Vec::new(), Vec::new());
    rusty_air_sdr_dsp::Resampler::new(info.sample_rate, RATE).process(&x, &mut y);
    rusty_air_sdr_dsp::Mixer::new(RATE, OFF).process(&y, &mut z);
    let mut s = 0x2545_F491_4F6C_DD1Du64;
    for v in &mut z {
        let mut r = || {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            (s >> 40) as f32 / (1u64 << 24) as f32 - 0.5
        };
        *v += Complex32::new(r(), r()) * 0.05;
    }
    z
}

fn harness(job: Job, center: f64) -> Harness<'static, State> {
    let panel = Identifier::new(Rc::new(Wide::spawn(WideConfig::default())));
    panel.cap.run_now(job, &tetra_span(), CENTER, RATE);
    let state = State {
        panel,
        center,
        req: Requests::default(),
    };
    Harness::builder()
        .with_size(egui::vec2(520.0, 900.0))
        .with_accessibility_check(false)
        .build_ui_state(
            |ui, s: &mut State| {
                let snap = Snapshot {
                    center: s.center,
                    sample_rate: RATE,
                    ..Snapshot::default()
                };
                let st = Station::default();
                let mut cx = PanelCtx {
                    snapshot: &snap,
                    new_decodes: &[],
                    new_text: &[],
                    mode: ModeId("fm"),
                    center: s.center,
                    offset: 0.0,
                    station: &st,
                    identify: None,
                    identify_all: false,
                    whole_span: false,
                    follow_calls: false,
                    muted: false,
                    source: None,
                    new_memories: &[],
                    requests: &mut s.req,
                };
                s.panel.ui(ui, &mut cx);
            },
            state,
        )
}

#[test]
fn tetra_is_named_with_its_confidence_and_decode_tunes_to_it() {
    // "Tuned channel" with the 200 kHz FM broadcast mode set, as in the report
    let mut h = harness(
        Job::At {
            hz: OFF,
            width_hz: 200e3,
        },
        CENTER,
    );
    h.run_steps(3);
    h.get_by_label_contains("Most likely TETRA");
    h.get_by_label_contains("% sure");
    h.get_by_label("decoder reads it");
    // the reasons are open for a single signal
    h.get_by_label_contains("symbol rate 18000 Bd matches");
    h.get_all_by_label("Decode")
        .next()
        .expect("a Decode button")
        .click();
    h.run_steps(2);
    let r = &h.state().req;
    assert_eq!(r.mode, Some(ModeId("tetra")));
    assert!(r.start);
    assert_eq!(r.center, None);
    assert!(
        r.offset.is_some_and(|o| (o - OFF).abs() < 500.0),
        "{:?}",
        r.offset
    );
    h.get_by_label_contains("Decoding 392.77");
}

#[test]
fn tune_follows_a_radio_that_moved() {
    // the radio went 300 kHz up after the capture: the button tunes to the
    // signal's frequency, not to its old offset
    let mut h = harness(
        Job::One {
            lo_hz: 0.0,
            hi_hz: 0.0,
        },
        CENTER + 300e3,
    );
    h.run_steps(3);
    h.get_all_by_label("Tune")
        .next()
        .expect("a Tune button")
        .click();
    h.run_steps(2);
    let r = &h.state().req;
    assert_eq!(r.mode, None);
    assert!(
        r.offset.is_some_and(|o| (o - (OFF - 300e3)).abs() < 500.0),
        "{:?}",
        r.offset
    );
    // out of the span: the centre moves
    let mut h = harness(
        Job::One {
            lo_hz: 0.0,
            hi_hz: 0.0,
        },
        100e6,
    );
    h.run_steps(3);
    h.get_all_by_label("Tune")
        .next()
        .expect("a Tune button")
        .click();
    h.run_steps(2);
    let r = &h.state().req;
    assert!(
        r.center.is_some_and(|c| (c - (CENTER + OFF)).abs() < 500.0),
        "{:?}",
        r.center
    );
    assert_eq!(r.offset, Some(0.0));
}

#[test]
fn all_signals_lists_each_with_a_confidence() {
    let mut h = harness(Job::All { max_n: 12 }, CENTER);
    h.run_steps(3);
    assert!(h.query_all_by_label_contains("Most likely TETRA").count() == 1);
    assert!(h.query_all_by_label_contains(" %").count() >= 2);
}
