// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the bank, the tap, the queue and the worker on synthetic spans.

use crate::*;
use onair_core::{Complex32, Decode, ModeId, ModeInfo, Receiver, RxOutput, RxStatus};
use onair_dsp::{Mixer, Resampler};
use onair_engine::{Tap, TapCtx, TapEvent, Tuning};
use std::time::Duration;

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

/// Three test signals at three offsets of one span give the decodes of all
/// three, through the polyphase bank.
#[test]
fn three_signals_three_offsets() {
    let rate = 1.2e6;
    let x = span(&THREE, rate, 4.0, 0.01);
    let (mut b, rx) = bank_with_three();
    for blk in x.chunks(16_384) {
        b.process(blk, CENTER, rate);
    }
    let v = b.view();
    assert!(v.bins >= 4, "the polyphase bank is in use");
    for c in &v.channels {
        assert_eq!(c.state, ChannelState::Running);
        assert!(c.path.starts_with("bin"), "{}", c.path);
    }
    let n = per_mode(&decodes_of(&rx));
    assert!(n.iter().all(|&k| k > 0), "decodes per channel {n:?}");
    assert_eq!(
        v.channels.iter().map(|c| c.decodes as usize).sum::<usize>(),
        n.iter().sum::<usize>()
    );
}

/// Splitting the span into other blocks gives the same decodes.
#[test]
fn block_sizes_give_the_same_decodes() {
    let rate = 1.2e6;
    let x = span(&THREE, rate, 2.5, 0.01);
    let mut counts = Vec::new();
    for size in [37usize, 4096, 100_000] {
        let (mut b, rx) = bank_with_three();
        for blk in x.chunks(size) {
            b.process(blk, CENTER, rate);
        }
        let n = per_mode(&decodes_of(&rx));
        assert!(n.iter().all(|&k| k > 0), "{size}: {n:?}");
        counts.push(n);
    }
    assert!(counts.windows(2).all(|w| w[0] == w[1]), "{counts:?}");
}

/// A channel too wide for the bins goes the direct path and still decodes.
#[test]
fn direct_path_for_a_narrow_span() {
    // 120 ksps: AIS (96 ksps) does not fit in a bin of any bank
    let rate = 120e3;
    let x = span(&[(ModeId("ais"), 5e3)], rate, 3.0, 0.01);
    let mut b = Bank::new();
    let (tx, rx) = crossbeam_channel::bounded(1000);
    b.set_output(Some(Box::new(tx)));
    b.add(ChannelId(1), ChannelSpec::new(ModeId("ais"), CENTER + 5e3))
        .unwrap();
    for blk in x.chunks(8192) {
        b.process(blk, CENTER, rate);
    }
    let v = b.view();
    assert_eq!(v.bins, 0);
    assert_eq!(v.channels[0].path, "direct");
    assert!(!decodes_of(&rx).is_empty());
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

/// A receiver panic removes only its channel; the others go on.
#[test]
fn a_receiver_panic_removes_only_that_channel() {
    let rate = 1.2e6;
    let x = span(&THREE, rate, 4.0, 0.01);
    let (mut b, rx) = bank_with_three();
    b.add_receiver(
        ChannelId(9),
        ChannelSpec::new(ModeId("bomb"), CENTER - 100e3).named("bomb"),
        &BOMB_INFO,
        Box::new(Bomb {
            after: 10_000,
            seen: 0,
        }),
    )
    .unwrap();
    assert_eq!(b.len(), 4);
    let std_hook = std::panic::take_hook();
    std::panic::set_hook(Box::new(|_| {}));
    for blk in x.chunks(16_384) {
        b.process(blk, CENTER, rate);
    }
    std::panic::set_hook(std_hook);
    assert_eq!(b.len(), 3);
    let v = b.view();
    assert!(v.notes.iter().any(|n| n.contains("bomb")), "{:?}", v.notes);
    let n = per_mode(&decodes_of(&rx));
    assert!(n.iter().all(|&k| k > 0), "{n:?}");
}

/// A channel outside the usable span waits; a retune that brings it in
/// starts it.
#[test]
fn out_of_span_and_retune() {
    let mut b = Bank::new();
    b.add(
        ChannelId(1),
        ChannelSpec::new(ModeId("pocsag"), CENTER + 700e3),
    )
    .unwrap();
    let blk = vec![Complex32::new(0.01, 0.0); 4096];
    assert_eq!(b.view().channels[0].state, ChannelState::Waiting);
    b.process(&blk, CENTER, 1.2e6);
    assert_eq!(b.view().channels[0].state, ChannelState::OutOfSpan);
    b.process(&blk, CENTER + 600e3, 1.2e6);
    assert_eq!(b.view().channels[0].state, ChannelState::Running);
    let mut s = ChannelSpec::new(ModeId("pocsag"), CENTER + 600e3);
    s.enabled = false;
    b.update(ChannelId(1), s).unwrap();
    b.process(&blk, CENTER + 600e3, 1.2e6);
    assert_eq!(b.view().channels[0].state, ChannelState::Disabled);
    assert!(
        b.update(ChannelId(7), ChannelSpec::new(ModeId("ais"), 1.0))
            .is_err()
    );
    assert!(b.remove(ChannelId(1)));
    assert!(!b.remove(ChannelId(1)));
}

/// Bad input never panics the bank.
#[test]
fn bad_input() {
    let (mut b, _rx) = bank_with_three();
    assert!(
        b.add(ChannelId(1), ChannelSpec::new(ModeId("ais"), 1.0))
            .is_err()
    );
    assert!(
        b.add(ChannelId(50), ChannelSpec::new(ModeId("nope"), 1.0))
            .is_err()
    );
    assert!(
        b.add(ChannelId(51), ChannelSpec::new(ModeId("ais"), f64::NAN))
            .is_err()
    );
    let junk = vec![Complex32::new(f32::NAN, f32::INFINITY); 5000];
    b.process(&junk, CENTER, 1.2e6);
    b.process(&junk, CENTER, f64::NAN);
    b.process(&junk, f64::INFINITY, 1.2e6);
    b.process(&[], CENTER, 0.0);
    b.process(&[Complex32::new(1e30, -1e30); 3], CENTER, 2.4e6);
    b.flush();
    b.reset();
    assert_eq!(b.len(), 3);
}

fn tuning(rate: f64) -> Tuning {
    Tuning {
        mode: ModeId("fm"),
        center: CENTER,
        offset: 0.0,
        source_rate: rate,
        channel_rate: 48e3,
    }
}

/// A full queue drops blocks and counts them; the tap never waits.
#[test]
fn a_full_queue_drops_and_counts() {
    let cfg = WideConfig {
        queue_blocks: 4,
        queue_samples: 1 << 20,
    };
    let (mut tap, rx, counters) = WideTap::with_queue(cfg);
    let t = tuning(1e6);
    let blk = vec![Complex32::new(1.0, 0.0); 1000];
    let mut ctx = TapCtx::default();
    for _ in 0..10 {
        tap.event(
            &TapEvent::Iq {
                samples: &blk,
                tuning: &t,
            },
            &mut ctx,
        );
    }
    use std::sync::atomic::Ordering::Relaxed;
    assert_eq!(rx.len(), 4);
    assert_eq!(counters.blocks.load(Relaxed), 10);
    assert_eq!(counters.dropped_blocks.load(Relaxed), 6);
    assert_eq!(counters.dropped_samples.load(Relaxed), 6000);
    // the sample limit
    let cfg = WideConfig {
        queue_blocks: 100,
        queue_samples: 2500,
    };
    let (mut tap, rx, counters) = WideTap::with_queue(cfg);
    for _ in 0..5 {
        tap.event(
            &TapEvent::Iq {
                samples: &blk,
                tuning: &t,
            },
            &mut ctx,
        );
    }
    assert_eq!(rx.len(), 2);
    assert_eq!(counters.dropped_blocks.load(Relaxed), 3);
    assert_eq!(
        tap.wants(),
        onair_engine::TapMask::IQ | onair_engine::TapMask::STATE
    );
}

/// The worker thread with the tap: the same three decodes, fed through
/// `Tap::event` as the engine does.
#[test]
fn worker_through_the_tap() {
    let rate = 1.2e6;
    let x = span(&THREE, rate, 4.0, 0.01);
    let wide = Wide::spawn(WideConfig {
        queue_blocks: 1 << 12,
        queue_samples: 1 << 24,
    });
    let (tx, rx) = crossbeam_channel::bounded(10_000);
    assert!(wide.set_output(Some(Box::new(tx))));
    for (m, off) in THREE {
        wide.add(ChannelSpec::new(m, CENTER + off).named(m.0))
            .unwrap();
    }
    assert!(wide.add(ChannelSpec::new(ModeId("nope"), 1.0)).is_err());
    let mut tap = wide.tap();
    let t = tuning(rate);
    let mut ctx = TapCtx::default();
    // wait for the worker to take the channels (the tap copies nothing before)
    assert!(wide.wait_idle(Duration::from_secs(5)));
    tap.event(&TapEvent::Started, &mut ctx);
    for blk in x.chunks(16_384) {
        tap.event(
            &TapEvent::Iq {
                samples: blk,
                tuning: &t,
            },
            &mut ctx,
        );
    }
    tap.event(&TapEvent::EndOfInput, &mut ctx);
    // a debug build on a busy machine is slow: give the worker time
    assert!(wide.wait_idle(Duration::from_secs(600)));
    std::thread::sleep(Duration::from_millis(250));
    let st = wide.status();
    assert!(st.alive);
    assert_eq!(st.dropped_blocks, 0);
    assert_eq!(st.bank.channels.len(), 3);
    let n = per_mode(&decodes_of(&rx));
    assert!(n.iter().all(|&k| k > 0), "{n:?}");
    let id = st.bank.channels[0].id;
    // the parameters may be empty for a mode without any
    let _ = wide.params(id, Duration::from_secs(2));
    assert!(wide.remove(id));
    assert!(wide.wait_idle(Duration::from_secs(5)));
    std::thread::sleep(Duration::from_millis(250));
    assert_eq!(wide.status().bank.channels.len(), 2);
}

/// In a real engine: the test signal of POCSAG, a wide channel on it, the
/// decodes come back through the engine's decode stream.
#[test]
fn in_the_engine() {
    use onair_core::SourceKind;
    use onair_engine::{Engine, EngineConfig};
    let mode = ModeId("pocsag");
    let info = onair_modes::registry::info(mode).unwrap();
    let engine = Engine::spawn(
        EngineConfig {
            source: SourceKind::TestSignal(mode),
            mode: ModeId("fm"),
            audio: false,
            unpaced: false,
            ..EngineConfig::default()
        },
        false,
    );
    let wide = Wide::spawn(WideConfig::default());
    wide.add(ChannelSpec::new(mode, info.default_frequency).named("pager"))
        .unwrap();
    wide.set_output(Some(Box::new(engine.decode_injector())));
    engine.add_tap(Box::new(wide.tap())).unwrap();
    assert!(wide.wait_idle(Duration::from_secs(5)));
    engine.send(onair_engine::Command::Start);
    let end = std::time::Instant::now() + Duration::from_secs(20);
    let mut got = Vec::new();
    while std::time::Instant::now() < end && got.is_empty() {
        std::thread::sleep(Duration::from_millis(50));
        got.extend(
            engine
                .take_decodes(1000)
                .into_iter()
                .filter(|d| field(d, FIELD_CHANNEL) == Some("pager")),
        );
    }
    assert!(
        !got.is_empty(),
        "no wide decode; status {:?}",
        wide.status()
    );
    assert_eq!(got[0].mode, mode);
}

/// The automatic search on a bank: the carriers of a span get channels.
fn auto_run(auto: &mut crate::auto::Auto, b: &mut Bank, x: &[Complex32], rate: f64) {
    for blk in x.chunks(16_384) {
        auto.process(blk, CENTER, rate, b);
        b.process(blk, CENTER, rate);
    }
}

/// Known channels: the carriers on them get their modes at once.
#[test]
fn auto_known_channels() {
    use crate::auto::{Auto, AutoConfig, AutoState};
    let rate = 250e3;
    let two = [(ModeId("pocsag"), -50e3), (ModeId("aprs"), 50e3)];
    let x = span(&two, rate, 6.0, 0.01);
    let mut b = Bank::new();
    let (tx, rx) = crossbeam_channel::bounded(10_000);
    b.set_output(Some(Box::new(tx)));
    let mut auto = Auto::new(AutoConfig {
        known: vec![
            (CENTER - 50e3, "pocsag".into()),
            (CENTER + 50e3 + 2e3, "aprs".into()),
        ],
        ..AutoConfig::default()
    });
    auto_run(&mut auto, &mut b, &x, rate);
    let e = auto.entries();
    assert_eq!(e.len(), 2, "{e:?}");
    for en in &e {
        assert!(matches!(en.state, AutoState::Running(_)), "{en:?}");
        assert_eq!(en.identity, "known channel");
    }
    let modes: Vec<ModeId> = e.iter().filter_map(|e| e.mode).collect();
    assert!(modes.contains(&ModeId("pocsag")) && modes.contains(&ModeId("aprs")));
    assert_eq!(b.len(), 2);
    let ds = decodes_of(&rx);
    for m in ["pocsag", "aprs"] {
        assert!(ds.iter().any(|d| d.mode == ModeId(m)), "no {m} decode");
    }
    // off: the channel goes; clear: everything goes
    let id = e[0].id;
    auto.set_enabled(id, false, &mut b);
    assert_eq!(b.len(), 1);
    assert_eq!(
        auto.entries().iter().find(|x| x.id == id).unwrap().state,
        AutoState::Off
    );
    auto.clear(&mut b);
    assert!(b.is_empty());
    assert!(auto.entries().is_empty());
}

/// No list: the identifier finds out that a carrier is POCSAG.
#[test]
fn auto_identifies_a_carrier() {
    use crate::auto::{Auto, AutoConfig, AutoState};
    let rate = 250e3;
    let x = span(&[(ModeId("pocsag"), 75e3)], rate, 8.0, 0.01);
    let mut b = Bank::new();
    let (tx, rx) = crossbeam_channel::bounded(10_000);
    b.set_output(Some(Box::new(tx)));
    let mut auto = Auto::new(AutoConfig::default());
    auto_run(&mut auto, &mut b, &x, rate);
    let e = auto.entries();
    assert_eq!(e.len(), 1, "{e:?}");
    assert_eq!(e[0].mode, Some(ModeId("pocsag")), "{e:?}");
    assert!(matches!(e[0].state, AutoState::Running(_)), "{e:?}");
    assert!((e[0].abs_hz - CENTER - 75e3).abs() < 3e3);
    assert!(decodes_of(&rx).iter().any(|d| d.mode == ModeId("pocsag")));
}

/// The worker with the automatic search through the tap (no channel added
/// by hand: the tap copies because the search is on).
#[test]
fn auto_in_the_worker() {
    let rate = 250e3;
    let x = span(&[(ModeId("pocsag"), -25e3)], rate, 4.0, 0.01);
    let wide = Wide::spawn(WideConfig {
        queue_blocks: 1 << 12,
        queue_samples: 1 << 24,
    });
    let (tx, rx) = crossbeam_channel::bounded(10_000);
    assert!(wide.set_output(Some(Box::new(tx))));
    assert!(wide.set_auto(Some(crate::auto::AutoConfig {
        known: vec![(CENTER - 25e3, "pocsag".into())],
        ..Default::default()
    })));
    let mut tap = wide.tap();
    let t = tuning(rate);
    let mut ctx = TapCtx::default();
    assert!(wide.wait_idle(Duration::from_secs(5)));
    for blk in x.chunks(16_384) {
        tap.event(
            &TapEvent::Iq {
                samples: blk,
                tuning: &t,
            },
            &mut ctx,
        );
    }
    assert!(wide.wait_idle(Duration::from_secs(600)));
    std::thread::sleep(Duration::from_millis(250));
    let st = wide.status();
    assert!(st.auto_on);
    assert_eq!(st.auto.len(), 1, "{:?}", st.auto);
    assert_eq!(st.bank.channels.len(), 1);
    assert!(decodes_of(&rx).iter().any(|d| d.mode == ModeId("pocsag")));
    assert!(wide.set_auto(None));
    assert!(wide.wait_idle(Duration::from_secs(5)));
    std::thread::sleep(Duration::from_millis(250));
    let st = wide.status();
    assert!(!st.auto_on && st.bank.channels.is_empty());
}
