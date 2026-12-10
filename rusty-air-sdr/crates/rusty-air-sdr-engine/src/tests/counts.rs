// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The decode count and the lock of the status bar follow every decode
//! (F8, F15, F22: decodes of the whole-span bank came in while the status
//! said "searching", "decodes 0"), and the counts start at 0 at each start
//! (F16: "dropped 7" stayed across sources, stops and starts).

use super::*;
use crate::SpanStatus;

/// A tuned receiver on a carrier-less channel: never locked, no decodes.
struct QuietRx;

impl Receiver for QuietRx {
    fn mode(&self) -> ModeId {
        ModeId("dmr")
    }
    fn process(&mut self, _iq: &[Complex32], _out: &mut RxOutput) {}
    fn status(&self) -> RxStatus {
        RxStatus {
            text: "searching".into(),
            level_db: -70.0,
            ..RxStatus::default()
        }
    }
    fn reset(&mut self) {}
}

fn quiet_engine() -> Engine {
    let (mut f, _) = factories(tone_src(1000.0), 0, None);
    f.make_receiver = Box::new(|_| Some(Box::new(QuietRx) as Box<dyn Receiver>));
    Engine::spawn_with(cfg(ModeId("dmr"), 0.0, false), false, f)
}

fn bank_status() -> SpanStatus {
    SpanStatus {
        freq_hz: 403.823e6,
        status: RxStatus {
            locked: true,
            snr_db: Some(22.0),
            text: "base station, CC 1".into(),
            decodes: 3,
            ..RxStatus::default()
        },
        locked: 1,
    }
}

#[test]
fn injected_decodes_count_and_span_status_locks() {
    let e = quiet_engine();
    assert!(e.send(Command::Start));
    let s = wait_for(&e, 5.0, |s| s.running);
    assert!(!s.status.locked);
    let inj = e.decode_injector();
    for k in 0..5 {
        assert!(inj.send(Decode::new(ModeId("dmr"), format!("CSBK {k}"))));
    }
    inj.report(Some(bank_status()));
    let s = wait_for(&e, 5.0, |s| s.decodes >= 5 && s.span.is_some());
    assert_eq!(s.injected_decodes, 5);
    assert_eq!(s.status.decodes, 5);
    assert!(s.status.locked, "{:?}", s.status);
    assert_eq!(s.status.snr_db, Some(22.0));
    assert!(
        s.status
            .text
            .starts_with("whole span, 403.8230 MHz: base station"),
        "{}",
        s.status.text
    );
    assert_eq!(s.status.level_db, -70.0);
    assert!(!s.receiver_status.locked);
    // the bank has no locked channel any more: the tuned receiver's status
    inj.report(None);
    let s = wait_for(&e, 5.0, |s| s.span.is_none());
    assert!(!s.status.locked);
    assert_eq!(s.status.text, "searching");
}

#[test]
fn counts_start_at_zero_at_each_start() {
    let e = quiet_engine();
    assert!(e.send(Command::Start));
    wait_for(&e, 5.0, |s| s.running);
    let inj = e.decode_injector();
    assert!(inj.send(Decode::new(ModeId("dmr"), "one")));
    assert!(inj.send(Decode::new(ModeId("dmr"), "two")));
    inj.report(Some(bank_status()));
    wait_for(&e, 5.0, |s| s.decodes == 2 && s.span.is_some());
    assert!(e.send(Command::Stop));
    wait_for(&e, 5.0, |s| !s.running);
    assert!(e.send(Command::Start));
    let s = wait_for(&e, 5.0, |s| s.running);
    assert_eq!((s.decodes, s.status.decodes, s.dropped), (0, 0, 0));
    assert!(s.span.is_none() && !s.status.locked);
}

#[test]
fn receiver_decodes_are_counted() {
    let (f, _) = factories(tone_src(1000.0), 2, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), false, f);
    assert!(e.send(Command::Start));
    let s = wait_for(&e, 5.0, |s| s.decodes >= 10);
    assert_eq!(s.injected_decodes, 0);
    assert!(s.status.decodes >= 10);
}

#[test]
fn dropped_starts_at_zero_at_each_start_and_source() {
    let e = quiet_engine();
    assert!(e.send(Command::Start));
    wait_for(&e, 5.0, |s| s.running);
    // nobody takes the decodes: the queue is full and the oldest go
    let inj = e.decode_injector();
    let mut sent = 0;
    let t0 = Instant::now();
    while sent < DECODE_QUEUE + 50 {
        assert!(t0.elapsed() < Duration::from_secs(20));
        if inj.send(Decode::new(ModeId("dmr"), "x")) {
            sent += 1;
        } else {
            std::thread::sleep(Duration::from_millis(1));
        }
    }
    let s = wait_for(&e, 10.0, |s| s.dropped >= 50);
    assert_eq!(s.decodes, sent as u64);
    assert!(e.send(Command::Stop));
    wait_for(&e, 5.0, |s| !s.running);
    assert!(e.send(Command::Start));
    let s = wait_for(&e, 5.0, |s| s.running);
    assert_eq!(s.dropped, 0);
    let _ = e.take_decodes(usize::MAX);
    for _ in 0..DECODE_QUEUE + 5 {
        while !inj.send(Decode::new(ModeId("dmr"), "y")) {
            std::thread::sleep(Duration::from_millis(1));
        }
    }
    wait_for(&e, 10.0, |s| s.dropped >= 5);
    assert!(e.send(Command::SetSource(SourceKind::TestSignal(ModeId("dmr")))));
    wait_for(&e, 5.0, |s| s.dropped == 0);
}
