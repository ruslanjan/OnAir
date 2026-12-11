// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the messages and of the QSO sequencer.

use super::*;

const P: f64 = 15.0;

fn engine(call: &str, grid: &str) -> QsoEngine {
    QsoEngine::new(QsoConfig {
        my_call: call.into(),
        my_grid: grid.into(),
        dial_hz: 14.074e6,
        ..QsoConfig::default()
    })
}

fn logged(e: &mut QsoEngine) -> Vec<QsoRecord> {
    e.take_events()
        .into_iter()
        .filter_map(|x| match x {
            QsoEvent::Logged(q) => Some(*q),
            _ => None,
        })
        .collect()
}

#[test]
fn messages() {
    assert_eq!(msg_cq("k1abc", "fn42ab"), "CQ K1ABC FN42");
    assert_eq!(msg_cq_mod("dx", "K1ABC", "FN42"), "CQ DX K1ABC FN42");
    assert_eq!(msg_cq_mod("", "K1ABC", "FN42"), "CQ K1ABC FN42");
    assert_eq!(msg_cq_mod("POTA1", "K1ABC", ""), "CQ POTA K1ABC");
    assert_eq!(msg_report("W9XYZ", "K1ABC", -5, true), "W9XYZ K1ABC R-05");
    assert_eq!(msg_report("W9XYZ", "K1ABC", 99, false), "W9XYZ K1ABC +32");
    assert_eq!(
        msg_exch("W9XYZ", "K1ABC", "2b  ema", true),
        "W9XYZ K1ABC R 2B EMA"
    );
    assert_eq!(msg_free("tnx bob 73 gl!!! and more"), "TNX BOB 73 GL");
    assert_eq!(tx_text("w9xyz k1abc rr73 "), "W9XYZ K1ABC RR73");
    assert_eq!(tx_text("hello there my friend"), "HELLO THERE M");
}

#[test]
fn parse() {
    let p = parse_message("CQ DX G4ABC IO91");
    assert_eq!(
        (p.kind, p.from.as_str(), p.grid.as_str()),
        (MsgKind::Cq, "G4ABC", "IO91")
    );
    let p = parse_message("CQ K1ABC FN42");
    assert_eq!((p.kind, p.from.as_str()), (MsgKind::Cq, "K1ABC"));
    let p = parse_message("K1ABC <PJ4/W9XYZ> R-12");
    assert_eq!(
        (p.kind, p.from.as_str(), p.report),
        (MsgKind::RReport, "PJ4/W9XYZ", -12)
    );
    assert_eq!(parse_message("K1ABC W9XYZ RR73").kind, MsgKind::Rr73);
    assert_eq!(parse_message("K1ABC W9XYZ 73").kind, MsgKind::Bye73);
    assert_eq!(parse_message("K1ABC W9XYZ EN37").kind, MsgKind::Grid);
    let p = parse_message("K1ABC W9XYZ R 2B EMA");
    assert_eq!(
        (p.kind, p.contest, p.exch.as_str()),
        (MsgKind::RExch, 1, "2B EMA")
    );
    let p = parse_message("TU; K1ABC W9XYZ 579 0012");
    assert_eq!((p.kind, p.contest), (MsgKind::Exch, 2));
    assert_eq!(parse_message("TNX BOB GL").kind, MsgKind::Other);
    assert_eq!(parse_message("").kind, MsgKind::Other);
}

#[test]
fn slots() {
    assert_eq!(slot_index(29.99, P), 1);
    assert!(slot_even(0.1, P));
    assert!(!slot_even(15.0, P));
    assert_eq!(slot_start(4, P), 60.0);
    assert_eq!(SlotMode::Ft4.period(), 7.5);
    assert_eq!(SlotMode::Ft8.dial_mhz("20m"), 14.074);
    assert_eq!(SlotMode::Jt9.dial_mhz("60m"), 0.0);
    assert_eq!(SlotMode::from_mode_id("q65"), Some(SlotMode::Q65));
}

/// CQ -> a reply with a grid -> our report -> their R-report -> RR73 -> log.
#[test]
fn cq_reply_report_rr73_log() {
    let mut e = engine("K1ABC", "FN42");
    e.start_cq(0.0);
    assert_eq!(e.message_for_slot(0.0), "CQ K1ABC FN42");
    assert_eq!(e.message_for_slot(15.0), "", "an odd slot is not ours");
    e.tx_sent(0.0);
    // W9XYZ answers in the odd slot 15
    e.on_decode(29.0, "K1ABC W9XYZ EN37", -12, 15.0);
    assert_eq!(e.state(), QsoState::Tx2Report);
    assert_eq!(e.dx_call(), "W9XYZ");
    assert_eq!(e.message_for_slot(30.0), "W9XYZ K1ABC -12");
    e.tx_sent(30.0);
    e.on_decode(59.0, "K1ABC W9XYZ R-08", -11, 45.0);
    assert_eq!(e.state(), QsoState::Tx4Rr73);
    let q = logged(&mut e);
    assert_eq!(q.len(), 1);
    assert_eq!((q[0].call.as_str(), q[0].grid.as_str()), ("W9XYZ", "EN37"));
    assert_eq!(
        (q[0].rst_sent.as_str(), q[0].rst_rcvd.as_str()),
        ("-12", "-08")
    );
    assert_eq!(q[0].mode, "FT8");
    assert_eq!(q[0].to_log().band, "20m");
    assert_eq!(e.message_for_slot(60.0), "W9XYZ K1ABC RR73");
    e.tx_sent(60.0);
    // back to CQ after the RR73
    assert_eq!(e.state(), QsoState::Cq);
    assert_eq!(e.message_for_slot(90.0), "CQ K1ABC FN42");
    // they did not copy the RR73: it is sent again, not logged twice
    e.on_decode(89.0, "K1ABC W9XYZ R-08", -11, 75.0);
    assert_eq!(e.state(), QsoState::Tx4Rr73);
    assert!(logged(&mut e).is_empty());
}

/// We answer a CQ: grid -> their report -> our R-report -> their RR73 -> 73 -> log.
#[test]
fn answer_a_cq() {
    let mut e = engine("W9XYZ", "EN37");
    e.call_station(10.0, "K1ABC", "FN42", -7, 0.0, 600.0);
    assert!(!e.cfg.tx_even, "the other parity than theirs");
    assert_eq!(e.cfg.tx_hz, 600.0);
    assert_eq!(e.message_for_slot(15.0), "K1ABC W9XYZ EN37");
    e.tx_sent(15.0);
    e.on_decode(44.0, "W9XYZ K1ABC -12", -9, 30.0);
    assert_eq!(e.message_for_slot(45.0), "K1ABC W9XYZ R-09");
    e.tx_sent(45.0);
    e.on_decode(74.0, "W9XYZ K1ABC RR73", -9, 60.0);
    let q = logged(&mut e);
    assert_eq!(q.len(), 1);
    assert_eq!(q[0].rst_rcvd, "-12");
    assert_eq!(e.message_for_slot(75.0), "K1ABC W9XYZ 73");
    e.tx_sent(75.0);
    assert_eq!(e.state(), QsoState::Idle);
}

#[test]
fn hold_keeps_the_tx_frequency_and_jt65_ends_with_rrr() {
    let mut e = engine("W9XYZ", "EN37");
    e.cfg.hold = true;
    e.cfg.mode = SlotMode::Jt65;
    e.call_station(10.0, "K1ABC", "FN42", -7, 0.0, 600.0);
    assert_eq!(e.cfg.tx_hz, 1500.0);
    e.on_decode(100.0, "W9XYZ K1ABC R-10", -9, 60.0);
    assert_eq!(e.message_for_slot(120.0), "", "an even slot is theirs");
    assert_eq!(e.message_for_slot(180.0), "K1ABC W9XYZ RRR");
    e.tx_sent(180.0);
    assert_eq!(e.state(), QsoState::Tx4Rr73, "RRR waits for the 73");
    e.on_decode(290.0, "W9XYZ K1ABC 73", -9, 240.0);
    assert_eq!(e.state(), QsoState::Idle);
}

#[test]
fn retries_and_watchdog() {
    let mut e = engine("W9XYZ", "EN37");
    e.call_station(0.0, "K1ABC", "FN42", -7, 0.0, 600.0);
    for i in 0..4 {
        let s = 15.0 + 30.0 * f64::from(i);
        assert!(!e.message_for_slot(s).is_empty());
        e.tx_sent(s);
    }
    assert_eq!(e.message_for_slot(135.0), "");
    assert_eq!(e.state(), QsoState::Idle);
    assert!(e.take_events().contains(&QsoEvent::Retries));
    // the watchdog
    let mut e = engine("K1ABC", "FN42");
    e.start_cq(0.0);
    assert!(!e.message_for_slot(300.0).is_empty());
    assert_eq!(e.message_for_slot(390.0), "");
    assert!(e.watchdog_hit());
    assert!(!e.active());
    // halt sends nothing
    let mut e = engine("K1ABC", "FN42");
    e.start_cq(0.0);
    e.halt();
    assert_eq!(e.message_for_slot(0.0), "");
}

#[test]
fn messages_not_for_us_and_auto_seq_off() {
    let mut e = engine("K1ABC", "FN42");
    e.start_cq(0.0);
    e.on_decode(14.0, "G4ABC W9XYZ EN37", -1, 15.0);
    assert_eq!(e.state(), QsoState::Cq);
    e.cfg.auto_seq = false;
    e.on_decode(14.0, "K1ABC W9XYZ EN37", -1, 15.0);
    assert_eq!(e.state(), QsoState::Cq);
    // a preview does not change the engine
    let (at, m) = e.preview(1.0);
    assert_eq!((at, m.as_str()), (30.0, "CQ K1ABC FN42"));
    assert_eq!(e.state(), QsoState::Cq);
}

#[test]
fn field_day_sequence() {
    let mut e = engine("K1ABC", "FN42");
    e.cfg.contest = 1;
    e.cfg.my_exch = "2B EMA".into();
    e.start_cq(0.0);
    e.on_decode(29.0, "K1ABC W9XYZ 6A WI", -3, 15.0);
    assert_eq!(e.message_for_slot(30.0), "W9XYZ K1ABC R 2B EMA");
    e.tx_sent(30.0);
    e.on_decode(59.0, "K1ABC W9XYZ RR73", -3, 45.0);
    let q = logged(&mut e);
    assert_eq!(q.len(), 1);
    assert_eq!(
        (
            q[0].stx.as_str(),
            q[0].srx.as_str(),
            q[0].contest_id.as_str()
        ),
        ("2B EMA", "6A WI", "ARRL-FD")
    );
}

#[test]
fn beacon() {
    let mut b = WsprBeacon::default();
    b.cfg.my_call = "K1ABC".into();
    b.cfg.my_grid = "FN42ab".into();
    b.cfg.every_nth = 2;
    assert_eq!(b.message(), "K1ABC FN42 10");
    assert_eq!(b.message_for_slot(0.0), "", "not started");
    b.start();
    assert_eq!(b.message_for_slot(0.0), "K1ABC FN42 10");
    assert_eq!(b.message_for_slot(120.0), "");
    b.cfg.max_tx = 1;
    b.tx_sent();
    assert_eq!(b.message_for_slot(240.0), "");
    assert!(!b.active());
    assert!(!b.stop_reason().is_empty());
    b.cfg.dbm = 11;
    assert_eq!(b.message(), "");
    assert_eq!(b.audio_hz(), 1500.0);
}

#[test]
fn macros() {
    let v = MacroVars {
        my_call: "K1ABC".into(),
        call: "W9XYZ".into(),
        serial: "007".into(),
        ..Default::default()
    };
    assert_eq!(
        expand_macro("{call} {MYCALL} {SERIAL} {FOO} {", &v),
        "W9XYZ K1ABC 007 {FOO} {"
    );
}
