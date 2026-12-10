// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the Operate page. Nothing is sent: the audio goes back into
//! the decoders (loop-back), and the page is never armed with a radio.

use super::super::tests::with_cx;
use super::*;
use onair_mode_wsjt::common::{DecState, Slot, decode_slot};

/// A slot start (UTC s) on the 15, 7.5 and 3.75 s grids.
const T: f64 = 1_794_485_100.0;

fn loop_back(m: SlotMode, msg: &str) -> Vec<String> {
    let audio = burst::render_slot(m, msg, 1500.0, 0.5).expect("the encoder takes the message");
    let mut s = Slot::new(
        burst::wsjt_mode(m),
        audio.iter().map(|c| c.re).collect(),
        0.0,
    );
    s.period = m.period();
    decode_slot(&s, &mut DecState::default())
        .into_iter()
        .map(|d| d.msg)
        .collect()
}

#[test]
fn encode_then_decode_ft8_and_ft4() {
    for m in [SlotMode::Ft8, SlotMode::Ft4] {
        for msg in ["CQ K1ABC FN42", "W9XYZ K1ABC -12", "W9XYZ K1ABC RR73"] {
            let got = loop_back(m, msg);
            assert!(
                got.iter().any(|g| g == msg),
                "{}: sent {msg:?}, decoded {got:?}",
                m.name()
            );
        }
    }
}

#[test]
fn a_late_burst_is_refused_and_the_plan_is_above_the_dial() {
    let b = Burst {
        mode: SlotMode::Ft8,
        msg: "CQ K1ABC FN42".into(),
        dial_hz: 14.074e6,
        audio_hz: 1500.0,
        slot_start: T,
        now: T + 0.1,
    };
    let s = b.samples(0.5).unwrap();
    assert!(s.len() as f64 / onair_mode_wsjt::common::AUDIO_RATE > 12.0);
    let late = Burst { now: T + 7.0, ..b };
    assert!(late.samples(0.5).unwrap_err().contains("too late"));
    let p = late.plan(&TxOut::default(), 12.6);
    assert_eq!(p.target, Target::DummyLoad);
    assert_eq!(p.lo_hz, 14.074e6 + 1500.0);
    assert!(p.hi_hz > p.lo_hz);
}

#[test]
fn rows_of_the_decodes() {
    let at = |s: f64| std::time::UNIX_EPOCH + std::time::Duration::from_secs_f64(s);
    let mut d = Decode::new(onair_core::ModeId("ft8"), "x")
        .field("message", "CQ W9XYZ EN37")
        .field("slot_utc", hhmmss(T + 15.0))
        .field("snr_db", "-11.6")
        .field("audio_hz", "1234")
        .field("call", "W9XYZ")
        .field("grid", "EN37")
        .field("cq", "true");
    d.time = at(T + 29.0);
    let r = row_of(&d, SlotMode::Ft8).unwrap();
    assert_eq!((r.slot, r.snr, r.hz, r.cq), (T + 15.0, -12, 1234.0, true));
    assert!(row_of(&d, SlotMode::Ft4).is_none(), "another mode");
    // an FT4 slot of 7.5 s starts half a second before its whole-second text
    assert_eq!(slot_of(&hhmmss(T + 7.0), T + 10.0, 7.5), T + 7.5);
    assert_eq!(hhmm_of(T), "12:05:00");
}

/// The page with the station K1ABC FN42 at the time `now`.
fn step(p: &mut OperatePanel, now: f64, d: &[Decode]) {
    with_cx(d, |cx| p.step(now, cx, d));
}

/// CQ -> reply -> report -> RR73 -> log, through the page: not armed, so
/// the scheduler sends nothing; the QSO goes to the logbook.
#[test]
fn cq_reply_report_rr73_log_through_the_page() {
    let hub = super::super::hub::new_hub();
    let mut p = OperatePanel::new(hub.clone());
    p.s.grid = "FN42".into();
    step(&mut p, T - 1.0, &[]);
    assert!(p.station_ok());
    p.eng.start_cq(T);
    step(&mut p, T + 0.2, &[]);
    assert!(p.running.is_none(), "not armed: nothing starts");
    assert!(
        p.last_tx.starts_with("Not sent (not armed): CQ K1ABC FN42"),
        "{}",
        p.last_tx
    );
    assert_eq!(p.slots.get(&slot_index(T + 0.01, 15.0)), Some(&'F'));
    // the operator side of the sequence, as if each burst went out
    p.eng.tx_sent(T);
    p.eng.on_decode(T + 29.0, "K1ABC W9XYZ EN37", -12, T + 15.0);
    assert_eq!(p.eng.message_for_slot(T + 30.0), "W9XYZ K1ABC -12");
    p.eng.tx_sent(T + 30.0);
    p.eng.on_decode(T + 59.0, "K1ABC W9XYZ R-08", -11, T + 45.0);
    assert_eq!(p.eng.message_for_slot(T + 60.0), "W9XYZ K1ABC RR73");
    p.take_events();
    assert_eq!((p.logged, p.last_logged.as_str()), (1, "W9XYZ"));
    {
        let h = hub.borrow();
        assert_eq!(h.inbox.len(), 1);
        assert_eq!(
            (
                h.inbox[0].call.as_str(),
                h.inbox[0].rst_sent.as_str(),
                h.inbox[0].rst_rcvd.as_str()
            ),
            ("W9XYZ", "-12", "-08")
        );
    }
    // Halt stops everything and disarms
    p.armed = true;
    p.halt();
    assert!(!p.armed && !p.eng.active());
}

#[test]
fn saved_settings_never_enable_radio_output() {
    let mut p = OperatePanel::new(super::super::hub::new_hub());
    assert_eq!(p.s.out.target, Target::DummyLoad);
    p.s.out.safety.radio_output = true;
    let s = p.save().unwrap();
    p.load(&s);
    assert!(!p.s.out.safety.radio_output);
    assert!(!p.armed);
}
