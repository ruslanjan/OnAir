// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Each message form: encode with the operator's values, then decode with the mode's own receiver.

use super::*;
use rusty_air_sdr_core::{Complex32, ModeId, Receiver, RxOutput};

/// The samples of a payload, at most `max_s` seconds.
fn render(p: &mut dyn Payload, max_s: f64) -> Vec<Complex32> {
    let max = (max_s * p.sample_rate()) as usize;
    let mut v = Vec::new();
    let mut buf = vec![Complex32::default(); 4096];
    while v.len() < max {
        let n = p.fill(&mut buf);
        v.extend_from_slice(&buf[..n]);
        if n < buf.len() {
            break;
        }
    }
    v
}

fn decode(rx: &mut dyn Receiver, x: &[Complex32]) -> String {
    let mut out = RxOutput::default();
    let mut v = Vec::new();
    let mut text = String::new();
    for c in x.chunks(4096) {
        out.clear();
        rx.process(c, &mut out);
        v.extend(out.decodes.drain(..).map(|d| d.summary));
        out.text.drain(..).for_each(|t| text.push_str(&t.text));
    }
    let f = rx.flush();
    v.extend(f.decodes.into_iter().map(|d| d.summary));
    f.text.into_iter().for_each(|t| text.push_str(&t.text));
    format!("{}|{text}", v.join("|"))
}

/// Encode `mode` with the defaults and `set`, check the length, decode with the registry receiver.
fn loop_back(mode: &str, set: &[(&str, &str)], max_s: f64) -> (String, f64) {
    let form = form(mode).unwrap_or_else(|| panic!("{mode}: no form"));
    let mut v = form.defaults();
    for (k, x) in set {
        assert!(form.field(k).is_some(), "{mode}: no field {k}");
        v.insert((*k).into(), (*x).into());
    }
    let def = rusty_air_sdr_modes::registry::lookup(mode)
        .unwrap_or_else(|| panic!("{mode}: not in the registry"));
    let mut p =
        build(form, &v, def.info.sample_rate, false).unwrap_or_else(|e| panic!("{mode}: {e}"));
    assert_eq!(p.sample_rate(), def.info.sample_rate, "{mode}: rate");
    let x = render(p.as_mut(), max_s);
    let secs = x.len() as f64 / def.info.sample_rate;
    let peak = x.iter().map(|c| c.norm()).fold(0f32, f32::max);
    assert!(peak > 0.1 && peak <= 1.0, "{mode}: peak {peak}");
    let mut rx = (def.receiver)();
    rx.set_tuning(145e6, 0.0);
    (decode(rx.as_mut(), &x), secs)
}

#[test]
fn every_form_has_a_registry_mode_and_valid_defaults() {
    for f in FORMS {
        assert!(
            rusty_air_sdr_modes::registry::lookup(f.mode).is_some(),
            "{}",
            f.mode
        );
        assert!(
            f.check(&f.defaults()).is_empty(),
            "{}: {:?}",
            f.mode,
            f.check(&f.defaults())
        );
        if let Some(k) = f.radio_id {
            assert!(f.field(k).is_some());
        }
        assert!(!summary(f, &f.defaults()).is_empty());
    }
    assert!(form("nope").is_none());
}

#[test]
fn bad_values_are_refused() {
    let f = form("pocsag").unwrap();
    let mut v = f.defaults();
    v.insert("capcode".into(), "3000000".into());
    assert!(build(f, &v, 48_000.0, false).is_err());
    v.insert("capcode".into(), "abc".into());
    assert!(f.check(&v)[0].contains("not a whole number"));
    let mut v = f.defaults();
    v.insert("kind".into(), "numeric".into());
    v.insert("text".into(), "12AB".into());
    assert!(build(f, &v, 48_000.0, false).is_err());
    let a = form("aprs").unwrap();
    let mut v = a.defaults();
    v.insert("from".into(), "TOOLONGCALL".into());
    assert!(build(a, &v, 48_000.0, false).is_err());
    let c = form("cw").unwrap();
    let mut v = c.defaults();
    v.insert("text".into(), "   ".into());
    assert!(build(c, &v, 48_000.0, false).is_err());
    let ft = form("ft8").unwrap();
    let mut v = ft.defaults();
    v.insert(
        "text".into(),
        "THIS IS FAR TOO LONG FOR FT8 FREE TEXT".into(),
    );
    assert!(build(ft, &v, 12_000.0, false).is_err());
}

#[test]
fn cw_message_decodes_and_ends() {
    let (d, secs) = loop_back(
        "cw",
        &[("text", "CQ DE N0TST N0TST K"), ("wpm", "20")],
        60.0,
    );
    assert!(d.contains("N0TST"), "{d}");
    assert!(secs < 30.0, "{secs}");
}

#[test]
fn psk31_message_decodes() {
    let (d, _) = loop_back("psk31", &[("text", "HELLO FROM N0TST")], 60.0);
    assert!(d.contains("N0TST"), "{d}");
}

#[test]
fn rtty_message_decodes_once() {
    let (d, secs) = loop_back("rtty", &[("text", "RYRY DE N0TST N0TST")], 60.0);
    assert!(d.contains("N0TST"), "{d}");
    // the decode line and the text each have the message once: it was sent once
    assert!(
        d.split('|')
            .filter(|s| !s.is_empty())
            .all(|s| s.matches("N0TST").count() == 2),
        "{d}"
    );
    assert!(secs < 15.0, "{secs}");
}

#[test]
fn olivia_message_decodes() {
    let (d, _) = loop_back("olivia", &[("text", "N0TST TEST")], 40.0);
    assert!(d.contains("N0TST"), "{d}");
}

#[test]
fn pocsag_page_decodes_with_its_capcode() {
    for baud in ["512", "1200", "2400"] {
        let (d, _) = loop_back(
            "pocsag",
            &[
                ("capcode", "1234565"),
                ("text", "HELLO PAGER"),
                ("baud", baud),
            ],
            10.0,
        );
        assert!(
            d.contains("HELLO PAGER") && d.contains("1234565"),
            "{baud}: {d}"
        );
    }
    let (d, _) = loop_back(
        "pocsag",
        &[("capcode", "8"), ("kind", "numeric"), ("text", "0123 456")],
        10.0,
    );
    assert!(d.contains("0123 456"), "{d}");
}

#[test]
fn aprs_frame_decodes() {
    let (d, _) = loop_back(
        "aprs",
        &[("from", "N0TST-7"), ("info", ">Rust TX test")],
        10.0,
    );
    assert!(d.contains("N0TST-7") && d.contains("Rust TX test"), "{d}");
}

#[test]
fn ft8_message_decodes_in_its_slot() {
    use rusty_air_sdr_mode_wsjt::rx::{SlotClock, WsjtRx};
    let f = form("ft8").unwrap();
    let mut v = f.defaults();
    v.insert("text".into(), "CQ N0TST FN42".into());
    v.insert("start".into(), "at once".into());
    let mut p = build(f, &v, 12_000.0, true).unwrap();
    let mut x = render(p.as_mut(), 20.0);
    assert!((x.len() as f64 / 12_000.0 - 15.0).abs() < 0.01);
    x.extend(vec![Complex32::default(); 12_000 * 16]);
    let mut rx = WsjtRx::new(ModeId("ft8"))
        .with_clock(SlotClock::StreamStart(1_700_000_040.0))
        .inline();
    rx.set_tuning(14.074e6, 0.0);
    let d = decode(&mut rx, &x);
    assert!(d.contains("CQ N0TST FN42"), "{d}");
}

#[test]
fn slots_wait_for_utc() {
    assert_eq!(wsjt::wait_for_slot(30.0, 15.0), 0.0);
    assert!((wsjt::wait_for_slot(31.0, 15.0) - 14.0).abs() < 1e-9);
    let f = form("wspr").unwrap();
    assert_eq!(wsjt::message(f, &f.defaults()).unwrap(), "K1ABC FN42 37");
    let mut p = build(f, &f.defaults(), 12_000.0, false).unwrap();
    assert_eq!(p.sample_rate(), 12_000.0);
    assert!(render(p.as_mut(), 200.0).len() >= 12_000 * 110);
}

#[test]
fn buffers_loop_and_lead() {
    let b = Arc::new(vec![Complex32::new(1.0, 0.0); 10]);
    let mut p = BufPayload::new(b.clone(), 1000.0, false, "x").with_lead(5);
    let mut out = vec![Complex32::new(9.0, 9.0); 32];
    assert_eq!(p.fill(&mut out), 15);
    assert_eq!(out[4], Complex32::default());
    assert_eq!(out[5], Complex32::new(1.0, 0.0));
    assert_eq!(p.fill(&mut out), 0);
    let mut q = BufPayload::new(b, 1000.0, true, "x");
    assert_eq!(q.fill(&mut out), 32);
}

use std::sync::Arc;
