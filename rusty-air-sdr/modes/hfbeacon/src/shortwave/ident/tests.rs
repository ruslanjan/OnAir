// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

const EIBI: &str = "kHz:75;Time(UTC):93;Days:59;ITU:49;Station:201;Lng:49;Target:62;Remarks:135;P:35;Start:60;Stop:60;\r\n\
5955;0000-2400;;HOL;Radio Nederland test;D;Eu;;1;;\n\
9420;2200-0200;Mo-Fr;GRC;Voice of Greece;GR;Eu;;1;;\n\
9420.5;1200-1300;1357;CHN;China Radio International;E;Eu;;1;;\n\
6070;0800-1000;SaSu;D;Channel 292;E;WEu;;1;;\n\
nonsense line\n\
;1000-1100;;X;bad;E;Eu\n";

#[test]
fn parses_eibi() {
    let e = parse_eibi(EIBI);
    assert_eq!(e.len(), 4, "{e:?}");
    assert_eq!(e[0].khz, 5955.0);
    assert_eq!((e[0].start_min, e[0].end_min, e[0].days), (0, 1440, 0x7F));
    assert_eq!(e[0].lang, "D");
    assert_eq!(
        (e[1].start_min, e[1].end_min, e[1].days),
        (22 * 60, 120, 0b0011111)
    );
    assert_eq!(e[1].station, "Voice of Greece");
    assert_eq!(e[2].days, 0b1010101);
    assert_eq!(e[2].lang, "en");
    assert_eq!(e[3].days, 0b1100000);
    assert_eq!(eibi_days("Sa-Mo"), 0b1100001);
    assert_eq!(eibi_days("x"), 0x7F);
    assert_eq!(eibi_lang("TU"), "tr");
    assert!(parse_eibi("").is_empty());
    assert!(parse_eibi(";;;;;;;\n\u{0}\u{ffff};;;;;;\nx9420;;;;;;;\n-5;;;;;;\n").is_empty());
}

#[test]
fn guesses_from_schedule_and_language() {
    let mut id = SwIdent::default();
    id.add_schedule(parse_eibi(EIBI));
    assert_eq!(id.schedule_size(), 4);
    // 9420 kHz on a Tuesday at 23:30 and at 01:00 (past midnight): Voice of Greece; Saturday: not on the air
    let mut inp = IdentInput {
        khz: 9421.0,
        utc_minute: 23 * 60 + 30,
        weekday_mon0: 1,
        ..Default::default()
    };
    let g = id.guess(&inp);
    assert_eq!(g.len(), 1, "{g:?}");
    assert_eq!(g[0].station, "Voice of Greece");
    assert!((g[0].score - 0.6).abs() < 1e-6 && g[0].why == "schedule");
    inp.utc_minute = 60;
    assert_eq!(id.guess(&inp).len(), 1);
    inp.weekday_mon0 = 5;
    assert!(id.guess(&inp).is_empty());
    // 12:30 on a Monday: CRI (9420.5) on the air too; English raises it, the other is lowered
    inp.weekday_mon0 = 0;
    inp.utc_minute = 12 * 60 + 30;
    inp.language = "en".into();
    inp.language_prob = 0.9;
    let g = id.guess(&inp);
    assert_eq!(g[0].station, "China Radio International");
    assert!((g[0].score - 0.9).abs() < 1e-6, "{g:?}");
    // 3 kHz away: nothing from the schedule, the language alone
    inp.khz = 9417.0;
    let g = id.guess(&inp);
    assert_eq!(g.len(), 1);
    assert_eq!(g[0].station, "broadcast in en");
    assert_eq!(band_at(9420.0).map(|b| b.name), Some("31 m"));
    assert!(band_at(10_000.0).is_none());
}

fn melody(rate: usize, secs: f64, notes: &[f64], note_len: f64, seed: u64) -> Vec<f32> {
    let mut rng = crate::common::Rng::new(seed);
    let mut ph = 0.0f64;
    (0..(secs * rate as f64) as usize)
        .map(|i| {
            let t = i as f64 / rate as f64;
            let f = notes[((t / note_len) as usize) % notes.len()];
            ph += std::f64::consts::TAU * f / rate as f64;
            (0.3 * ph.sin() + 0.05 * rng.gauss()) as f32
        })
        .collect()
}

#[test]
fn interval_signal_found_and_matched() {
    let rate = 12_000;
    let tune = [523.25, 659.25, 783.99, 659.25, 587.33, 698.46, 880.0, 440.0];
    let mut d = IntervalDetector::new(rate);
    // a loop of 4.096 s: a whole number of analysis hops (the C++ detector measures in hops)
    let x = melody(rate, 40.0, &tune, 0.512, 1);
    for c in x.chunks(1000) {
        d.push(c);
    }
    assert!(d.repeating(), "strength {}", d.strength());
    assert!(
        (d.period_sec() - 4.096).abs() < 0.4,
        "period {}",
        d.period_sec()
    );
    let p1 = d.fingerprint();
    assert!(!p1.is_empty());
    // the same melody heard another time (started elsewhere in the loop): matches; another melody does not
    let mut d2 = IntervalDetector::new(rate);
    d2.push(&melody(rate, 41.3, &tune, 0.512, 2)[15_600..]);
    let p2 = d2.fingerprint();
    assert!(
        IntervalDetector::matches(&p1, &p2) >= 0.75,
        "{}",
        IntervalDetector::matches(&p1, &p2)
    );
    let mut id = SwIdent::default();
    id.teach_interval("Test melody", p1.clone());
    let g = id.guess(&IdentInput {
        khz: 1.0,
        interval_signal: true,
        interval_print: p2,
        ..Default::default()
    });
    assert_eq!(g.first().map(|g| g.station.as_str()), Some("Test melody"));
    // noise does not repeat
    let mut n = IntervalDetector::new(rate);
    let mut rng = crate::common::Rng::new(9);
    let x: Vec<f32> = (0..rate * 40).map(|_| rng.gauss() as f32).collect();
    n.push(&x);
    assert!(!n.repeating(), "noise strength {}", n.strength());
    assert!(n.fingerprint().is_empty());
    assert_eq!(IntervalDetector::matches(&[], &p1), 0.0);
    n.push(&[f32::NAN; 20_000]);
}
