// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
pub(super) fn receiver_worker_thread() {
    let mut rx = WsjtRx::new(ModeId("ft2")).with_clock(SlotClock::StreamStart(T0));
    rx.set_param("mirrored", "false").unwrap_or_default();
    let x = baseband(Mode::Ft2, 3.75 + 1.5, -3.0, 2);
    let mut o = RxOutput::default();
    for c in x.chunks(1000) {
        rx.process(c, &mut o);
    }
    assert!(rx.wait_idle(Duration::from_secs(30)));
    rx.process(&[], &mut o);
    let got: BTreeSet<String> = o
        .decodes
        .iter()
        .filter_map(|d| {
            d.fields
                .iter()
                .find(|(k, _)| k == "message")
                .map(|(_, v)| v.clone())
        })
        .collect();
    assert!(got.contains("CQ K1ABC FN42"), "{got:?}");
    assert_eq!(o.tables.len(), 1);
    assert_eq!(o.tables[0].rows.len(), rx.stations().len());
}

#[test]
pub(super) fn receiver_settings() {
    for def in crate::MODES {
        let mut rx = WsjtRx::new(def.info.id);
        for p in rx.params() {
            assert!(
                rx.set_param(&p.key, &p.value).is_ok(),
                "{} {}",
                def.info.id.as_str(),
                p.key
            );
            assert!(rx.set_param(&p.key, "nonsense").is_err());
        }
        assert!(rx.set_param("nope", "1").is_err());
    }
    let mut rx = WsjtRx::new(ModeId("fst4"));
    assert!(rx.set_param("variant", "FST4W").is_ok());
    assert!(
        rx.params()
            .iter()
            .any(|p| p.key == "period" && p.value == "120")
    );
    assert!(rx.set_param("period", "15").is_err());
    assert!(rx.set_param("period", "300").is_ok());
    let mut rx = WsjtRx::new(ModeId("q65"));
    assert!(rx.set_param("submode", "E").is_ok() && rx.set_param("period", "30").is_ok());
    assert!(
        rx.status().text.starts_with("Q65-30E"),
        "{}",
        rx.status().text
    );
}

// ---------------------------------------------------------------- bad input

#[test]
pub(super) fn bad_input_never_panics() {
    let mut nz = Noise::new(99);
    let rnd: Vec<Complex32> = (0..(20.0 * AUDIO_RATE) as usize)
        .map(|_| Complex32::new(nz.gauss() as f32, nz.gauss() as f32))
        .collect();
    let mut nan = rnd.clone();
    for (i, v) in nan.iter_mut().enumerate() {
        if i % 7 == 0 {
            *v = Complex32::new(f32::NAN, f32::INFINITY);
        }
        if i % 11 == 0 {
            *v = Complex32::new(1e30, -1e30);
        }
    }
    let mut o = RxOutput::default();
    for def in crate::MODES {
        let mut rx = (def.receiver)();
        rx.process(&[], &mut o);
        rx.process(&nan[..5000], &mut o);
        rx.reset();
        let _ = rx.status();
    }
    // whole slots of junk through the decoders of the short modes
    for id in ["ft8", "ft4", "ft2", "msk144"] {
        let mut rx = WsjtRx::new(ModeId(id))
            .with_clock(SlotClock::StreamStart(T0))
            .inline();
        for x in [&rnd, &nan] {
            rx.process(x, &mut o);
            rx.reset();
        }
    }
    assert!(o.decodes.is_empty(), "{:?}", o.decodes);
    // and every slot decoder on random audio (a minute: the 60 s modes; the 2 min ones are covered by the others' code)
    for mode in [
        Mode::Wspr,
        Mode::Jt65,
        Mode::Jt9,
        Mode::Jt4,
        Mode::Q65,
        Mode::Fst4,
        Mode::Fst4w,
    ] {
        let x: Vec<f32> = (0..(62.0 * AUDIO_RATE) as usize)
            .map(|_| nz.gauss() as f32)
            .collect();
        let d = decode_slot(&Slot::new(mode, x, -1.0), &mut DecState::default());
        assert!(d.is_empty(), "{mode:?}: {d:?}");
        let d = decode_slot(&Slot::new(mode, Vec::new(), 0.0), &mut DecState::default());
        assert!(d.is_empty());
        let d = decode_slot(
            &Slot::new(mode, vec![0.0; 100], f64::NAN),
            &mut DecState::default(),
        );
        assert!(d.is_empty());
    }
}

#[test]
pub(super) fn mode_defs() {
    let ids: Vec<&str> = crate::MODES.iter().map(|d| d.info.id.as_str()).collect();
    assert_eq!(
        ids,
        [
            "ft8", "ft4", "ft2", "wspr", "jt65", "jt9", "q65", "fst4", "msk144", "jt4"
        ]
    );
    for d in crate::MODES {
        let i = &d.info;
        assert_eq!(i.group, "Amateur - Weak Signal");
        assert!(i.source_rate >= i.sample_rate && i.sample_rate == AUDIO_RATE);
        assert!((i.band_center - i.bandwidth / 2.0).abs() < 1e-9);
        assert_eq!((d.receiver)().mode(), i.id);
        let g = d.generator.expect("generator");
        let mut gen_ = g();
        let mut v = vec![Complex32::default(); 48_000];
        gen_.generate(&mut v);
        assert!(v.iter().all(|c| c.re.is_finite() && c.im.is_finite()));
    }
}

#[test]
pub(super) fn mode_def_generator_with_system_aligned_clock() {
    // the registry's FT8 generator starts where the system clock is in the slot; a receiver whose injected clock runs
    // from the same moment with the samples decodes it
    let def = &crate::MODES[0];
    let t_start = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0);
    let mut g = (def.generator.expect("generator"))();
    let fed = Arc::new(AtomicU64::new(0));
    let f2 = fed.clone();
    let clock = SlotClock::Func(Arc::new(move || {
        t_start + f2.load(Ordering::Relaxed) as f64 / AUDIO_RATE
    }));
    let mut rx = WsjtRx::new(def.info.id).with_clock(clock).inline();
    rx.set_param("mirrored", "false").unwrap_or_default();
    let mut v = vec![Complex32::default(); 1200];
    let mut o = RxOutput::default();
    let mut got = BTreeSet::new();
    for _ in 0..((33.0 * AUDIO_RATE) as usize / v.len()) {
        g.generate(&mut v);
        fed.fetch_add(v.len() as u64, Ordering::Relaxed);
        rx.process(&v, &mut o);
        for d in o.decodes.drain(..) {
            got.insert(
                d.fields
                    .iter()
                    .find(|(k, _)| k == "message")
                    .map(|(_, v)| v.clone())
                    .unwrap_or_default(),
            );
        }
    }
    assert!(got.contains("CQ K1ABC FN42"), "{got:?}");
}
