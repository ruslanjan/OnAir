// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests on the air: clean links, impairments, noise and robustness.

use super::*;

#[test]
fn clean_links_named() {
    let a = Air {
        cn0: 75.0,
        ..Default::default()
    };
    let mbt = modbus_traffic(8);
    let dnp = dnp_traffic();
    let mut inv = Phy::fsk(1, 9600.0, 3000.0);
    inv.invert = true;
    let cases = [
        (Phy::afsk(true), Fm::N1, false, "Bell 202 AFSK 1200 Bd, 8N1"),
        (Phy::afsk(true), Fm::E1, false, "Bell 202 AFSK 1200 Bd, 8E1"),
        (Phy::afsk(true), Fm::O1, true, "Bell 202 AFSK 1200 Bd, 8O1"),
        (Phy::afsk(false), Fm::E1, false, "V.23 AFSK 1200 Bd, 8E1"),
        (
            Phy::fsk(1, 4800.0, 2000.0),
            Fm::O1,
            false,
            "2-FSK 4800 bit/s, 8O1",
        ),
        (
            Phy::fsk(1, 9600.0, 3000.0),
            Fm::N1,
            true,
            "2-FSK 9600 bit/s, 8N1",
        ),
        (
            Phy::fsk(1, 19200.0, 4800.0),
            Fm::E1,
            false,
            "2-FSK 19200 bit/s, 8E1",
        ),
        (
            Phy::fsk(2, 4800.0, 1800.0),
            Fm::N1,
            false,
            "4-FSK 4800 bit/s (2400 symbols/s), 8N1",
        ),
        (
            Phy::fsk(2, 9600.0, 2400.0),
            Fm::E1,
            true,
            "4-FSK 9600 bit/s (4800 symbols/s), 8E1",
        ),
        (
            Phy::fsk(2, 19200.0, 4000.0),
            Fm::N1,
            false,
            "4-FSK 19200 bit/s (9600 symbols/s), 8N1",
        ),
        (
            Phy::fsk(1, 9600.0, 3000.0),
            Fm::HdlcNrzi,
            true,
            "2-FSK 9600 bit/s, HDLC NRZI",
        ),
        (
            Phy::fsk(2, 9600.0, 2400.0),
            Fm::Hdlc,
            false,
            "4-FSK 9600 bit/s (4800 symbols/s), HDLC",
        ),
        (inv, Fm::N1, false, "2-FSK 9600 bit/s, 8N1, inverted"),
    ];
    for (p, fm, use_dnp, expect) in cases {
        let frames = if use_dnp { &dnp } else { &mbt };
        let (s, o) = air(&p, &a, fm, frames);
        assert!(
            s.got == s.sent && s.wrong == 0 && s.crc_bad == 0,
            "{expect}: {s:?}"
        );
        assert_eq!(s.link, expect);
        assert_eq!(s.unknown, 0, "{expect}");
        let phy = fact(&o, "link");
        if p.kind == 0 {
            let (mk, sp) = (number_after(&phy, "tones "), number_after(&phy, " / "));
            assert!(
                (mk - p.mark_hz).abs() < 60.0 && (sp - p.space_hz).abs() < 60.0,
                "{phy}"
            );
            assert!(
                (number_after(&phy, "deviation about ") - p.fm_dev_hz / 1000.0).abs() < 0.6,
                "{phy}"
            );
        } else {
            let dv = number_after(
                &phy,
                if p.kind == 2 {
                    "deviation (outer) "
                } else {
                    "deviation "
                },
            );
            assert!((dv * 1000.0 - p.dev_hz).abs() < 0.2 * p.dev_hz, "{phy}");
        }
    }
}

#[test]
fn impairments() {
    let mbt = modbus_traffic(6);
    for (p, fm) in [
        (Phy::afsk(true), Fm::E1),
        (Phy::fsk(1, 9600.0, 3000.0), Fm::N1),
        (Phy::fsk(2, 19200.0, 4000.0), Fm::N1),
    ] {
        let base = Air {
            cn0: 70.0,
            ..Default::default()
        };
        let mut is: Vec<(&str, Air, Phy)> = vec![
            (
                "offset +1500",
                Air {
                    offset: 1500.0,
                    ..base
                },
                p,
            ),
            (
                "offset -1500",
                Air {
                    offset: -1500.0,
                    ..base
                },
                p,
            ),
            (
                "drift",
                Air {
                    offset: -600.0,
                    drift: 400.0,
                    ..base
                },
                p,
            ),
            ("level x0.001", Air { amp: 0.001, ..base }, p),
            ("level x30", Air { amp: 30.0, ..base }, p),
            (
                "clock +300 ppm",
                Air {
                    clock_ppm: 300.0,
                    ..base
                },
                p,
            ),
            (
                "clock -300 ppm",
                Air {
                    clock_ppm: -300.0,
                    ..base
                },
                p,
            ),
            (
                "192 ksps",
                Air {
                    fs: 192_000.0,
                    ..base
                },
                p,
            ),
            (
                "continuous carrier",
                Air {
                    continuous: true,
                    ..base
                },
                p,
            ),
        ];
        let mut lo = p;
        let mut hi = p;
        if p.kind == 0 {
            lo.fm_dev_hz *= 0.6;
            hi.fm_dev_hz *= 1.5;
            is.push((
                "twist -6",
                base,
                Phy {
                    twist_db: -6.0,
                    ..p
                },
            ));
            is.push(("twist +6", base, Phy { twist_db: 6.0, ..p }));
        } else {
            lo.dev_hz *= 0.7;
            hi.dev_hz *= 1.3;
        }
        is.push(("deviation low", base, lo));
        is.push(("deviation high", base, hi));
        for (what, a, q) in is {
            let (x, _) = render(&q, &a, &bursts(&mbt, fm, 0.04), 0.25, 1.4);
            let mut rx = Box::new(X40Rx::new(ID, Kind::Decoder, a.fs, Box::new(Scada::new())));
            let s = score(&run(rx.as_mut(), &x, 4096), &mbt);
            assert!(s.got == s.sent && s.wrong == 0, "{} {what}: {s:?}", q.kind);
        }
    }
}

#[test]
fn noise_thresholds() {
    // at least 9 of 10 frames at these C/N0 (dB-Hz), never a wrong frame
    let mbt = modbus_traffic(10);
    for (p, cn0) in [
        (Phy::afsk(true), 56.0),
        (Phy::fsk(1, 4800.0, 2000.0), 56.0),
        (Phy::fsk(1, 9600.0, 3000.0), 59.0),
        (Phy::fsk(1, 19200.0, 4800.0), 62.0),
        (Phy::fsk(2, 4800.0, 1800.0), 62.0),
        (Phy::fsk(2, 9600.0, 2400.0), 67.0),
        (Phy::fsk(2, 19200.0, 4000.0), 70.0),
    ] {
        let fm = if p.kind == 0 { Fm::E1 } else { Fm::N1 };
        let (s, _) = air(
            &p,
            &Air {
                cn0,
                seed: 99,
                ..Default::default()
            },
            fm,
            &mbt,
        );
        assert!(
            s.got >= 9 && s.wrong == 0,
            "{} {}: {s:?}",
            p.kind,
            p.bit_rate
        );
        let (s, _) = air(
            &p,
            &Air {
                cn0: cn0 - 9.0,
                seed: 7,
                ..Default::default()
            },
            fm,
            &mbt,
        );
        assert_eq!(s.wrong, 0, "{} {}: {s:?}", p.kind, p.bit_rate);
    }
}

#[test]
fn false_unknown_damaged_pairing() {
    let p = Phy::fsk(1, 9600.0, 3000.0);
    let (x, _) = render(
        &p,
        &Air {
            cn0: 50.0,
            ..Default::default()
        },
        &[],
        4.0,
        0.1,
    );
    assert!(run(receiver().as_mut(), &x, 4096).decodes.is_empty());
    let (x, _) = render(
        &p,
        &Air {
            cn0: 70.0,
            continuous: true,
            ..Default::default()
        },
        &[],
        4.0,
        0.1,
    );
    assert!(run(receiver().as_mut(), &x, 4096).decodes.is_empty());

    let mut r = Rng::new(11);
    let junk: Vec<u8> = (0..40).map(|_| r.next_u64() as u8).collect();
    let (s, o) = air(
        &p,
        &Air {
            cn0: 72.0,
            ..Default::default()
        },
        Fm::N1,
        &[junk],
    );
    assert!(s.got == 0 && s.wrong == 0 && s.unknown == 1, "{s:?}");
    let m = got(&o)
        .into_iter()
        .find(|m| m.proto == "not recognised")
        .unwrap();
    assert!(m.raw.len() >= 40 && m.crc.is_empty());
    let bits: Vec<u8> = (0..600).map(|_| (r.next_u64() & 1) as u8).collect();
    let (x, _) = render(
        &Phy::fsk(2, 9600.0, 2400.0),
        &Air {
            cn0: 72.0,
            ..Default::default()
        },
        &[(bits, 0.04)],
        0.25,
        1.4,
    );
    let s = score(&run(receiver().as_mut(), &x, 4096), &[]);
    assert!(s.unknown == 1 && s.wrong == 0, "{s:?}");

    let mut bad = mb_read_req(5, 3, 10, 2);
    bad[7] ^= 0x10;
    let dbad = dnp_link(0x44, 10, 1, &[0x33; 20], 0);
    let (_, o) = air(
        &Phy::afsk(true),
        &Air {
            cn0: 72.0,
            ..Default::default()
        },
        Fm::N1,
        &[bad, dbad],
    );
    let g = got(&o);
    assert_eq!(
        g.iter()
            .filter(|m| m.crc == "failed" && m.proto == "Modbus RTU")
            .count(),
        1
    );
    assert_eq!(
        g.iter()
            .filter(|m| m.crc == "failed" && m.proto == "DNP3")
            .count(),
        1
    );

    // pairing through the air: response time against the generator's timing
    let mbt = modbus_traffic(8);
    let (x, ends) = render(
        &p,
        &Air {
            cn0: 70.0,
            ..Default::default()
        },
        &bursts(&mbt, Fm::N1, 0.05),
        0.25,
        1.4,
    );
    let o = run(receiver().as_mut(), &x, 4096);
    let (mut paired, mut worst) = (0, 0f64);
    for m in got(&o) {
        if m.dir != "response" || !m.pair {
            continue;
        }
        paired += 1;
        if let Some(k) = mbt.iter().position(|f| *f == m.raw).filter(|&k| k > 0) {
            worst = worst.max((m.rtt - (ends[k] - ends[k - 1]) * 1000.0).abs());
        }
    }
    assert!(paired == 4 && worst < 15.0, "{paired} {worst}");
    let d = fact(&o, "Modbus 1");
    assert!(d.contains("2 polls, 2 replies"), "{d}");
    assert!(
        d.contains("40101 (holding register 100) = 0 (0x0000)")
            && d.contains("40103 (holding register 102) = 31420 (0x7ABC)"),
        "{d}"
    );
}

#[test]
fn blocks_and_robustness() {
    let mut g = generator();
    let x = gen_samples(g.as_mut(), (RATE * 3.5) as usize);
    let s = |o: &RxOutput| {
        o.decodes
            .iter()
            .map(|d| d.summary.clone())
            .collect::<Vec<_>>()
    };
    let a = run(receiver().as_mut(), &x, 1);
    let b = run(receiver().as_mut(), &x, 37);
    let c = run(receiver().as_mut(), &x, 4096);
    assert!(a.decodes.len() >= 4, "{}", a.decodes.len());
    assert_eq!(s(&a), s(&b));
    assert_eq!(s(&a), s(&c));
    robustness(receiver(), RATE);
    let mut rx = X40Rx::new(ID, Kind::Decoder, 100_000.0, Box::new(Scada::new()));
    let mut o = RxOutput::default();
    rusty_air_sdr_core::Receiver::process(&mut rx, &x[..1000], &mut o);
}
