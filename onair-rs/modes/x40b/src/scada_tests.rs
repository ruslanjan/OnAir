// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the SCADA mode (port of `tests/x40/test_x40_scada.cpp`).

use super::*;
use crate::common::testutil::*;
use onair_core::RxOutput;

fn frame(t: f64, b: &[u8], proto: Proto, ok: bool) -> Frame {
    Frame {
        time_sec: t,
        bytes: b.to_vec(),
        proto: Some(proto),
        crc_ok: ok,
        link: "test".into(),
        ..Default::default()
    }
}
fn dev(t: &Tracker, proto: Proto, addr: i32) -> Option<Device> {
    t.devices()
        .into_iter()
        .find(|d| d.proto == proto && d.addr == addr)
}
fn point(t: &Tracker, proto: Proto, addr: i32, table: i32, idx: i32) -> String {
    dev(t, proto, addr).map_or("?".into(), |d| d.point(table, idx))
}
fn last(t: &Tracker) -> Message {
    t.messages().back().cloned().unwrap_or_default()
}

#[test]
fn crcs_and_finder() {
    let chk = b"123456789";
    assert_eq!(crc_modbus(chk), 0x4B37);
    assert_eq!(crc_dnp(chk), 0xEA82);
    assert_eq!(crc_hdlc(chk), 0x906E);
    assert_eq!(crc_long(chk, 0x8005, 0xFFFF, 0), 0x4B37);
    assert_eq!(crc_long(chk, 0x3D65, 0, 0xFFFF), 0xEA82);
    assert_eq!(crc_long(chk, 0x1021, 0xFFFF, 0xFFFF), 0x906E);
    assert_eq!(mb_read_req(1, 3, 0, 10), [1, 3, 0, 0, 0, 10, 0xC5, 0xCD]);

    let (a, b) = (
        mb_read_req(17, 3, 107, 3),
        mb_reg_resp(17, 3, &[0x022B, 0, 0x64]),
    );
    let d = dnp_link(0xC9, 10, 1, &[], -1);
    let mut burst = vec![0x13, 0x77];
    burst.extend(&a);
    burst.extend(&d);
    burst.push(0x55);
    burst.extend(&b);
    burst.push(0xFF);
    let fs = find_frames(&burst);
    assert_eq!(fs.len(), 3);
    assert!(fs[0].proto == Proto::Modbus && fs[0].start == 2 && fs[0].len == 8);
    assert!(fs[1].proto == Proto::Dnp3 && fs[1].len == 10);
    assert!(fs[2].proto == Proto::Modbus && fs[2].len == b.len() && fs[2].crc_ok);
    let mut bad = mb_read_req(5, 4, 0, 2);
    bad[7] ^= 0x40;
    let fs = find_frames(&bad);
    assert!(fs.len() == 1 && !fs[0].crc_ok && fs[0].proto == Proto::Modbus);
    let fs = find_frames(&dnp_link(0x44, 10, 1, &[0x11; 20], 1));
    assert!(fs.len() == 1 && fs[0].proto == Proto::Dnp3 && !fs[0].crc_ok && fs[0].bad_block == 1);
    // a function this reader does not know counts only as a whole burst
    let odd = mb(9, 0x41, &[1, 2, 3], false);
    let fs = find_frames(&odd);
    assert!(fs.len() == 1 && fs[0].crc_ok && fs[0].len == odd.len());
    let mut odd_in = vec![0, 0];
    odd_in.extend(&odd);
    assert!(find_frames(&odd_in).is_empty());
    let mut r = Rng::new(5);
    let rnd: Vec<u8> = (0..3000).map(|_| r.next_u64() as u8).collect();
    assert!(find_frames(&rnd).len() <= 1);
    for n in 0..12 {
        let _ = find_frames(&rnd[..n]);
    }
}

#[test]
fn modbus_tracker() {
    let mut t = Tracker::new();
    t.add(&frame(
        1.00,
        &mb_read_req(17, 3, 107, 3),
        Proto::Modbus,
        true,
    ));
    t.add(&frame(
        1.08,
        &mb_reg_resp(17, 3, &[555, 0, 100]),
        Proto::Modbus,
        true,
    ));
    let (q, r) = (t.messages()[0].clone(), last(&t));
    assert!(
        q.dir == 1
            && q.from == "master"
            && q.to == "slave 17"
            && q.func == "read holding registers"
    );
    assert!(
        q.summary.contains("40108 (holding register 107)"),
        "{}",
        q.summary
    );
    assert!(
        r.dir == 2
            && r.pair == q.id
            && t.messages()[0].pair == r.id
            && (r.rtt_ms - 80.0).abs() < 1.0
    );
    assert!(r.summary.contains("555, 0, 100"));
    assert_eq!(point(&t, Proto::Modbus, 17, 4, 108), "0 (0x0000)");
    assert_eq!(point(&t, Proto::Modbus, 17, 4, 109), "100 (0x0064)");
    t.add(&frame(
        2.0,
        &mb_read_req(5, 4, 9000, 2),
        Proto::Modbus,
        true,
    ));
    t.add(&frame(2.05, &mb(5, 0x84, &[2], false), Proto::Modbus, true));
    assert!(
        last(&t).func == "exception"
            && last(&t).summary.contains("illegal data address")
            && last(&t).pair != 0
    );
    let wc = mb(2, 5, &[0x00, 0xAC, 0xFF, 0x00], false);
    t.add(&frame(3.0, &wc, Proto::Modbus, true));
    t.add(&frame(3.03, &wc, Proto::Modbus, true));
    let n = t.messages().len();
    assert!(t.messages()[n - 2].dir == 1 && last(&t).dir == 2 && last(&t).pair != 0);
    assert!(
        last(&t).summary.contains("00173 (coil 172) = ON"),
        "{}",
        last(&t).summary
    );
    t.add(&frame(
        4.0,
        &mb(2, 16, &[0, 1, 0, 2, 4, 0, 0x0A, 1, 2], false),
        Proto::Modbus,
        true,
    ));
    t.add(&frame(
        4.04,
        &mb(2, 16, &[0, 1, 0, 2], false),
        Proto::Modbus,
        true,
    ));
    assert!(last(&t).dir == 2 && last(&t).pair != 0);
    assert_eq!(point(&t, Proto::Modbus, 2, 4, 2), "258 (0x0102, written)");
    let dg = mb(3, 8, &[0, 0, 0xA5, 0x37], false);
    t.add(&frame(5.0, &dg, Proto::Modbus, true));
    t.add(&frame(5.02, &dg, Proto::Modbus, true));
    assert!(last(&t).func == "diagnostics" && last(&t).pair != 0);
    t.add(&frame(6.0, &mb_read_req(4, 1, 20, 19), Proto::Modbus, true));
    t.add(&frame(
        6.05,
        &mb(4, 1, &[3, 0xCD, 0x6B, 0x05], false),
        Proto::Modbus,
        true,
    ));
    assert!(last(&t).dir == 2);
    assert_eq!(point(&t, Proto::Modbus, 4, 0, 20), "ON");
    assert_eq!(point(&t, Proto::Modbus, 4, 0, 21), "OFF");
    t.add(&frame(7.0, &mb_read_req(7, 3, 0, 1), Proto::Modbus, true));
    t.add(&frame(8.0, &mb_read_req(7, 3, 0, 1), Proto::Modbus, true));
    let d7 = dev(&t, Proto::Modbus, 7).unwrap();
    assert!(d7.unanswered == 1 && d7.polls == 2);
    let mut bad = mb_read_req(9, 3, 0, 1);
    bad[3] ^= 1;
    t.add(&frame(9.0, &bad, Proto::Modbus, false));
    assert!(last(&t).crc == 0 && last(&t).summary.contains("CRC failed"));
    assert!(t.counts.crc_bad == 1 && t.counts.modbus >= 14);
    assert_eq!(dev(&t, Proto::Modbus, -1).unwrap().role, "master");
}

fn le32b(v: u32) -> [u8; 4] {
    v.to_le_bytes()
}

/// DNP3 traffic between master 1 and outstation 10 (link frames, in time order).
fn dnp_traffic() -> Vec<Vec<u8>> {
    let mut v = vec![
        dnp_link(0xC9, 10, 1, &[], -1),
        dnp_link(0x0B, 1, 10, &[], -1),
    ];
    v.extend(dnp_app(
        true,
        10,
        1,
        &[
            0xC0, 0x01, 60, 2, 0x06, 60, 3, 0x06, 60, 4, 0x06, 60, 1, 0x06,
        ],
        0,
    ));
    let mut rsp = vec![0xC0, 0x81, 0x90, 0x00, 30, 1, 0x00, 0, 3];
    for i in 0..4i32 {
        rsp.push(1);
        rsp.extend(le32b((1000 * i - 1500) as u32));
    }
    rsp.extend([1, 2, 0x00, 0, 7]);
    for i in 0..8 {
        rsp.push(if i % 3 == 0 { 0x81 } else { 0x01 });
    }
    v.extend(dnp_app(false, 1, 10, &rsp, 0));
    let mut ts = vec![0xC1, 0x02, 50, 1, 0x07, 1];
    let ms: u64 = 1_794_571_200_123; // 2026-11-13 12:00:00.123 UTC
    ts.extend((0..6).map(|i| (ms >> (8 * i)) as u8));
    v.extend(dnp_app(true, 10, 1, &ts, 1));
    v.extend(dnp_app(false, 1, 10, &[0xC1, 0x81, 0, 0], 1));
    v.extend(dnp_app(true, 10, 1, &[0xC2, 0x01, 60, 2, 0x06], 2));
    let mut ev = vec![0xE2, 0x81, 0x02, 0x00, 32, 1, 0x28, 1, 0, 2, 0, 0x01];
    ev.extend(le32b(4242));
    v.extend(dnp_app(false, 1, 10, &ev, 2));
    v.extend(dnp_app(true, 10, 1, &[0xC2, 0x00], 3));
    v.extend(dnp_app(
        false,
        1,
        10,
        &[0xF3, 0x82, 0, 0, 2, 1, 0x28, 1, 0, 5, 0, 0x81],
        3,
    ));
    v.extend(dnp_app(true, 10, 1, &[0xD3, 0x00], 4));
    v.extend(dnp_app(true, 10, 1, &[0xC4, 0x01, 30, 5, 0x06], 5));
    let mut br = vec![0xC4, 0x81, 0, 0, 30, 5, 0x01, 100, 0, 160, 0];
    for i in 0..=60 {
        br.push(1);
        br.extend(le32b((0.5f32 * i as f32).to_bits()));
    }
    v.extend(dnp_app(false, 1, 10, &br, 4));
    v.extend(dnp_app(
        true,
        10,
        1,
        &[
            0xC5, 0x20, 120, 1, 0x5B, 1, 8, 0, 0xDE, 0xAD, 0xBE, 0xEF, 1, 2, 3, 4,
        ],
        6,
    ));
    v
}

#[test]
fn dnp_tracker() {
    let mut t = Tracker::new();
    let v = dnp_traffic();
    for (i, b) in v.iter().enumerate() {
        t.add(&frame(1.0 + 0.1 * i as f64, b, Proto::Dnp3, true));
    }
    let ms: Vec<Message> = t.messages().iter().cloned().collect();
    assert_eq!(ms.len(), v.len());
    assert!(
        ms[0].func == "request link status"
            && ms[1].func == "link status"
            && ms[1].pair == ms[0].id
    );
    assert!(ms[0].from == "master 1" && ms[0].to == "outstation 10");
    assert!(
        ms[2].func == "read" && ms[2].summary.contains("integrity poll"),
        "{}",
        ms[2].summary
    );
    assert!(ms[3].func == "response" && ms[3].pair == ms[2].id);
    assert!(
        ms[3].summary.contains("device restart") && ms[3].summary.contains("need time"),
        "{}",
        ms[3].summary
    );
    let p = |tb, i| point(&t, Proto::Dnp3, 10, tb, i);
    assert_eq!(dev(&t, Proto::Dnp3, 10).unwrap().role, "outstation");
    assert_eq!(
        (p(14, 3), p(14, 0), p(10, 3), p(10, 4)),
        ("1500".into(), "-1500".into(), "1".into(), "0".into())
    );
    assert_eq!(dev(&t, Proto::Dnp3, 1).unwrap().role, "master");
    assert!(
        ms[4].func == "write" && ms[4].summary.contains("time sync"),
        "{}",
        ms[4].summary
    );
    assert!(
        ms[4].summary.contains("2026-11-13 12:00:00.123"),
        "{}",
        ms[4].summary
    );
    assert_eq!(ms[5].pair, ms[4].id);
    assert!(
        ms[6].summary.contains("class poll (class 1)"),
        "{}",
        ms[6].summary
    );
    assert!(
        ms[7].pair == ms[6].id && ms[7].summary.contains("confirm requested") && p(14, 2) == "4242"
    );
    assert!(ms[8].func == "confirm" && ms[8].pair == ms[7].id);
    assert!(ms[9].func == "unsolicited response" && ms[9].dir == 3 && ms[10].pair == ms[9].id);
    assert!(
        ms[12].func == "transport segment" && ms[13].func == "response" && ms[13].pair == ms[11].id
    );
    assert_eq!(p(14, 160), "30");
    assert!(ms[14].encrypted && ms[14].summary.contains("not decoded"));
    assert_eq!(t.counts.encrypted, 1);
    t.add(&frame(
        20.0,
        &dnp_link(0x44, 10, 1, &[0x11; 20], 1),
        Proto::Dnp3,
        false,
    ));
    assert!(last(&t).crc == 0 && last(&t).summary.contains("CRC failed"));
    t.add(&frame(
        21.0,
        &dnp_link(0xC4, 10, 1, &[0x83, 1, 2, 3], -1),
        Proto::Dnp3,
        true,
    ));
    assert!(last(&t).summary.contains("without its first segment"));
    // a truncated or random frame never panics
    let mut r = Rng::new(3);
    for n in 0..300 {
        let mut b: Vec<u8> = (0..(n % 60)).map(|_| r.next_u64() as u8).collect();
        if b.len() >= 2 {
            b[0] = 5;
            b[1] = 0x64;
        }
        t.add(&frame(30.0, &b, Proto::Dnp3, n % 2 == 0));
        t.add(&frame(30.0, &b, Proto::Modbus, n % 3 == 0));
    }
}

// ------------------------------------------------------------------ through the air

struct Got {
    raw: Vec<u8>,
    crc: String,
    proto: String,
    link: String,
    dir: String,
    pair: bool,
    rtt: f64,
}

fn got(o: &RxOutput) -> Vec<Got> {
    o.decodes
        .iter()
        .map(|d| {
            let f = |k: &str| {
                d.fields
                    .iter()
                    .find(|x| x.0 == k)
                    .map(|x| x.1.clone())
                    .unwrap_or_default()
            };
            let h = f("raw_hex");
            Got {
                raw: h
                    .split(' ')
                    .filter_map(|x| u8::from_str_radix(x, 16).ok())
                    .collect(),
                crc: f("crc"),
                proto: f("protocol"),
                link: f("link"),
                dir: f("direction"),
                pair: !f("pair_id").is_empty(),
                rtt: f("response_ms").parse().unwrap_or(-1.0),
            }
        })
        .collect()
}

#[derive(Default, Debug)]
struct Score {
    sent: usize,
    got: usize,
    wrong: usize,
    unknown: usize,
    crc_bad: usize,
    link: String,
}

fn score(o: &RxOutput, sent: &[Vec<u8>]) -> Score {
    let mut s = Score {
        sent: sent.len(),
        ..Default::default()
    };
    let mut used = vec![false; sent.len()];
    for m in got(o) {
        if m.proto == "not recognised" {
            s.unknown += 1;
            continue;
        }
        if m.crc == "failed" {
            s.crc_bad += 1;
            continue;
        }
        match (0..sent.len()).find(|&i| !used[i] && sent[i] == m.raw) {
            Some(i) => {
                used[i] = true;
                s.got += 1;
                s.link = m.link;
            }
            None => s.wrong += 1,
        }
    }
    s
}

#[derive(Clone, Copy, PartialEq)]
enum Fm {
    N1,
    E1,
    O1,
    Hdlc,
    HdlcNrzi,
}

fn bursts(frames: &[Vec<u8>], fm: Fm, gap: f64) -> Vec<(Vec<u8>, f64)> {
    frames
        .iter()
        .map(|f| {
            let b = match fm {
                Fm::Hdlc => hdlc_bits(f, false),
                Fm::HdlcNrzi => hdlc_bits(f, true),
                Fm::N1 => uart_bits(f, 0),
                Fm::E1 => uart_bits(f, 1),
                Fm::O1 => uart_bits(f, 2),
            };
            (b, gap)
        })
        .collect()
}

fn air(p: &Phy, a: &Air, fm: Fm, frames: &[Vec<u8>]) -> (Score, RxOutput) {
    let (x, _) = render(p, a, &bursts(frames, fm, 0.04), 0.25, 1.4);
    let o = run(receiver().as_mut(), &x, 4096);
    (score(&o, frames), o)
}

fn number_after(s: &str, key: &str) -> f64 {
    s.find(key)
        .map(|k| {
            let t: String = s[k + key.len()..]
                .chars()
                .take_while(|c| c.is_ascii_digit() || *c == '.' || *c == '-')
                .collect();
            t.parse().unwrap_or(-1.0)
        })
        .unwrap_or(-1.0)
}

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
    onair_core::Receiver::process(&mut rx, &x[..1000], &mut o);
}
