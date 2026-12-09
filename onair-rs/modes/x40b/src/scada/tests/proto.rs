// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the protocol side: CRCs, the frame finder and the trackers.

use super::*;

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

pub(super) fn le32b(v: u32) -> [u8; 4] {
    v.to_le_bytes()
}

/// DNP3 traffic between master 1 and outstation 10 (link frames, in time order).
pub(super) fn dnp_traffic() -> Vec<Vec<u8>> {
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
