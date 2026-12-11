// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn codes_round_trip() {
    // Golay corrects three errors
    let info = [1, 0, 1, 1, 0, 0, 1, 0, 1, 1, 1, 0];
    let mut c = golay23_encode(&info);
    c[0] ^= 1;
    c[9] ^= 1;
    c[22] ^= 1;
    assert_eq!(golay23_decode(&c), (info, 3));
    // BCH corrects one
    let m: Vec<u8> = (0..57).map(|i| (i * 7 % 3 == 0) as u8).collect();
    let mut cw = bch_encode(&m);
    assert_eq!(bch_decode(&mut cw.clone()), 0);
    cw[30] ^= 1;
    assert_eq!(bch_decode(&mut cw), 1);
    assert_eq!(&cw[..57], &m[..]);
    // Hamming 8/4
    for d in 0..16 {
        assert_eq!(unham84(ham84(d)), Some(d));
        assert_eq!(unham84(ham84(d) ^ 0x10), Some(d));
    }
    // packets
    let mut p = Packet {
        address: 224,
        ci: 2,
        ..Default::default()
    };
    for (i, b) in p.data.iter_mut().enumerate() {
        *b = (i * 37) as u8;
    }
    let mut bits = packet_bits(&p);
    bits[8] ^= 1; // a header bit (perm[8] = 1)
    let (q, e) = parse_packet(&bits);
    assert_eq!((q.address, q.ci, e), (224, 2, 1));
    // sound
    let mut x = [0i16; 64];
    for (i, v) in x.iter_mut().enumerate() {
        *v = (2000.0 * (i as f64 * 0.2).sin()) as i16;
    }
    let b = sound_encode(&x, false);
    let mut y = [0i16; 64];
    assert_eq!(sound_decode(&b, false, &mut y), 0);
    for i in 0..64 {
        assert!((x[i] - y[i]).abs() <= 8, "{i}: {} {}", x[i], y[i]);
    }
    // SI data group
    let cmds = vec![SiCommand {
        ci: CI_TV,
        params: vec![SiParam {
            pi: PI_SREF,
            field: b"\x00ONAIR TV".to_vec(),
            group: vec![],
        }],
    }];
    let pk = si_data_group(1, 0, &cmds);
    let mut asm = SiAssembler::default();
    let mut got = None;
    for (k, mut p) in pk.into_iter().enumerate() {
        p.ci = k as u8 & 3;
        got = got.or(asm.push(&p));
    }
    assert_eq!(got, Some((1, cmds)));
    // line 625
    let s = Sdf {
        chid: 0x1A2B,
        mvscg: 0b1111_0111,
        ..Default::default()
    };
    let mut bits = line625_encode(&s, &[Rdf::default(); 5], 0);
    assert_eq!(bits.len(), 546);
    bits[40] ^= 1;
    let (d, good) = line625_decode(&bits);
    assert_eq!(d, Some(s));
    assert!(d.is_some_and(|d| d.wide()));
    assert_eq!(good, 5);
    assert_eq!(crc16(b"123456789"), crc16(b"123456789"));
}
