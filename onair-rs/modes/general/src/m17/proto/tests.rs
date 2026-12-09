// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn callsigns_crc_golay() {
    for c in ["N0CALL", "N0CALL/P", "AB1CD-12", "ECHO"] {
        assert_eq!(decode_callsign(encode_callsign(c)), c);
    }
    assert_eq!(decode_callsign(encode_callsign("@ALL")), "@ALL");
    // the CRC test vectors of the M17 specification
    assert_eq!(crc16(b""), 0xFFFF);
    assert_eq!(crc16(b"A"), 0x206E);
    assert_eq!(crc16(b"123456789"), 0x772B);
    for d in [0u16, 1, 0x5A5, 0xFFF] {
        let cw = golay_encode(d);
        assert_eq!(golay_decode(cw ^ 0x80_0101), Some((d, 3)));
    }
}

#[test]
fn frames_round_trip() {
    let l = Lsf {
        dst: BROADCAST,
        src: encode_callsign("N0CALL"),
        typ: make_type(true, 2, 0, 0, 3),
        meta: [7; 14],
    };
    let b = lsf_pack(&l);
    let to_soft = |bits: &[u8; 368]| {
        let s = frame_symbols(SYNC_LSF, bits);
        let v: Vec<f32> = s[8..].iter().map(|&x| f32::from(x)).collect();
        soft_bits(&v)
    };
    let (l2, ok, corr) = decode_lsf(&to_soft(&build_lsf(&b)));
    assert!(ok && corr == 0);
    assert_eq!(lsf_unpack(&l2), (l, true));
    let pl = [0x5Au8; 16];
    let f = decode_stream(&to_soft(&build_stream(&b, 4, 0x8005, &pl)));
    assert!(f.lich_ok && f.fn_ == 0x8005 && f.payload == pl && f.corrected == 0);
    assert_eq!(&f.lich[..5], &b[20..25]);
    assert_eq!(f.lich[5] >> 5, 4);
    let ch = [0x33u8; 25];
    let (c2, eof, cnt, corr) = decode_packet(&to_soft(&build_packet(&ch, true, 17)));
    assert!(c2 == ch && eof && cnt == 17 && corr == 0);
    let g = Gnss {
        pos_valid: true,
        lat: 48.2085,
        lon: -16.3725,
        alt_m: 180.0,
        speed_kmh: 36.0,
        bearing: 90,
        ..Gnss::default()
    };
    let g2 = gnss_unpack(&gnss_pack(&g));
    assert!((g2.lat - g.lat).abs() < 1e-5 && (g2.lon - g.lon).abs() < 1e-5 && g2.bearing == 90);
}
