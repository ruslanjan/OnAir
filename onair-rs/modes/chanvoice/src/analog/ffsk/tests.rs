// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn mdc_roundtrip() {
    let p = MdcPacket {
        op: 1,
        arg: 0x80,
        unit: 0x1A2B,
        ..Default::default()
    };
    let mut a = vec![0f32; 1000];
    a.extend(mdc_encode(&p, 0.3, 7));
    a.extend(vec![0f32; 1000]);
    let mut d = MdcDecoder::new();
    assert_eq!(d.feed(&a), vec![p]);
    let q = MdcPacket {
        op: 0x35,
        arg: 0x89,
        unit: 0xBEEF,
        dbl: true,
        extra: [1, 2, 3, 4],
    };
    let mut a = vec![0f32; 500];
    a.extend(mdc_encode(&q, 0.3, 7));
    a.extend(vec![0f32; 1000]);
    let mut d = MdcDecoder::new();
    let mut got = Vec::new();
    for c in a.chunks(37) {
        got.extend(d.feed(c));
    }
    assert_eq!(got, vec![q]);
}

#[test]
fn fsync_roundtrip() {
    for fs2 in [false, true] {
        let mut a = vec![0f32; 700];
        a.extend(fsync_encode(215, 3041, fs2, 0.3, 48));
        a.extend(vec![0f32; 1000]);
        let mut d = FsyncDecoder::new();
        let m = d.feed(&a);
        assert_eq!(m.len(), 1, "fs2 {fs2}");
        assert_eq!((m[0].fleet, m[0].unit, m[0].fs2), (215, 3041, fs2));
    }
    // one flipped bit in each FleetSync II code word is repaired
    let mut b = fsync_payload_bits(107, 1772, true);
    for blk in 0..4 {
        for j in 0..4 {
            b[FS_LEAD + blk * 64 + 16 * j + 5] ^= 1;
        }
    }
    let m = fsync_decode_bits(&b).unwrap();
    assert_eq!((m.fleet, m.unit), (107, 1772));
}
