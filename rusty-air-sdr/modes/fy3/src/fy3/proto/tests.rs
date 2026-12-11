// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FY-3 (Fengyun-3 polar orbit) AHRPT and MPT, the layers above the demodulator, both directions
// (port of core/src/fy3/fy3_proto.cpp). The instrument formats follow SatDump's fengyun3 plug-in
// (GPL-3.0-or-later, Aang23 and contributors, https://github.com/SatDump/SatDump,
// plugins/fengyun3_support): the frame layouts, sync words and field positions are its findings;
// the code is written for RustyAirSDR.

use super::*;

#[test]
fn diff_coder_round_trip_under_ambiguity() {
    let mut e = DiffEncoder::default();
    let mut d = DiffDecoder::default();
    let data: Vec<(u8, u8)> = (0..200u32)
        .map(|i| ((i * 7 % 3 == 0) as u8, (i % 5 < 2) as u8))
        .collect();
    let rails: Vec<(u8, u8)> = data.iter().map(|&(h, l)| e.push(h, l)).collect();
    // straight
    let back: Vec<(u8, u8)> = rails.iter().map(|&(x, y)| d.push(x, y)).collect();
    assert_eq!(back, data);
    // both rails inverted (a half turn): the same data after the first pair
    let mut d = DiffDecoder::default();
    let back: Vec<(u8, u8)> = rails.iter().map(|&(x, y)| d.push(x ^ 1, y ^ 1)).collect();
    assert_eq!(back[1..], data[1..]);
}

#[test]
fn bits_round_trip() {
    let mut b = vec![0u8; 16];
    put_bits(&mut b, 5, 27, 0x5AB_CDEF);
    assert_eq!(get_bits(&b, 5, 27), 0x5AB_CDEF);
    assert_eq!(get_bits(&b, 120, 24), 0);
    put_bits(&mut b, 125, 10, 0x3FF);
    assert_eq!(get_bits(&b, 125, 3), 7);
}

#[test]
fn virr_frame_round_trip() {
    let mut l = VirrLine {
        days: 3000,
        ms: 36_123_456,
        ..Default::default()
    };
    for c in 0..VIRR_CHANNELS {
        for x in 0..VIRR_WIDTH {
            l.px[c * VIRR_WIDTH + x] = test_pixel(c, x, 5);
        }
    }
    let f = encode_virr_frame(&l);
    assert_eq!(get_bits(&f, 0, 30) as u64, VIRR_SYNC >> 30);
    let o = decode_virr_frame(&f).unwrap();
    assert_eq!(o.days, 3000);
    assert_eq!(o.ms, 36_123_456);
    assert_eq!(o.px, l.px);
    assert!(decode_virr_frame(&f[..100]).is_none());
}

#[test]
fn mwri_frames_round_trip() {
    for inst in [Inst::Mwri, Inst::Mwri2] {
        let c = mwri_cfg(inst);
        let l = MwriLine {
            time: 1.7e9 + 36000.0,
            px: (0..c.channels * c.width).map(|i| (i * 37) as u16).collect(),
        };
        let f = encode_mwri_frame(inst, &l);
        let o = decode_mwri_frame(inst, &f).unwrap();
        assert_eq!(o.px, l.px);
        assert!((o.time - l.time).abs() < 0.02, "{} {}", o.time, l.time);
        let mut fs = FrameSync::new(c.sync, c.sync_bits, c.frame_bytes * 8);
        let mut n = 0;
        let mut stream = vec![0x11u8; 100];
        stream.extend_from_slice(&f);
        stream.extend_from_slice(&f);
        fs.push(&stream, &mut |fr: &[u8]| {
            assert_eq!(fr, &f[..]);
            n += 1;
        });
        assert_eq!(n, 2);
    }
}

#[test]
fn mersi_scans_round_trip() {
    for inst in [
        Inst::Mersi1,
        Inst::Mersi2,
        Inst::Mersi3,
        Inst::MersiLL,
        Inst::MersiRM,
    ] {
        let pix = |ch: usize, x: usize, y: usize| test_pixel(ch, x, y) << 2;
        let mut bw = BitWriter::default();
        bw.put(0x1234, 13);
        encode_mersi_scan(inst, 0, 1.7e9, &pix, &mut bw);
        encode_mersi_scan(inst, 1, 1.7e9 + 1.5, &pix, &mut bw);
        bw.pad_to_byte();
        let mut r = MersiReader::new(inst);
        let mut rows = Vec::new();
        for z in bw.bytes.chunks(ZONE) {
            r.push(z, &mut rows);
        }
        let c = mersi_cfg(inst);
        assert_eq!(
            r.lines as usize,
            2 * (c.ch250 * 40 + c.ch1000 * 10),
            "{inst:?}"
        );
        let w = inst.width();
        // the last version of each row of scan 1
        let last = |ch: usize, row: usize| {
            rows.iter()
                .rev()
                .find(|m| m.scan == 1 && m.ch == ch && m.row == row)
                .unwrap()
        };
        let m = last(c.ch250, 3);
        assert!((m.time - (1.7e9 + 1.5)).abs() < 0.01, "{inst:?} {}", m.time);
        for x in 0..w {
            assert_eq!(m.px[x], (pix(c.ch250, x, 13) >> 4) as u8);
        }
        if c.ch250 > 0 {
            let m = last(0, 2);
            for x in (0..w).step_by(97) {
                let s: u32 = (0..4)
                    .flat_map(|dy| (0..4).map(move |dx| (dx, dy)))
                    .map(|(dx, dy)| pix(0, 4 * x + dx, 40 + 8 + dy) as u32)
                    .sum();
                assert_eq!(m.px[x], ((s / 16) >> 4) as u8, "{inst:?} x {x}");
            }
        }
    }
}

#[test]
fn cadu_round_trip() {
    let data: Vec<u8> = (0..ZONE).map(|i| (i * 3) as u8).collect();
    let mut c = encode_vcdu(51, 5, 0x123456, 0x7FF, &data);
    assert_eq!(&c[..4], &[0x1A, 0xCF, 0xFC, 0x1D]);
    c[50] ^= 0x40;
    let d = decode_cadu(&c[4..]).unwrap();
    assert_eq!((d.scid, d.vcid, d.counter, d.fhp), (51, 5, 0x123456, 0x7FF));
    assert_eq!(d.data, data);
    assert_eq!(d.rs_errors, 1);
    assert_eq!(inst_for_vcid(51, 5, 0), Some(Inst::Virr));
    assert_eq!(inst_for_vcid(64, 35, 1), Some(Inst::MersiRM));
    assert_eq!(sat_index_by_scid(51), Some(2));
}
