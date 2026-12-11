// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frame formats, sync words, offsets, the GAC scrambler and the instrument layouts (AVHRR GAC, HIRS,
// MSU-MR on HRPT, MSU-GS, MWR, SEVIRI) are taken from SatDump's plugins noaa_metop_support,
// meteor_support, elektro_arktika_support, aws_support and meteosat_support.
// Copyright (c) Aang23 and contributors, GPL-3.0. Written for OnAir; see THIRD_PARTY.md.

use super::*;

#[test]
fn noaa_frame_round_trip() {
    let px: Vec<u16> = (0..HRPT_CHANNELS * HRPT_WIDTH)
        .map(|i| (i % 1024) as u16)
        .collect();
    let l = NoaaLine {
        day: 100,
        ms: 36_000_000,
        px: px.clone(),
    };
    let w = encode_noaa_frame(&l);
    let mut b = vec![0u8; NOAA_WORDS * 10 / 8 + 1];
    pack10(&w, &mut b);
    let w2 = unpack10(&b, NOAA_WORDS);
    let d = decode_noaa_frame(&w2).unwrap();
    assert_eq!((d.day, d.ms), (100, 36_000_000));
    assert_eq!(d.px, px);
}

#[test]
fn gac_and_hirs() {
    let mut f = gac_build_frame(3, 15);
    gac_scramble(&mut f);
    let w = unpack10(&f, GAC_WORDS);
    assert_eq!(noaa_scid(&w), 15);
    let px = gac_decode_line(&w);
    assert_eq!(px[GAC_WIDTH + 7], test_pixel(1, 7, 3));
    let mut h = HirsDecoder::default();
    let mut got = None;
    for el in 0..HIRS_WIDTH {
        let words: Vec<u16> = (0..20).map(|k| 0x1000 | test_pixel(k, el, 0)).collect();
        if let Some(l) = h.push(&encode_hirs_tip(15, el, el, &words)) {
            got = Some(l);
        }
    }
    let (_, l) = got.unwrap();
    assert_eq!(l[HIRS_WIDTH + 55 - 9], 4096 + test_pixel(2, 9, 0));
}

#[test]
fn msu_frames() {
    let f = msu_mr_build_frame(5);
    let px = msu_mr_decode_frame(&f);
    assert_eq!(px[3 * MSU_MR_WIDTH + 100], test_pixel(3, 100, 5));
    let f = msu_gs_ir_build(77, 4);
    let o = msu_gs_ir_decode(&f).unwrap();
    assert_eq!((o.counter, o.segment), (77, 4));
    assert_eq!(o.seg[2 * 183 + 10], test_pixel(2, 2 * 183 + 10, 77));
    let f = msu_gs_vis_build(40);
    let (c, a, _) = msu_gs_vis_decode(&f).unwrap();
    assert_eq!(c, 40);
    assert_eq!(a[800], test_pixel(0, 100, 10));
}
