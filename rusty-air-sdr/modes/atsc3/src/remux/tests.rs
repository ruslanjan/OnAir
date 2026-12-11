// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use rusty_air_sdr_mode_tvcore::ts::{PesAssembler, parse_pes_header};

#[test]
fn mp4_round_trip_and_ts() {
    let init = mp4_audio_init(1, 48000, "eng");
    let t = parse_init(&init).unwrap();
    assert_eq!(
        (t.track_id, t.timescale, t.codec, t.lang.as_str()),
        (1, 48000, Codec::MpegAudio, "eng")
    );
    let frames: Vec<(u32, Vec<u8>)> = (0..5).map(|i| (1152, vec![i as u8; 384])).collect();
    let seg = mp4_media_segment(1, 1, 1152 * 100, &frames);
    let s = parse_media(&seg, &t);
    assert_eq!(s.len(), 5);
    assert_eq!(s[3].data, frames[3].1);
    assert_eq!(s[3].dts, 1152 * 103);
    let mut r = Remux::new(5004, "TEST", "RustyAirSDR");
    r.push(7, &init);
    r.push(7, &seg);
    let pk = r.take();
    let mut a = PesAssembler::new(FIRST_ES_PID, 1 << 20);
    let mut got = Vec::new();
    for p in &pk {
        a.push(p, |pes| got.push(pes.to_vec()));
    }
    a.flush(|pes| got.push(pes.to_vec()));
    assert_eq!(got.len(), 5);
    let h = parse_pes_header(&got[1]).unwrap();
    assert_eq!(&got[1][h.payload..], &frames[1].1[..]);
    assert!((h.pts.unwrap() - (1.0 + 1152.0 / 48000.0)).abs() < 1e-4);
}

#[test]
fn garbage_does_not_panic() {
    let mut r = Remux::new(1, "", "");
    let mut s = 9u32;
    let init = mp4_audio_init(1, 48000, "eng");
    r.push(1, &init);
    for i in 0..2000 {
        let mut v: Vec<u8> = (0..(i % 300))
            .map(|_| {
                s = s.wrapping_mul(1103515245).wrapping_add(12345);
                (s >> 16) as u8
            })
            .collect();
        if v.len() > 8 {
            let n = v.len() as u32;
            v[0..4].copy_from_slice(&n.to_be_bytes());
            v[4..8].copy_from_slice(if i % 2 == 0 { b"moof" } else { b"moov" });
        }
        r.push(1, &v);
        let mut x = init.clone();
        let k = (s as usize) % x.len();
        x[k] ^= 0x55;
        r.push(2, &x);
    }
}
