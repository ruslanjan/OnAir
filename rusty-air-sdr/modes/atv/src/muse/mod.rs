// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Parts adapted from museld, GPL-3.0-or-later, Copyright 2024-2026 Staffan Ulfberg
// (frame geometry, control signal layout and Hamming code).

//! MUSE (Hi-Vision, 1125 lines, 30 frames a second; port of
//! `core/src/muse`): frame geometry and the control signal on rows 558-562
//! and 1120-1124. A frame is 1125 lines of 480 samples at 16.2 MHz (row r is
//! MUSE line r + 1, column j is pixel j + 1; the HD sync edge crosses at
//! pixel 6). Picture only: the sound (DANCE) is not decoded.

pub mod rx;
pub mod tx;

use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("muse");
pub const RATE: f64 = 32e6;

pub const W: usize = 480;
pub const H: usize = 1125;
pub const PIXEL_HZ: f64 = 16.2e6;
pub const LUMA_COL0: usize = 106;
pub const LUMA_W: usize = 374;
pub const CHROMA_COL0: usize = 11;
pub const CHROMA_W: usize = 94;
pub const FIELD_ROWS: usize = 516;
pub const LUMA_ROW0: [usize; 2] = [46, 608];
pub const CHROMA_ROW0: [usize; 2] = [42, 604];
pub const CTRL_ROW0: [usize; 2] = [558, 1120];
pub const CTRL_COL0: usize = 19;
pub const SYNC_AMP: f32 = 121.0;
pub const OUT_W: usize = 1122;
pub const OUT_H: usize = 1032;

/// What the control signal of one field says (None: its Hamming-protected
/// copies could not be recovered).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Control {
    pub field_phase_y: Option<u8>,
    pub frame_phase_y: Option<u8>,
    pub frame_phase_c: Option<u8>,
    pub h_motion: Option<u8>,
    pub v_motion: Option<u8>,
    /// 0 normal, 1 complete still, 2 slightly in motion, 3 scene change, 4..7 motion.
    pub motion_info: Option<u8>,
    pub still: Option<u8>,
    pub motion_sensitivity: Option<u8>,
    pub edge_off: Option<u8>,
}

const HAM: [[u8; 8]; 4] = [
    [1, 1, 1, 0, 1, 0, 0, 0],
    [0, 1, 1, 1, 0, 1, 0, 0],
    [1, 1, 0, 1, 0, 0, 1, 0],
    [1, 0, 1, 1, 0, 0, 0, 1],
];

pub fn hamming_encode(d: [u8; 4]) -> [u8; 8] {
    let mut o = [0u8; 8];
    for i in 0..4 {
        o[i] = d[i] & 1;
    }
    for r in 0..4 {
        let s: u8 = (0..4).map(|j| HAM[r][j] * o[j]).sum();
        o[4 + r] = s & 1;
    }
    o
}

/// The 32 control bits from the five rows (80 samples each from CTRL_COL0); None = not recovered.
pub fn control_decode_bits(rows: [&[f32]; 5]) -> [Option<u8>; 32] {
    let mut groups = [([0u8; 4], false); 25];
    for r in 0..5 {
        for k in 0..5 {
            let mut bits = [0u8; 8];
            for (b, bit) in bits.iter_mut().enumerate() {
                let a = rows[r]
                    .get(16 * k + 2 * b)
                    .copied()
                    .unwrap_or(128.0)
                    .clamp(0.0, 255.0);
                let c = rows[r]
                    .get(16 * k + 2 * b + 1)
                    .copied()
                    .unwrap_or(128.0)
                    .clamp(0.0, 255.0);
                *bit = (a + c > 256.0) as u8;
            }
            let mut syn = [0u8; 4];
            for (i, s) in syn.iter_mut().enumerate() {
                *s = (0..8).map(|j| HAM[i][j] * bits[j]).sum::<u8>() & 1;
            }
            let mut ok = syn.iter().all(|&s| s == 0);
            if !ok {
                for col in 0..8 {
                    if (0..4).all(|i| HAM[i][col] == syn[i]) {
                        bits[col] ^= 1;
                        ok = true;
                        break;
                    }
                }
            }
            groups[r * 5 + k] = ([bits[0], bits[1], bits[2], bits[3]], ok);
        }
    }
    let mut out = [None; 32];
    for g in 0..8 {
        let c = [groups[g], groups[g + 8], groups[g + 16]];
        let mut pick = None;
        for i in 0..3 {
            if !c[i].1 {
                continue;
            }
            let n = (0..3).filter(|&j| c[j].1 && c[j].0 == c[i].0).count();
            if n >= 2 || (n == 1 && !(c[(i + 1) % 3].1 && c[(i + 2) % 3].1)) {
                pick = Some(i);
                break;
            }
        }
        if let Some(p) = pick {
            for b in 0..4 {
                out[4 * g + b] = Some(c[p].0[b]);
            }
        }
    }
    out
}

/// 80 samples per row from CTRL_COL0.
pub fn control_encode_rows(bits: &[u8; 32]) -> [[f32; 80]; 5] {
    let mut rows = [[0f32; 80]; 5];
    for g in 0..25 {
        let j = g % 8;
        let mut d = [0u8; 4];
        if g < 24 {
            for b in 0..4 {
                d[b] = bits[4 * j + b];
            }
        }
        let e = hamming_encode(d);
        for b in 0..8 {
            let v = if e[b] == 1 { 239.0 } else { 16.0 };
            rows[g / 5][16 * (g % 5) + 2 * b] = v;
            rows[g / 5][16 * (g % 5) + 2 * b + 1] = v;
        }
    }
    rows
}

fn value_at(b: &[Option<u8>; 32], i: usize, n: usize) -> Option<u8> {
    let mut v = 0u8;
    for k in 0..n {
        v |= b[i + k]? << k;
    }
    Some(v)
}

pub fn control_from_bits(b: &[Option<u8>; 32]) -> Control {
    Control {
        field_phase_y: b[0],
        h_motion: value_at(b, 1, 4),
        v_motion: value_at(b, 5, 3),
        frame_phase_y: b[8],
        frame_phase_c: b[9],
        motion_sensitivity: b[13],
        edge_off: b[14],
        motion_info: value_at(b, 15, 3),
        still: b[23],
    }
}

pub fn control_to_bits(c: &Control) -> [u8; 32] {
    let mut b = [0u8; 32];
    let mut put = |at: usize, n: usize, v: Option<u8>| {
        for k in 0..n {
            b[at + k] = (v.unwrap_or(0) >> k) & 1;
        }
    };
    put(0, 1, c.field_phase_y);
    put(1, 4, c.h_motion);
    put(5, 3, c.v_motion);
    put(8, 1, c.frame_phase_y);
    put(9, 1, c.frame_phase_c);
    put(13, 1, c.motion_sensitivity);
    put(14, 1, c.edge_off);
    put(15, 3, c.motion_info);
    put(23, 1, c.still);
    b
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::MuseRx::new(ID, RATE))
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(tx::MuseGen::new(tx::MuseGenConfig::default()))
}

#[cfg(test)]
mod tests {
    use super::rx::MuseRx;
    use super::tx::{MuseGen, MuseGenConfig, test_picture};
    use super::*;
    use crate::util::Prng;
    use rusty_air_sdr_core::{Complex32, ImageOut, RxOutput};

    struct Run {
        rx: MuseRx,
        images: Vec<ImageOut>,
        decodes: Vec<String>,
    }

    fn feed(rx: &mut MuseRx, g: &mut MuseGen, secs: f64, block: usize, r: &mut Run) {
        let mut buf = vec![Complex32::new(0.0, 0.0); block];
        let mut out = RxOutput::default();
        let mut n = 0usize;
        while (n as f64) < secs * RATE {
            g.generate(&mut buf);
            out.clear();
            rx.process(&buf, &mut out);
            r.images.append(&mut out.images);
            r.decodes
                .extend(out.decodes.iter().map(|d| d.summary.clone()));
            n += block;
        }
    }

    fn run(c: MuseGenConfig, secs: f64, block: usize) -> Run {
        let mut g = MuseGen::new(c);
        let mut rx = MuseRx::new(ID, RATE);
        let mut r = Run {
            rx: MuseRx::new(ID, RATE),
            images: Vec::new(),
            decodes: Vec::new(),
        };
        feed(&mut rx, &mut g, secs, block, &mut r);
        r.rx = rx;
        r
    }

    /// Luma PSNR of a decoded OUT_W x OUT_H picture against the test picture (C++ test_muse_pic).
    fn psnr(got: &[u8]) -> f64 {
        let pic = test_picture(OUT_W, OUT_H);
        if got.len() < OUT_W * OUT_H * 4 {
            return 0.0;
        }
        let (mut e, mut n) = (0f64, 0usize);
        let l = |p: &[u8], i: usize| {
            0.212 * p[i] as f64 + 0.701 * p[i + 1] as f64 + 0.087 * p[i + 2] as f64
        };
        for y in 24..1008 {
            for x in 24..1098 {
                let i = (y * OUT_W + x) * 4;
                let d = l(&pic.rgba, i) - l(got, i);
                e += d * d;
                n += 1;
            }
        }
        10.0 * (255.0 * 255.0 / (e / n as f64).max(1e-6)).log10()
    }

    fn check(r: &Run, min_psnr: f64) -> f64 {
        let i = &r.rx.info;
        assert!(i.locked && i.frames_ok >= 1, "{i:?} {:?}", r.rx.sync.st);
        assert!(i.levels_ok && i.pulse_ok, "{i:?}");
        assert_eq!(i.ctrl[0].field_phase_y, Some(0));
        assert_eq!(i.ctrl[1].field_phase_y, Some(1));
        assert_eq!(i.ctrl[0].frame_phase_c, Some(0));
        let p = psnr(&r.rx.last_rgba);
        assert!(p >= min_psnr, "luma PSNR {p:.1} dB < {min_psnr}");
        let im = r.images.last().expect("picture");
        assert!(
            im.key == "video" && im.width == 960 && im.height == 540,
            "{im:?}"
        );
        p
    }

    #[test]
    fn control_round_trip_with_errors() {
        let c = Control {
            field_phase_y: Some(1),
            frame_phase_y: Some(0),
            frame_phase_c: Some(1),
            h_motion: Some(9),
            v_motion: Some(5),
            motion_info: Some(3),
            still: Some(0),
            motion_sensitivity: Some(1),
            edge_off: Some(0),
        };
        let mut rows = control_encode_rows(&control_to_bits(&c));
        // one wrong bit in a group, and a whole copy lost
        rows[0][2] = 16.0;
        rows[0][3] = 16.0;
        for v in rows[2].iter_mut() {
            *v = 128.0;
        }
        let r: [&[f32]; 5] = [&rows[0], &rows[1], &rows[2], &rows[3], &rows[4]];
        assert_eq!(control_from_bits(&control_decode_bits(r)), c);
    }

    #[test]
    fn clean_picture_and_seamless_loop() {
        // 7 frames: the generator's frame loop wraps six times
        let r = run(
            MuseGenConfig {
                snr_db: 40.0,
                ..Default::default()
            },
            0.235,
            4096,
        );
        let p = check(&r, 28.0);
        let i = &r.rx.info;
        assert_eq!(i.frames_bad, 0, "{i:?}");
        assert!(
            r.rx.sync.st.missed == 0 && r.rx.sync.st.reanchors == 0,
            "{:?}",
            r.rx.sync.st
        );
        assert!(i.snr_db > 30.0, "{i:?}");
        assert!(
            r.images.len() == 2,
            "{} pictures (every third frame)",
            r.images.len()
        );
        assert!(
            r.decodes.iter().any(|d| d.starts_with("MUSE frame lock")),
            "{:?}",
            r.decodes
        );
        eprintln!(
            "MUSE clean: luma PSNR {p:.1} dB, picture SNR {:.1} dB",
            i.snr_db
        );
    }

    #[test]
    fn cnr_20_with_frequency_and_clock_offset() {
        let c = MuseGenConfig {
            snr_db: 20.0,
            cfo_hz: 400e3,
            ppm: 50.0,
            seed: 9,
            ..Default::default()
        };
        let r = run(c, 0.135, 4096);
        let p = check(&r, 26.0);
        let i = &r.rx.info;
        assert!((i.afc_hz - 400e3).abs() < 60e3, "afc {}", i.afc_hz);
        eprintln!(
            "MUSE CNR 20: luma PSNR {p:.1} dB, picture SNR {:.1} dB, afc {:.0} Hz",
            i.snr_db, i.afc_hz
        );
    }

    #[test]
    fn block_sizes_give_the_same_frames() {
        let mut res = Vec::new();
        for block in [1usize, 37, 4096] {
            let r = run(
                MuseGenConfig {
                    snr_db: 35.0,
                    ..Default::default()
                },
                0.105,
                block,
            );
            check(&r, 26.0);
            res.push((
                r.rx.sync.st.lines,
                r.rx.info.frames_ok,
                psnr(&r.rx.last_rgba),
            ));
        }
        for w in res.windows(2) {
            assert!(w[0].1 == w[1].1 && w[0].0.abs_diff(w[1].0) <= 5, "{res:?}");
            assert!((w[0].2 - w[1].2).abs() < 0.5, "{res:?}");
        }
    }

    #[test]
    fn bad_input_does_not_panic() {
        let mut rx = MuseRx::new(ID, RATE);
        let mut out = RxOutput::default();
        let mut rng = Prng::new(3);
        let mut noise = vec![Complex32::new(0.0, 0.0); 1 << 20];
        for z in noise.iter_mut() {
            *z = Complex32::new(rng.gauss() as f32, rng.gauss() as f32);
        }
        rx.process(&noise, &mut out);
        rx.process(&[], &mut out);
        rx.process(&[Complex32::new(f32::NAN, f32::INFINITY); 4097], &mut out);
        rx.process(&vec![Complex32::new(1e30, -1e30); 5000], &mut out);
        assert!(!rx.info.locked || rx.info.frames_ok == 0, "{:?}", rx.info);
        assert!(out.images.is_empty());
        // and it still locks on a signal after the garbage
        let mut g = MuseGen::new(MuseGenConfig::default());
        let mut r = Run {
            rx: MuseRx::new(ID, RATE),
            images: Vec::new(),
            decodes: Vec::new(),
        };
        feed(&mut rx, &mut g, 0.105, 4096, &mut r);
        r.rx = rx;
        check(&r, 26.0);
    }
}
