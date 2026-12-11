// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A check against an independent decoder: when the program `ffmpeg` is installed, it must decode the encoder's
//! output without a complaint, to pictures close to the source. Without `ffmpeg` these tests do nothing.
use super::tests::{config, noisy};
use super::*;
use std::process::Command;

fn have_ffmpeg() -> bool {
    Command::new("ffmpeg")
        .arg("-version")
        .output()
        .is_ok_and(|o| o.status.success())
}

/// Decodes an elementary stream to raw 4:2:0 pictures; panics when ffmpeg reports an error.
pub(crate) fn decode(name: &str, es: &[u8], w: usize, h: usize, extra: &[&str]) -> Vec<Yuv> {
    let dir = std::env::temp_dir().join(format!("rusty-air-sdr-videogen-{}-{name}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let (src, dst) = (dir.join("in.bin"), dir.join("out.yuv"));
    std::fs::write(&src, es).unwrap();
    let out = Command::new("ffmpeg")
        .args(["-v", "warning", "-y", "-threads", "1"])
        .args(extra)
        .arg("-i")
        .arg(&src)
        .args([
            "-f",
            "rawvideo",
            "-pix_fmt",
            "yuv420p",
            "-fps_mode",
            "passthrough",
        ])
        .arg(&dst)
        .output()
        .unwrap();
    let log = String::from_utf8_lossy(&out.stderr).to_string();
    assert!(
        out.status.success() && log.trim().is_empty(),
        "ffmpeg: {log}"
    );
    let raw = std::fs::read(&dst).unwrap();
    let _ = std::fs::remove_dir_all(&dir);
    raw.chunks_exact(w * h * 3 / 2)
        .map(|c| Yuv {
            w,
            h,
            y: c[..w * h].to_vec(),
            u: c[w * h..w * h * 5 / 4].to_vec(),
            v: c[w * h * 5 / 4..].to_vec(),
        })
        .collect()
}

pub(crate) fn psnr(a: &[u8], b: &[u8]) -> f64 {
    let e: f64 = a
        .iter()
        .zip(b)
        .map(|(x, y)| (*x as f64 - *y as f64).powi(2))
        .sum::<f64>()
        / a.len() as f64;
    if e == 0.0 {
        99.0
    } else {
        10.0 * (255.0 * 255.0 / e).log10()
    }
}

/// 12 pictures: moving, then standing still, then a change in one corner.
fn sources(w: usize, h: usize) -> Vec<Yuv> {
    (0..12u32)
        .map(|n| {
            let mut f = noisy(w, h, n.min(4));
            if n >= 8 {
                for y in 20..40 {
                    f.y[y * w + 30..y * w + 60].fill(40 + n as u8 * 10);
                }
            }
            f
        })
        .collect()
}

fn run(
    w: usize,
    h: usize,
    bitrate: f64,
    intra_only: bool,
    escape_only: bool,
    fixed: Option<u8>,
) -> (Vec<u8>, Vec<Encoded>) {
    let mut cfg = config(w, h, bitrate, intra_only);
    cfg.gop_frames = 5;
    let mut e = Encoder::new(cfg);
    e.escape_only = escape_only;
    e.fixed_level = fixed;
    let mut es = Vec::new();
    let mut info = Vec::new();
    for f in sources(w, h) {
        let r = e.encode(&f);
        es.extend_from_slice(&r.data);
        info.push(r);
    }
    es.extend_from_slice(&[0, 0, 1, 0xB7]);
    (es, info)
}

#[test]
fn ffmpeg_decodes_what_the_encoder_makes() {
    if !have_ffmpeg() {
        return;
    }
    // odd sizes in macroblocks too: 360 x 200 is not a multiple of 16
    for (w, h, rate, intra_only) in [
        (352, 288, 4e6, false),
        (352, 288, 1e6, true),
        (360, 200, 12e6, false),
        (64, 48, 200e3, false),
    ] {
        let (es, info) = run(w, h, rate, intra_only, false, None);
        let pics = decode("a", &es, w, h, &[]);
        let src = sources(w, h);
        assert_eq!(pics.len(), src.len(), "{w}x{h}");
        for (n, (p, s)) in pics.iter().zip(&src).enumerate() {
            if info[n].repeated {
                continue;
            }
            // fine steps give a close picture; the coarse ones only have to be the right picture
            let want = if info[n].level <= 4 { 30.0 } else { 17.0 };
            let (py, pu) = (psnr(&p.y, &s.y), psnr(&p.u, &s.u));
            assert!(
                py > want && pu > 30.0,
                "{w}x{h} picture {n} level {}: {py:.1} {pu:.1} dB",
                info[n].level
            );
        }
    }
}

#[test]
fn short_codes_mean_the_same_as_escape_codes() {
    if !have_ffmpeg() {
        return;
    }
    let (w, h) = (352, 288);
    for level in [1, 2, 4, 9, 20, 31] {
        let (es, _) = run(w, h, 1e6, false, false, Some(level));
        let (es2, _) = run(w, h, 1e6, false, true, Some(level));
        assert!(es2.len() > es.len());
        let (a, b) = (decode("c", &es, w, h, &[]), decode("d", &es2, w, h, &[]));
        assert_eq!(a.len(), 12);
        assert!(
            a == b,
            "level {level}: a short code of table B.14 differs from its escape code"
        );
        // and the picture is the source, as close as the step allows
        let p = psnr(&a[0].y, &sources(w, h)[0].y);
        assert!(
            p > if level <= 2 { 38.0 } else { 20.0 },
            "level {level}: {p:.1} dB"
        );
    }
}
