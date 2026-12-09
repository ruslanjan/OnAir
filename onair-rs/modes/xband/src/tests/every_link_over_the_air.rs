// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Default for Run {
    fn default() -> Self {
        Run {
            snr: 20.0,
            cfo: 5000.0,
            ppm: 0.0,
            amb: 0,
            secs: 0.0,
            block: 4096,
        }
    }
}

pub(super) fn run(p: Profile, r: &Run) -> (XbandRx, RxOutput) {
    let mut c = GenConfig::new(p);
    c.snr_db = r.snr;
    c.cfo_hz = r.cfo;
    c.clock_ppm = r.ppm;
    c.ambiguity = r.amb;
    c.seed = 7;
    let mut g = XbandGen::new(c);
    let mut rx = XbandRx::new(p);
    let total = (r.secs * p.link().sample_rate) as usize;
    let mut buf = vec![Complex32::default(); r.block];
    let mut all = RxOutput::default();
    let mut out = RxOutput::default();
    let mut done = 0;
    while done < total {
        g.generate_into(&mut buf);
        out.clear();
        rx.process(&buf, &mut out);
        all.decodes.append(&mut out.decodes);
        done += buf.len();
    }
    out.clear();
    rx.finish(&mut out);
    all.decodes.append(&mut out.decodes);
    all.tables = std::mem::take(&mut out.tables);
    all.images = std::mem::take(&mut out.images);
    (rx, all)
}

/// Seconds of signal for `frames` frames after the acquisition.
pub(super) fn secs_for(p: Profile, frames: f64) -> f64 {
    let l = p.link();
    let bits = match p {
        Profile::Oceansat2 => 737_760.0 * 2.0,
        Profile::Dmsp => 150.0,
        Profile::Kanopus => 24_576.0,
        _ => l.cadu as f64 * 8.0 * if l.fec == Fec::Conv { 2.0 } else { 1.0 },
    };
    let syms = bits
        / if l.md == crate::link::Mod::Bpsk {
            1.0
        } else {
            2.0
        };
    let acq = (1 << 17) as f64 * 1.3 / l.sample_rate
        * (l.sample_rate / (4.0 * l.symbol_rate)).floor().max(1.0);
    acq + syms * frames / l.symbol_rate
}

#[test]
fn cadu_layer_every_link() {
    for p in ALL {
        let l = p.link();
        if l.cadu == 0 {
            continue;
        }
        let v = test_cadus(p, 30);
        let mut rx = XbandRx::new(p);
        let mut out = RxOutput::default();
        for (i, f) in v.chunks(l.cadu).enumerate() {
            let mut f = f.to_vec();
            if l.rs_i > 0 && i % 3 == 0 {
                f[40 + i] ^= 0x5A;
            }
            rx.push_cadu(&f, &mut out);
        }
        assert_eq!((rx.frames_ok(), rx.frames_bad()), (30, 0), "{}", l.name);
        if l.rs_i > 0 {
            assert_eq!(rx.rs_corrected(), 10, "{}", l.name);
        }
        assert!(!out.decodes.is_empty(), "{}", l.name);
    }
}

#[test]
fn every_link_over_the_air() {
    for p in ALL {
        let frames = match p {
            Profile::Oceansat2 => 4.0,
            Profile::Dmsp => 491.0 * 4.0,
            Profile::Kanopus => 40.0,
            _ => 6.0,
        };
        let t0 = std::time::Instant::now();
        let (rx, out) = run(
            p,
            &Run {
                secs: secs_for(p, frames),
                ..Default::default()
            },
        );
        eprintln!(
            "{:28} {:6} ok {:4} bad, {} lines, cfo {:.0}, {} ({:.2} s)",
            p.link().name,
            rx.frames_ok(),
            rx.frames_bad(),
            rx.inst.lines(),
            rx.cfo(),
            rx.lock_phase(),
            t0.elapsed().as_secs_f64()
        );
        assert!(rx.frames_ok() >= 2, "{}", p.link().name);
        let _ = out;
    }
}

pub(super) fn via_cadu(p: Profile, n: usize) -> (XbandRx, RxOutput) {
    let v = test_cadus(p, n);
    let mut rx = XbandRx::new(p);
    let mut out = RxOutput::default();
    for f in v.chunks(p.link().cadu) {
        rx.push_cadu(f, &mut out);
    }
    rx.finish(&mut out);
    (rx, out)
}

/// Pixels of a plane against the expected picture (`want` returns None to skip a pixel).
pub(super) fn pixels(
    rx: &XbandRx,
    name: &str,
    min_lines: usize,
    want: impl Fn(usize, usize) -> Option<u16>,
) {
    let p = rx
        .inst
        .store
        .find(name)
        .unwrap_or_else(|| panic!("no plane {name}"));
    let (mut good, mut seen) = (0, 0);
    for y in (p.base..p.lines).step_by(3) {
        for x in (0..p.width).step_by(7) {
            let Some(e) = want(x, y) else { continue };
            seen += 1;
            if (p.get(y, x).unwrap_or(0) as i32 - e as i32).abs() <= 16 {
                good += 1;
            }
        }
    }
    eprintln!(
        "    {name}: {} lines, {good} of {seen} pixels right",
        p.lines
    );
    assert!(p.lines >= min_lines, "{name}: {} lines", p.lines);
    assert!(
        seen > 0 && good * 100 > seen * 99,
        "{name}: {good} of {seen}"
    );
}

#[test]
fn viirs_channels() {
    let (rx, out) = via_cadu(Profile::Npp, 40_000);
    assert_eq!(rx.inst.sat, "NOAA-20");
    for c in [3usize, 0, 4, 9, 7, 13, 16, 17, 20] {
        let k = &crate::instr::VIIRS[c];
        pixels(&rx, &format!("VIIRS {}", k.name), k.zh, |x, y| {
            Some((((test_pixel(c, x, y) as u32 * 2) & 0x3FFF) * k.scale).min(65535) as u16)
        });
    }
    let keys: Vec<&str> = out.images.iter().map(|i| i.key.as_str()).collect();
    assert!(
        keys.contains(&"xb_natural") && keys.contains(&"xb_true"),
        "{keys:?}"
    );
    assert!(out.images.iter().all(|i| i.is_valid()));
    assert!(
        out.tables
            .iter()
            .any(|t| t.key == "xb_apid" && t.rows.len() == 22)
    );
}

#[test]
fn modis_channels() {
    let (rx, out) = via_cadu(Profile::AquaAura, 7000);
    assert_eq!(rx.inst.sat, "Aqua");
    let names = [
        "MODIS 1", "MODIS 2", "MODIS 3", "MODIS 7", "MODIS 8", "MODIS 29", "MODIS 36",
    ];
    for (c, n) in [0usize, 1, 2, 6, 7, 30, 37].into_iter().zip(names) {
        let sub = if c < 2 {
            4
        } else if c < 7 {
            2
        } else {
            1
        };
        pixels(&rx, n, 10 * sub, |x, y| {
            (y < 10 * sub).then(|| test_pixel(c, x, y) << 4)
        });
    }
    assert!(out.images.iter().any(|i| i.key == "xb_natural"));
}

#[test]
fn avhrr_channels_and_maps() {
    let (rx, out) = via_cadu(Profile::MetopDump, 400);
    assert_eq!(rx.inst.sat, "MetOp-B");
    for c in 0..5 {
        pixels(&rx, &format!("AVHRR {}", c + 1), 10, |x, y| {
            Some((test_pixel(c, x, y) >> 2) << 6)
        });
    }
    let keys: Vec<&str> = out.images.iter().map(|i| i.key.as_str()).collect();
    assert!(
        keys.contains(&"xb_cloudtop") && keys.contains(&"xb_sst"),
        "{keys:?}"
    );
}

#[test]
fn amsr2_tirs_vegetation_channels() {
    let (rx, _) = via_cadu(Profile::GcomW1, 400);
    for c in [0usize, 7, 19] {
        pixels(&rx, &format!("AMSR2 {}", c + 1), 8, |x, y| {
            (x < 243 && y < 20).then(|| test_pixel(c, x, y) << 4)
        });
    }
    let (rx, _) = via_cadu(Profile::LandsatX, 400);
    pixels(&rx, "TIRS 1", 8, |x, y| Some(test_pixel(0, x, y) << 4));
    let (rx, _) = via_cadu(Profile::ProbaS, 300);
    pixels(&rx, "VEG-1 1", 8, |x, y| Some(test_pixel(0, x, y) << 4));
}

#[test]
fn metimage_channels() {
    let (rx, _) = via_cadu(Profile::MetopSg, 12_000);
    assert_eq!(rx.inst.sat, "MetOp-SG A1");
    for c in [0usize, 7, 13] {
        pixels(&rx, &format!("METimage {}", c + 1), 24, |x, y| {
            Some(test_pixel(c, x, y) << 4)
        });
    }
}
