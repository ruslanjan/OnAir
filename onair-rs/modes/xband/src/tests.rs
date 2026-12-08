// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! End-to-end tests: the generator through the receiver for every link, the CADU layer, the instruments
//! against the test picture, bad input.

use crate::instr::test_pixel;
use crate::link::{ALL, Fec, Profile};
use crate::rx::XbandRx;
use crate::signal::{GenConfig, XbandGen, test_cadus};
use onair_core::{Complex32, Receiver, RxOutput};

struct Run {
    snr: f64,
    cfo: f64,
    ppm: f64,
    amb: u32,
    secs: f64,
    block: usize,
}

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

fn run(p: Profile, r: &Run) -> (XbandRx, RxOutput) {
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
fn secs_for(p: Profile, frames: f64) -> f64 {
    let l = p.link();
    let bits = match p {
        Profile::Oceansat2 => 737_760.0 * 2.0,
        Profile::Dmsp => 150.0,
        Profile::Kanopus => 24_576.0,
        _ => l.cadu as f64 * 8.0 * if l.fec == Fec::Conv { 2.0 } else { 1.0 },
    };
    let syms = bits / if l.md == crate::link::Mod::Bpsk { 1.0 } else { 2.0 };
    let acq = (1 << 17) as f64 * 1.3 / l.sample_rate * (l.sample_rate / (4.0 * l.symbol_rate)).floor().max(1.0);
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
        let (rx, out) = run(p, &Run { secs: secs_for(p, frames), ..Default::default() });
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
