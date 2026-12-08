// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use crate::sim::{GpsSim, SimConfig};
use crate::nav::ecef_to_lla;
use crate::rx::GpsRx;
use onair_core::{Complex32, Receiver, RxOutput};

/// Run `secs` seconds of the simulation through a receiver in blocks of `block`.
fn run(cfg: SimConfig, secs: f64, block: usize) -> (GpsRx, Vec<onair_core::Decode>, GpsSim) {
    let mut sim = GpsSim::new(cfg);
    let mut rx = GpsRx::new();
    let mut buf = vec![Complex32::new(0.0, 0.0); block];
    let mut out = RxOutput::default();
    let mut decodes = Vec::new();
    let total = (secs * crate::acq::FS) as usize;
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        sim.fill(&mut buf[..n]);
        out.clear();
        rx.process(&buf[..n], &mut out);
        decodes.append(&mut out.decodes);
        done += n;
    }
    (rx, decodes, sim)
}

#[test]
fn acquires_and_tracks() {
    let (rx, _, sim) = run(SimConfig::default(), 2.0, 4096);
    let ch = rx.channels();
    eprintln!("{ch:?}");
    for s in sim.sats() {
        eprintln!("sim PRN {} cn0 {:.1} el {:.1}", s.eph.prn, s.cn0, s.el);
    }
    assert_eq!(ch.len(), sim.sats().len());
}

fn pos_error(rx: &GpsRx, sim: &GpsSim) -> f64 {
    let f = rx.fix().expect("a fix");
    let t = sim.rx_ecef();
    let e = ((f.pos[0] - t[0]).powi(2) + (f.pos[1] - t[1]).powi(2) + (f.pos[2] - t[2]).powi(2)).sqrt();
    let (la, lo, h) = ecef_to_lla(&f.pos);
    eprintln!("fix {la:.6} {lo:.6} {h:.1} err {e:.2} m, {} sats, pdop {:.2}, drift {:.1} m/s", f.used, f.pdop, f.drift_mps);
    e
}

#[test]
fn position_fix() {
    let t = std::time::Instant::now();
    let (rx, decodes, sim) = run(SimConfig::default(), 24.0, 4096);
    eprintln!("{:.2} s", t.elapsed().as_secs_f64());
    for d in &decodes {
        eprintln!("{}", d.summary);
    }
    let e = pos_error(&rx, &sim);
    assert!(e < 30.0);
}
