// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::NR_RATE;
use super::phy::GenCell;
use super::rx::NrReceiver;
use super::testsig::{NrGen, Placed, default_scene};
use crate::util::testing::{Run, feed, garbage, generate};
use rusty_air_sdr_core::{Decode, Receiver};

fn cell(pci: usize, scs: u32, lmax: usize, sfn: usize) -> GenCell {
    let mut g = GenCell::new(pci, scs, lmax, sfn);
    g.mib.k_ssb = 7;
    g.mib.coreset0 = 10;
    g.mib.ss0 = 3;
    g.mib.dmrs_type_a_pos = 3;
    g.seed = 9 + pci as u64;
    g
}

fn placed(cell: GenCell) -> Placed {
    Placed {
        cell,
        off_hz: 0.0,
        delay_sec: 0.0,
        gain_db: 0.0,
    }
}

struct Sc {
    cells: Vec<Placed>,
    snr: f64,
    cfo: f64,
    ppm: f64,
    tune: f64,
    sec: f64,
}

fn run(s: &Sc, blocks: &[usize], seed: u64) -> Run {
    let mut g = NrGen::new(s.cells.clone(), NR_RATE, s.snr, s.cfo, s.ppm, seed);
    let iq = generate(&mut g, (NR_RATE * s.sec) as usize);
    let mut rx = NrReceiver::new(NR_RATE);
    if s.tune > 0.0 {
        rx.set_tuning(s.tune, 0.0);
    }
    feed(&mut rx, &iq, blocks)
}

fn f<'a>(d: &'a Decode, k: &str) -> &'a str {
    Run::field(d, k).unwrap_or("")
}

/// The decode of a cell's MIB.
fn mib_of(r: &Run, pci: usize) -> &Decode {
    let p = pci.to_string();
    r.decodes
        .iter()
        .find(|d| f(d, "pci") == p && !f(d, "sfn").is_empty())
        .unwrap_or_else(|| panic!("no MIB of PCI {pci}: {:?}", r.summaries()))
}

fn beams(r: &Run, pci: usize) -> usize {
    let t = r.table("nr_cells").expect("table");
    let row = t
        .rows
        .iter()
        .find(|row| row[3] == pci.to_string())
        .expect("row");
    row[6].split_whitespace().count()
}

#[test]
fn clean_and_noisy() {
    // one 30 kHz cell, eight beams, at 15 dB and at -5 dB SNR in the SSB band
    for (snr, cfo) in [(15.0, 0.0), (-5.0, 4e3)] {
        let r = run(
            &Sc {
                cells: vec![placed(cell(333, 30, 8, 100))],
                snr,
                cfo,
                ppm: 0.0,
                tune: 0.0,
                sec: 0.085,
            },
            &[65536],
            1,
        );
        let d = mib_of(&r, 333);
        let sfn: usize = f(d, "sfn").parse().unwrap();
        assert!((100..=104).contains(&sfn), "{snr} dB: sfn {sfn}");
        assert_eq!(
            (
                f(d, "k_ssb"),
                f(d, "coreset0"),
                f(d, "search_space0"),
                f(d, "dmrs_type_a_pos"),
                f(d, "scs_common_khz")
            ),
            ("7", "10", "3", "3", "30"),
            "{snr} dB"
        );
        let cfo_hz: f64 = f(d, "cfo_hz").parse().unwrap();
        assert!((cfo_hz - cfo).abs() < 800.0, "{snr} dB: cfo {cfo_hz}");
        assert_eq!(
            r.table("nr_cells").unwrap().rows.len(),
            1,
            "{snr} dB: {:?}",
            r.summaries()
        );
        if snr > 10.0 {
            assert_eq!(beams(&r, 333), 8);
        }
    }
}

#[test]
fn two_cells_offsets_tuned() {
    // two cells on one raster point (the second 3 dB weaker, 1.7 ms later), +23 kHz carrier offset, 10 ppm clock,
    // 3 dB SNR, tuned to n78 GSCN 7875
    let r = run(
        &Sc {
            cells: default_scene(),
            snr: 3.0,
            cfo: 23e3,
            ppm: 10.0,
            tune: 3541.44e6,
            sec: 0.085,
        },
        &[65536],
        2,
    );
    for pci in [501, 1007] {
        let d = mib_of(&r, pci);
        assert_eq!((f(d, "gscn"), f(d, "band")), ("7875", "n78"));
        let cfo: f64 = f(d, "cfo_hz").parse().unwrap();
        assert!((cfo - 23e3).abs() < 800.0, "PCI {pci}: cfo {cfo}");
    }
    assert_eq!(f(mib_of(&r, 1007), "ssb_index"), "4");
    assert_eq!(f(mib_of(&r, 501), "k_ssb"), "4");
    // under the stronger cell, the beams of 1007 within 6 dB of its best are measured
    assert!(beams(&r, 1007) >= 3);
    assert_eq!(beams(&r, 501), 8);
}

#[test]
fn fifteen_khz_lmax4() {
    // a 15 kHz Lmax-4 cell starting in its second half frame with a 5 ms SSB period, -9 kHz, -5 ppm, 3 dB
    let mut g = cell(222, 15, 4, 300);
    g.mib.hrf = true;
    g.period_ms = 5;
    let r = run(
        &Sc {
            cells: vec![placed(g)],
            snr: 3.0,
            cfo: -9e3,
            ppm: -5.0,
            tune: 0.0,
            sec: 0.085,
        },
        &[65536],
        3,
    );
    let d = mib_of(&r, 222);
    assert_eq!(f(d, "scs_khz"), "15");
    assert_eq!(f(d, "scs_common_khz"), "15");
    let i: usize = f(d, "ssb_index").parse().unwrap();
    assert!(i < 4);
    assert_eq!(beams(&r, 222), 4);
    // the 30 kHz search finds nothing of it
    assert!(
        r.decodes.iter().all(|d| f(d, "scs_khz") == "15"),
        "{:?}",
        r.summaries()
    );
}

#[test]
fn noise_gives_nothing() {
    let mut g = NrGen::new(Vec::new(), NR_RATE, 0.0, 0.0, 0.0, 7);
    let mut iq = generate(&mut g, (NR_RATE * 0.085) as usize);
    for (i, v) in iq.iter_mut().enumerate() {
        let a = 0.1 * i as f32;
        *v += rusty_air_sdr_core::Complex32::new(0.05 * a.cos(), 0.05 * a.sin());
    }
    let mut rx = NrReceiver::new(NR_RATE);
    let r = feed(&mut rx, &iq, &[65536]);
    assert!(r.decodes.is_empty(), "{:?}", r.summaries());
}

#[test]
fn block_sizes_same() {
    let sc = Sc {
        cells: default_scene(),
        snr: 10.0,
        cfo: 1e3,
        ppm: 0.0,
        tune: 0.0,
        sec: 0.085,
    };
    let a = run(&sc, &[65536], 4).summaries();
    let b = run(&sc, &[1, 37, 4096], 4).summaries();
    assert_eq!(a, b);
    assert!(a.len() >= 2, "{a:?}");
}

#[test]
fn no_panic_on_garbage() {
    garbage(&mut NrReceiver::new(NR_RATE));
    let mut rx = NrReceiver::new(NR_RATE);
    rx.set_tuning(f64::NAN, 1.0);
    garbage(&mut rx);
}

#[test]
fn ssb_beside_the_centre_without_a_frequency() {
    // a 15 kHz SSB 450 kHz below the centre of a capture whose frequency is not known (a recording): no raster
    let mut p = placed(cell(44, 15, 4, 300));
    p.off_hz = -450e3;
    let r = run(
        &Sc {
            cells: vec![p],
            snr: 6.0,
            cfo: -3e3,
            ppm: 0.0,
            tune: 0.0,
            sec: 0.085,
        },
        &[65536],
        7,
    );
    let d = mib_of(&r, 44);
    let cfo_hz: f64 = f(d, "cfo_hz").parse().unwrap();
    assert!((cfo_hz + 3e3).abs() < 800.0, "cfo {cfo_hz}");
    let t = r.table("nr_cells").unwrap();
    assert_eq!(t.rows.len(), 1, "{:?}", r.summaries());
    assert_eq!(t.rows[0][0], "-450.0");
    // and with a dial that puts raster points into the channel, none of them at the SSB
    let mut p = placed(cell(44, 15, 4, 300));
    p.off_hz = -450e3;
    let r = run(
        &Sc {
            cells: vec![p],
            snr: 6.0,
            cfo: 0.0,
            ppm: 0.0,
            tune: 3541.44e6,
            sec: 0.085,
        },
        &[65536],
        8,
    );
    mib_of(&r, 44);
}
