// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::NBIOT_RATE;
use super::rx::NbiotReceiver;
use super::testsig::NbiotGen;
use crate::util::testing::{Run, feed, garbage, generate};
use rusty_air_sdr_core::Decode;

fn run(scene: usize, snr: f64, cfo: f64, ppm: f64, blocks: &[usize]) -> Run {
    let mut g = NbiotGen::new(scene, NBIOT_RATE, snr, cfo, ppm, 7 + scene as u64);
    let iq = generate(&mut g, (NBIOT_RATE * 1.02) as usize);
    feed(&mut NbiotReceiver::new(NBIOT_RATE), &iq, blocks)
}

fn f<'a>(d: &'a Decode, k: &str) -> &'a str {
    Run::field(d, k).unwrap_or("")
}

fn sib1(r: &Run) -> &Decode {
    r.decodes
        .iter()
        .find(|d| !f(d, "tac").is_empty())
        .unwrap_or_else(|| panic!("no SIB1-NB: {:?}", r.summaries()))
}

#[test]
fn scenes() {
    // standalone 1 port (+2.5 kHz raster), guard band 2 ports with the Rel-14 NPBCH rotation (-7.5 kHz), in-band
    // same PCI, in-band other PCI with 4 CRS ports: clean, and at 0 dB SNR per resource element
    for (scene, pci, mode, tac, cell, band) in [
        (0, "100", "standalone", "6699", "1193046", "8"),
        (1, "250", "guard band", "11068", "2311527", "20"),
        (2, "17", "in-band (same PCI)", "15437", "3430008", "3"),
        (3, "400", "in-band (other PCI)", "19806", "4548489", "20"),
    ] {
        for snr in [99.0, 0.0] {
            let r = run(scene, snr, 0.0, 0.0, &[65536]);
            let d = sib1(&r);
            assert_eq!(
                (
                    f(d, "pci"),
                    f(d, "mode"),
                    f(d, "tac"),
                    f(d, "cell_identity"),
                    f(d, "band"),
                    f(d, "plmn")
                ),
                (pci, mode, tac, cell, band, "001-01"),
                "scene {scene} at {snr} dB"
            );
            assert_eq!(
                f(d, "npbch_rel14_rotation"),
                if scene % 2 == 1 { "true" } else { "false" }
            );
        }
    }
}

#[test]
fn offsets() {
    // +-5 kHz on top of the raster offset, +-20 ppm clock, at 3 dB
    for (cfo, ppm) in [(5e3, 20.0), (-5e3, -20.0)] {
        let r = run(0, 3.0, cfo, ppm, &[65536]);
        let d = sib1(&r);
        let c: f64 = f(d, "cfo_hz").parse().unwrap();
        assert!((c - cfo - 2.5e3).abs() < 100.0, "cfo {c}");
    }
}

#[test]
fn noise_gives_nothing() {
    let mut rng = crate::util::Rng::new(3);
    let iq: Vec<_> = (0..(NBIOT_RATE * 1.02) as usize)
        .map(|_| rng.noise(0.1))
        .collect();
    let r = feed(&mut NbiotReceiver::new(NBIOT_RATE), &iq, &[65536]);
    assert!(r.decodes.is_empty(), "{:?}", r.summaries());
}

#[test]
fn block_sizes_same() {
    let a = run(1, 5.0, 1e3, 0.0, &[65536]).summaries();
    let b = run(1, 5.0, 1e3, 0.0, &[1, 37, 4096]).summaries();
    assert_eq!(a, b);
    assert!(!a.is_empty());
}

#[test]
fn no_panic_on_garbage() {
    garbage(&mut NbiotReceiver::new(NBIOT_RATE));
}
