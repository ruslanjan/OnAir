// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! End to end: a mode's test signal is moved to a 2.4 MS/s recording at an
//! offset from the centre, written as cu8 (like an RTL-SDR file), and the CLI
//! must decode it through the real engine (spectrum, mixer, resampler, receiver).

use rusty_air_sdr_core::{Complex32, ModeId};
use rusty_air_sdr_dsp::{Mixer, Resampler};
use rusty_air_sdr_modes::registry;
use rusty_air_sdr_source::{IqFormat, IqWriter};
use std::process::Command;

const RATE: f64 = 2_400_000.0;

fn record(mode: ModeId, seconds: f64, offset: f64, path: &std::path::Path) {
    let mut generator = registry::generator(mode).unwrap();
    let in_rate = registry::info(mode).unwrap().sample_rate;
    let mut up = Resampler::new(in_rate, RATE);
    let mut mix = Mixer::new(RATE, offset);
    let mut w = IqWriter::create(path, IqFormat::Cu8).unwrap();
    let total = (seconds * in_rate) as usize;
    let mut block = vec![Complex32::default(); 4096];
    let mut hi = Vec::new();
    let mut shifted = Vec::new();
    let mut done = 0;
    while done < total {
        generator.generate(&mut block);
        up.process(&block, &mut hi);
        mix.process(&hi, &mut shifted);
        w.write(&shifted).unwrap();
        done += block.len();
    }
    w.finish().unwrap();
}

fn decode(mode: ModeId, name: &str, seconds: f64, offset: f64) -> usize {
    let dir = std::env::temp_dir().join(format!("rusty-air-sdr-e2e-{}-{name}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let p = dir.join("rec.cu8");
    record(mode, seconds, offset, &p);
    let o = Command::new(env!("CARGO_BIN_EXE_rustyairsdr-cli"))
        .args([
            "--mode",
            name,
            "--file",
            p.to_str().unwrap(),
            "--rate",
            "2400000",
            "--json",
        ])
        .args(["--offset", &offset.to_string()])
        .output()
        .unwrap();
    std::fs::remove_dir_all(&dir).ok();
    let err = String::from_utf8_lossy(&o.stderr);
    assert!(o.status.success(), "{err}");
    let n = String::from_utf8_lossy(&o.stdout)
        .lines()
        .filter(|l| l.contains("\"type\":\"decode\""))
        .count();
    eprintln!("{name}: {n} decodes; {err}");
    n
}

#[test]
fn ais_file_at_offset() {
    assert!(decode(ModeId("ais"), "ais", 4.0, 300_000.0) >= 30);
}

#[test]
fn aprs_file_at_offset() {
    assert!(decode(ModeId("aprs"), "aprs", 10.0, -200_000.0) >= 6);
}

#[test]
fn pocsag_file_at_offset() {
    assert!(decode(ModeId("pocsag"), "pocsag", 10.0, 150_000.0) >= 5);
}

#[test]
fn acars_file_at_offset() {
    assert!(decode(ModeId("acars"), "acars", 10.0, -450_000.0) >= 5);
}

#[test]
fn fm_rds_file_at_offset() {
    // RDS PS and RT each give one decode when complete
    assert!(decode(ModeId("fm"), "fm", 10.0, 500_000.0) >= 1);
}

#[test]
fn adsb_file_resampled() {
    // 2 MS/s signal in a 2.4 MS/s file: the engine resamples 2.4 -> 2 MS/s
    assert!(decode(ModeId("adsb"), "adsb", 4.0, 0.0) >= 40);
}
