// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::synth::{GenConfig, InmsatGen};
use super::*;
use rusty_air_sdr_core::{Decode, Generator};

fn run(cfg: GenConfig, secs: f64, block: usize) -> (Vec<Decode>, InmsatRx, RxOutput) {
    let mut g = InmsatGen::new(ID, RATE, cfg);
    let mut rx = InmsatRx::new();
    rx.set_tuning(DEFAULT_HZ, 0.0);
    let mut out = RxOutput::default();
    let mut last = RxOutput::default();
    let mut decodes = Vec::new();
    let total = (secs * RATE) as usize;
    let mut buf = vec![C::default(); 65536];
    let mut done = 0;
    while done < total {
        let n = buf.len().min(total - done);
        g.generate(&mut buf[..n]);
        for c in buf[..n].chunks(block) {
            out.clear();
            rx.process(c, &mut out);
            decodes.append(&mut out.decodes);
            if !out.tables.is_empty() {
                last.tables = std::mem::take(&mut out.tables);
            }
        }
        done += n;
    }
    (decodes, rx, last)
}

fn field<'a>(d: &'a Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|(a, _)| a == k)
        .map(|(_, b)| b.as_str())
        .unwrap_or("")
}

#[test]
fn generator_decodes_every_carrier() {
    let (d, rx, last) = run(GenConfig::default(), 40.0, 65536);
    for x in &d {
        eprintln!("{}", x.summary);
    }
    eprintln!("{}", rx.status().text);
    let acars: Vec<_> = d.iter().filter(|x| field(x, "type") == "ACARS").collect();
    for rate in ["600", "1200", "10500"] {
        assert!(
            acars.iter().any(|x| field(x, "bit_rate") == rate),
            "no ACARS at {rate}"
        );
    }
    assert!(acars.iter().any(|x| x.position.is_some()));
    // both 10500 bit/s channels (the centre group and the one 552 kHz below)
    let ch = rx.aero().channel_list();
    assert!(
        ch.iter().filter(|c| c.1 == 10500 && c.2 >= 2).count() >= 2,
        "{ch:?}"
    );
    // both Inmarsat-C channels decode frames, and the NCS gives at least one message
    let ok: Vec<_> = rx
        .inmc()
        .chans
        .iter()
        .filter(|c| c.1.stats.frames_ok >= 1)
        .collect();
    assert!(ok.len() >= 2, "{}", rx.status().text);
    assert!(d.iter().any(|x| field(x, "type") == "EGC"));
    let carriers = last
        .tables
        .iter()
        .find(|t| t.key == "inmsat_carriers")
        .map(|t| t.rows.clone())
        .unwrap_or_default();
    assert!(carriers.iter().any(|r| r[5] == "Inmarsat-C"));
    assert!(carriers.iter().filter(|r| r[5] == "Aero P").count() >= 4);
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let s = |d: Vec<Decode>| d.into_iter().map(|x| x.summary).collect::<Vec<_>>();
    let a = s(run(GenConfig::default(), 5.0, 4096).0);
    assert!(a.len() >= 2, "{a:?}");
    assert_eq!(a, s(run(GenConfig::default(), 5.0, 37).0));
    assert_eq!(a, s(run(GenConfig::default(), 5.0, 1).0));
}

#[test]
fn bad_input_and_noise() {
    let mut rx = InmsatRx::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    rx.process(&vec![C::new(f32::NAN, f32::INFINITY); 100_000], &mut out);
    rx.process(&vec![C::new(1.0, 0.0); 500_000], &mut out);
    let mut nz = crate::util::Noise::new(8);
    let mut x = vec![C::default(); (3.0 * RATE) as usize];
    for v in x.iter_mut() {
        *v = C::new(
            (nz.uniform() * 2.0 - 1.0) as f32 * 1e5,
            (nz.uniform() * 2.0 - 1.0) as f32,
        );
    }
    rx.process(&x, &mut out);
    x.iter_mut().for_each(|v| *v = C::default());
    nz.add_sigma(&mut x, 0.1);
    rx.process(&x, &mut out);
    assert!(out.decodes.is_empty());
    let _ = rx.status();
    rx.reset();
}
