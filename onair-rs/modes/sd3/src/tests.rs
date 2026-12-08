// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Generated signals through the receivers.

use crate::links::Profile;
use crate::rx::LinkReceiver;
use crate::tx::{GenCfg, LinkGen};
use onair_core::{Complex32, Decode, Generator, ModeId, Receiver, RxOutput};

pub(crate) fn run(
    g: &mut dyn Generator,
    rx: &mut dyn Receiver,
    samples: usize,
    block: usize,
) -> (Vec<Decode>, RxOutput) {
    let mut buf = vec![Complex32::default(); block.max(1)];
    let mut out = RxOutput::default();
    let mut all = RxOutput::default();
    let mut decodes = Vec::new();
    let mut done = 0;
    while done < samples {
        g.generate(&mut buf);
        out.clear();
        rx.process(&buf, &mut out);
        decodes.append(&mut out.decodes);
        all.images.append(&mut out.images);
        all.tables.append(&mut out.tables);
        all.text.append(&mut out.text);
        done += buf.len();
    }
    (decodes, all)
}

/// Frames good of a table link after `secs` of signal; the receiver at `rate`.
fn table(
    p: Profile,
    link: usize,
    rate: f64,
    cfg: GenCfg,
    secs: f64,
    block: usize,
) -> (u64, Vec<Decode>, RxOutput) {
    let id = ModeId("test");
    let mut g = LinkGen::new(id, p, rate, GenCfg { link, ..cfg });
    let mut rx = LinkReceiver::new(id, p, rate);
    rx.set_link(link);
    let (d, o) = run(&mut g, &mut rx, (secs * rate) as usize, block);
    let st = rx.status();
    eprintln!(
        "{:?} link {} ({}): {} frames, {}",
        p,
        link,
        rx.link().name,
        rx.frames_ok(),
        st.text
    );
    (rx.frames_ok(), d, o)
}

fn cfg(snr: f64, cfo: f64, ppm: f64) -> GenCfg {
    GenCfg {
        snr_db: snr,
        cfo_hz: cfo,
        clock_ppm: ppm,
        phase_deg: 33.0,
        ..GenCfg::default()
    }
}

#[test]
fn geoscan_frames() {
    let (n, d, _) = table(
        Profile::Geoscan,
        0,
        48e3,
        cfg(16.0, 1200.0, 80.0),
        2.0,
        4096,
    );
    assert!(n >= 12, "{n}");
    assert!(d.iter().all(|d| {
        d.fields
            .iter()
            .any(|(k, v)| k == "text" && v.starts_with("GEOSCN"))
    }));
}

#[test]
fn lucky7_frames() {
    let (n, d, _) = table(Profile::Lucky7, 0, 48e3, cfg(16.0, 800.0, 50.0), 2.0, 4096);
    assert!(n >= 12, "{n}");
    assert!(d.iter().all(|d| d.summary.contains("telemetry")));
}

#[test]
fn spino_frames() {
    let (n, d, _) = table(Profile::Spino, 0, 48e3, cfg(16.0, -600.0, -60.0), 3.0, 4096);
    assert!(n >= 9, "{n}");
    assert!(d.iter().all(|d| {
        d.fields
            .iter()
            .any(|(k, v)| k == "text" && v.starts_with("SPINO"))
    }));
}

#[test]
fn erminaz_frames() {
    let (n, _, _) = table(
        Profile::Erminaz,
        0,
        48e3,
        cfg(16.0, 1500.0, 60.0),
        3.0,
        4096,
    );
    assert!(n >= 9, "{n}");
}

#[test]
fn cda_links() {
    let (n, _, _) = table(Profile::Cda, 0, 250e3, cfg(9.0, 2000.0, 40.0), 1.5, 4096);
    assert!(n >= 15, "{n}");
    let (n, _, _) = table(Profile::Cda, 2, 250e3, cfg(12.0, 300.0, 30.0), 6.0, 4096);
    assert!(n >= 2, "{n}");
}

#[test]
fn mdl_frames() {
    let (n, _, _) = table(Profile::Mdl, 0, 1e6, cfg(12.0, 5000.0, 50.0), 0.3, 4096);
    assert!(n >= 20, "{n}");
}

#[test]
fn cdas_frames() {
    let (n, d, o) = table(Profile::Cdas, 0, 8e6, cfg(9.0, 20e3, 30.0), 0.06, 4096);
    assert!(n >= 20, "{n}");
    assert!(
        d.iter().all(|d| d.summary.contains("SCID 18 VCID 5")),
        "{:?}",
        d.iter().map(|d| &d.summary).collect::<Vec<_>>()
    );
    assert!(o.tables.iter().any(|t| t.key == "vcids"));
}

#[test]
fn sband_default_link() {
    let (n, _, _) = table(Profile::Sband, 0, 10e6, cfg(9.0, 50e3, 30.0), 0.05, 4096);
    assert!(n >= 8, "{n}");
}

#[test]
fn sband_coded_links() {
    // receivers at about four samples a symbol keep the test short
    for id in [
        "jason3_link",
        "uvsqsatng_s_dump_oqpsk3125",
        "hinode_s_tlm",
        "falcon9_tlm",
        "timed_dump",
        "cheops_link",
        "crew_dragon_tlm",
        "cloudsat_link",
    ] {
        let i = crate::links::SBAND.iter().position(|l| l.id == id).unwrap();
        let l = crate::links::SBAND[i];
        let rate = 4.0 * l.sym;
        let secs =
            (6.0 * l.frame_bits as f64 * if l.conv { 2.0 } else { 1.0 } / l.sym) + 40000.0 / l.sym;
        let snr = if l.md == crate::links::Mod::Fsk {
            16.0
        } else {
            9.0
        };
        let (n, _, _) = table(
            Profile::Sband,
            i,
            rate,
            cfg(snr, l.sym * 0.01, 30.0),
            secs,
            4096,
        );
        assert!(n >= 2, "{id}: {n}");
    }
}

#[test]
fn gvar_picture() {
    let (n, _, o) = table(Profile::Gvar, 0, 6e6, cfg(12.0, 10e3, 20.0), 1.6, 4096);
    assert!(n >= 10, "{n}");
    assert!(
        o.images
            .iter()
            .any(|i| i.key == "gvar_vis_ch1" && i.is_valid())
    );
    assert!(
        o.images
            .iter()
            .any(|i| i.key == "gvar_ir_ch1" && i.is_valid())
    );
}

#[test]
fn block_sizes_same_decodes() {
    let mut res = Vec::new();
    for b in [1usize, 37, 4096] {
        let (_, d, _) = table(Profile::Geoscan, 0, 48e3, cfg(14.0, 500.0, 0.0), 1.0, b);
        res.push(d.iter().map(|d| d.fields.clone()).collect::<Vec<_>>());
    }
    assert!(!res[0].is_empty());
    assert_eq!(res[0], res[1]);
    assert_eq!(res[0], res[2]);
}

#[test]
fn bad_input_never_panics() {
    for d in crate::MODES {
        let mut rx = (d.receiver)();
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        rx.process(
            &vec![Complex32::new(f32::NAN, f32::INFINITY); 70_000],
            &mut out,
        );
        let mut r = onair_mode_wxsat::util::Rng::new(5);
        let junk: Vec<Complex32> = (0..70_000).map(|_| r.cgauss(1e6)).collect();
        rx.process(&junk, &mut out);
        let _ = rx.status();
        for p in rx.params() {
            let _ = rx.set_param(&p.key, &p.value);
        }
        rx.set_tuning(f64::NAN, 0.0);
        rx.reset();
    }
}

#[test]
fn lora_satellite_pass() {
    use crate::lorasat::*;
    for (start, rate_on) in [(200.0, true), (292.0, true)] {
        let c = LoraSatGenCfg {
            pass_start: start,
            rate_on,
            snr_db: 0.0,
            ..LoraSatGenCfg::default()
        };
        let mut g = LoraSatGen::new(RATE, c.clone());
        let mut rx = LoraSatReceiver::new(RATE);
        rx.set_tuning(436.8e6, 0.0);
        let (d, o) = run(&mut g, &mut rx, (7.5 * RATE) as usize, 4096);
        eprintln!("{}", rx.status().text);
        for x in &d {
            eprintln!("{}", x.summary);
        }
        assert!(d.len() >= 2, "{}", d.len());
        for (k, x) in d.iter().enumerate() {
            assert!(
                x.summary.contains(&format!("SAT-BCN #{k:04}")),
                "{}",
                x.summary
            );
            let hz: f64 = x
                .fields
                .iter()
                .find(|f| f.0 == "doppler_hz")
                .unwrap()
                .1
                .parse()
                .unwrap();
            let want = c.pass.doppler(start + 0.1 + 3.0 * k as f64);
            assert!((hz - want).abs() < 150.0, "{hz} {want}");
        }
        assert!(o.tables.iter().any(|t| t.key == "doppler"));
    }
}
