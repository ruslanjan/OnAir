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

/// A slower copy of a DVB-S2 link (1 Msym/s at 2 Msample/s): `secs` of signal in blocks of `block`.
fn s2(
    p: Profile,
    esn0: f64,
    cfo: f64,
    ppm: f64,
    secs: f64,
    block: usize,
) -> (u64, Vec<Decode>, RxOutput) {
    use crate::s2::{S2Gen, S2Receiver};
    let (fs, sym) = (2e6, 1e6);
    let id = ModeId("test");
    let mut g = S2Gen::with(id, p, fs, sym, esn0, cfo, ppm);
    let mut rx = S2Receiver::with_symbol_rate(id, p, fs, sym);
    let (d, o) = run(&mut g, &mut rx, (secs * fs) as usize, block);
    eprintln!("{p:?}: {} CADUs, {}", rx.cadus(), rx.status().text);
    (rx.cadus(), d, o)
}

#[test]
fn grb_dvbs2() {
    let (n, d, o) = s2(Profile::Grb, 8.0, 30e3, 30.0, 1.5, 4096);
    assert!(n > 100, "{n} CADUs");
    let blocks = d
        .iter()
        .filter(|d| d.summary.contains("ABI CONUS channel 13: block"))
        .count();
    let meta = d
        .iter()
        .filter(|d| d.summary.contains("GRB information"))
        .count();
    assert!(blocks >= 5 && meta >= 5, "{blocks} blocks, {meta} metadata");
    let img = o
        .images
        .iter()
        .rev()
        .find(|i| i.key == "grb_0bc")
        .expect("CONUS picture");
    assert_eq!((img.width, img.height), (1250, 750));
    // the generator's pattern, every other pixel of the full-resolution block
    let v = |x: usize, y: usize| ((((x ^ y) * 91) & 0xFFF) >> 4) as u8;
    let mut near = 0;
    for (x, y) in [(1usize, 1usize), (5, 3), (20, 7), (31, 2)] {
        let got = img.rgba[(y * img.width as usize + x) * 4];
        near += (got.abs_diff(v(2 * x, 2 * y)) <= 1) as usize;
    }
    assert_eq!(near, 4, "picture content");
    assert!(o.tables.iter().any(|t| t.key == "apids"));
}

#[test]
fn uhrit_dvbs2() {
    let (n, d, _) = s2(Profile::Uhrit, 10.0, -40e3, -30.0, 1.0, 4096);
    assert!(n > 60, "{n} CADUs");
    let files: Vec<_> = d
        .iter()
        .filter_map(|d| d.fields.iter().find(|f| f.0 == "file").map(|f| f.1.clone()))
        .collect();
    assert!(files.len() >= 10, "{files:?}");
    assert!(
        files.iter().all(|f| f.starts_with("IMG_TEST_")),
        "{files:?}"
    );
}

#[test]
fn s2_block_sizes() {
    let mut res = Vec::new();
    for b in [1usize, 37, 4096] {
        let (_, d, _) = s2(Profile::Uhrit, 12.0, 0.0, 0.0, 0.5, b);
        res.push(d.iter().map(|d| d.fields.clone()).collect::<Vec<_>>());
    }
    assert!(!res[0].is_empty());
    assert_eq!(res[0], res[1]);
    assert_eq!(res[0], res[2]);
}

#[test]
fn j2k_round_trip() {
    let (w, h) = (64, 16);
    let px: Vec<u16> = (0..w * h)
        .map(|i| ((((i % w) ^ (i / w)) * 91) & 0xFFF) as u16)
        .collect();
    let code = crate::j2kenc::encode_lossless(&px, w, h, 12, 3);
    let (dw, dh, d) = crate::s2::j2k_decode(&code).expect("decodes");
    assert_eq!((dw, dh), (w, h));
    for i in 0..w * h {
        assert!(
            d[i].abs_diff((px[i] >> 4) as u8) <= 1,
            "pixel {i}: {} vs {}",
            d[i],
            px[i] >> 4
        );
    }
    let _ = crate::s2::j2k_decode(&code[..code.len() / 2]);
    assert!(crate::s2::j2k_decode(&[0xFF, 0x4F, 0xFF, 0x51, 0, 0]).is_none());
}

fn qo(
    fs: f64,
    c: crate::qo100::Qo100GenCfg,
    rx_lo: &str,
    secs: f64,
    block: usize,
) -> (crate::qo100::Qo100Receiver, Vec<Decode>, RxOutput) {
    use crate::qo100::*;
    let mut g = Qo100Gen::new(fs, c);
    let mut rx = Qo100Receiver::new(fs);
    rx.set_param("lo", rx_lo).unwrap();
    let (d, o) = run(&mut g, &mut rx, (secs * fs) as usize, block);
    eprintln!("{} | {}", rx.status().text, rx.plain_status());
    (rx, d, o)
}

#[test]
fn qo100_beacon_lock() {
    use crate::qo100::*;
    for lo in ["9750", "10600"] {
        let c = Qo100GenCfg {
            lo: lo.parse::<f64>().unwrap() * 1e6,
            err_offset_hz: -4000.0,
            ..Default::default()
        };
        let truth = c.err_hz(5.0);
        let (rx, d, o) = qo(2.5e6, c, lo, 5.0, 4096);
        let e = rx.lnb_error().expect("locked");
        eprintln!(
            "LO {lo}: LNB error {e:.1} Hz, truth {truth:.1} Hz, {} signals",
            rx.signals().len()
        );
        assert_eq!(rx.state(), 2);
        assert!((e - truth).abs() < 15.0, "{e} vs {truth}");
        assert!(d.iter().any(|d| d.fields.iter().any(|f| f.1 == "lock")));
        let tc = rx
            .signals()
            .iter()
            .find(|s| (s.rf - TEST_CARRIER_HZ).abs() < 200.0)
            .expect("test carrier");
        assert!((tc.rf - TEST_CARRIER_HZ).abs() < 60.0, "{}", tc.rf);
        assert!(rx.beacons()[1].found, "PSK beacon");
        // the SSB stations' tones (650 Hz and more apart: listed one by one)
        let tones = rx
            .signals()
            .iter()
            .filter(|s| SSB_DIALS_HZ.iter().any(|&d| s.rf > d && s.rf < d + 2300.0))
            .count();
        assert!(tones >= 8, "{tones} SSB tones");
        assert!(
            o.tables
                .iter()
                .any(|t| t.key == "signals" && !t.rows.is_empty())
        );
    }
}

#[test]
fn qo100_whole_downlink_datv() {
    use crate::qo100::*;
    let (rx, _, o) = qo(10e6, Qo100GenCfg::default(), "9750", 3.0, 8192);
    for d in rx.datv() {
        eprintln!(
            "DATV {:.3} MHz bw {:.0} kHz sym {:.0} k {:.1} dB {}",
            d.rf / 1e6,
            d.bw3 / 1e3,
            d.sym / 1e3,
            d.snr_db,
            d.looks_dvbs
        );
    }
    assert_eq!(rx.state(), 2);
    let b = rx.datv().iter().find(|d| d.beacon).expect("DATV beacon");
    assert!((b.rf - DATV_BEACON_HZ).abs() < 30e3 && (b.sym - DATV_BEACON_SYM).abs() < 0.2e6);
    let d2 = rx
        .datv()
        .iter()
        .find(|d| (d.rf - DATV2_HZ).abs() < 30e3)
        .expect("333 ksym/s carrier");
    assert!((d2.sym - DATV2_SYM).abs() < 60e3, "{}", d2.sym);
    assert!((b.iff - if_of(DATV_BEACON_HZ - SYNTH_ERR_HZ, 9750e6)).abs() < 40e3);
    assert!(o.tables.iter().any(|t| t.key == "datv"));
}

#[test]
fn qo100_listen_and_dropout() {
    use crate::qo100::*;
    use onair_dsp::goertzel::tone_amplitude;
    let c = Qo100GenCfg {
        drop_at: 3.5,
        drop_sec: 4.0,
        ..Default::default()
    };
    let fs = 2.5e6;
    let mut g = Qo100Gen::new(fs, c.clone());
    let mut rx = Qo100Receiver::new(fs);
    rx.set_param("listen", "true").unwrap();
    rx.set_param("dial_mhz", "10489.540").unwrap();
    let mut buf = vec![Complex32::default(); 8192];
    let mut out = RxOutput::default();
    let (mut audio, mut events, mut held) = (Vec::new(), Vec::new(), false);
    for _ in 0..(10.0 * fs / 8192.0) as usize {
        g.generate(&mut buf);
        out.clear();
        rx.process(&buf, &mut out);
        events.append(&mut out.decodes);
        if let Some(a) = out.audio.take() {
            assert_eq!(a.rate, 48_000);
            audio.extend(a.samples);
        }
        held |= rx.state() == 3;
    }
    eprintln!("{}", rx.status().text);
    // audio of the first station (tones 450, 1100, 2100 Hz over its dial), once the correction is in
    let a = &audio[audio.len() - 96_000..];
    let (t1, t2, off) = (
        tone_amplitude(a, 48e3, 1100.0),
        tone_amplitude(a, 48e3, 2100.0),
        tone_amplitude(a, 48e3, 1600.0),
    );
    eprintln!("tones {t1:.4} {t2:.4}, between {off:.4}");
    assert!(t1 > 5.0 * off && t2 > 5.0 * off);
    assert!(held, "held while the beacons were off");
    assert!(
        events
            .iter()
            .any(|d| d.fields.iter().any(|f| f.1 == "lost"))
    );
    assert_eq!(rx.state(), 2, "locked again");
    assert!((rx.lnb_error().unwrap() - c.err_hz(10.0)).abs() < 20.0);
}

#[test]
fn qo100_block_sizes() {
    let mut res = Vec::new();
    for b in [1usize, 37, 4096] {
        let (_, d, _) = qo(2.5e6, crate::qo100::Qo100GenCfg::default(), "9750", 3.0, b);
        res.push(d.iter().map(|d| d.fields.clone()).collect::<Vec<_>>());
    }
    assert!(!res[0].is_empty());
    assert_eq!(res[0], res[1]);
    assert_eq!(res[0], res[2]);
}

fn psk(
    c: crate::pskrx::PskGenCfg,
    sync: &str,
    scr: &str,
    diff: &str,
    secs: f64,
    block: usize,
) -> (
    crate::pskrx::PskReceiver,
    Vec<Decode>,
    Vec<crate::pskd::Bits>,
) {
    use crate::pskrx::*;
    let fs = RATE;
    let mut g = PskGen::new(fs, c);
    let mut rx = PskReceiver::new(fs);
    rx.set_param("sync", sync).unwrap();
    rx.set_param("scrambler", scr).unwrap();
    rx.set_param("diff", diff).unwrap();
    let (d, _) = run(&mut g, &mut rx, (secs * fs) as usize, block);
    eprintln!("{} | cfo {:+.1} Hz", rx.status().text, rx.cfo_hz());
    if let Some(a) = rx.analysis() {
        eprintln!("{:?}", a.log);
    }
    let p = g.payloads.clone();
    (rx, d, p)
}

/// Frames whose bits are one of the payloads sent.
fn psk_frames_ok(d: &[Decode], payloads: &[crate::pskd::Bits]) -> usize {
    let packed: Vec<String> = payloads
        .iter()
        .map(|p| {
            crate::pskd::pack_bits(p)
                .iter()
                .map(|b| format!("{b:02X}"))
                .collect()
        })
        .collect();
    d.iter()
        .filter(|d| {
            d.fields
                .iter()
                .any(|f| f.0 == "hex" && packed.contains(&f.1))
        })
        .count()
}

#[test]
fn psk_demodulator_orders() {
    use crate::pskd::{Diff, Order, Scrambler};
    use crate::pskrx::PskGenCfg;
    let cases = [
        (
            Order::Bpsk,
            1200.0,
            Diff::None,
            Scrambler::None,
            "none",
            "none",
            10.0,
            1500.0,
        ),
        (
            Order::Qpsk,
            9600.0,
            Diff::None,
            Scrambler::Ccsds,
            "CCSDS",
            "none",
            12.0,
            -8000.0,
        ),
        (
            Order::Psk8,
            4800.0,
            Diff::None,
            Scrambler::None,
            "none",
            "none",
            18.0,
            3000.0,
        ),
        (
            Order::Bpsk,
            2400.0,
            Diff::NrzM,
            Scrambler::G3ruh,
            "G3RUH",
            "NRZ-M",
            10.0,
            -20000.0,
        ),
        (
            Order::Oqpsk,
            4800.0,
            Diff::None,
            Scrambler::None,
            "none",
            "none",
            16.0,
            800.0,
        ),
    ];
    for (o, baud, diff, scr, s, df, snr, cfo) in cases {
        let c = PskGenCfg {
            order: o,
            baud,
            diff,
            scr,
            snr_db: snr,
            cfo_hz: cfo,
            clock_ppm: 50.0,
            ..Default::default()
        };
        let (rx, d, p) = psk(c, "1ACFFC1D", s, df, 4.0, 4096);
        let ok = psk_frames_ok(&d, &p);
        eprintln!(
            "{o:?} {baud} Bd at {snr} dB: {ok} frames right of {}",
            d.len()
        );
        assert!(rx.locked() && rx.order() == o, "{o:?}");
        assert!((rx.baud() - baud).abs() < 0.01 * baud);
        assert!(
            (rx.cfo_hz() - cfo).abs() < 0.02 * baud + 20.0,
            "{}",
            rx.cfo_hz()
        );
        assert!(ok >= 2, "{o:?}: {ok} frames");
    }
}

#[test]
fn psk_doppler_and_block_sizes() {
    use crate::pskrx::PskGenCfg;
    // a satellite's Doppler ramp (as the C++ test: 4800 Bd, 150 Hz/s), and a narrow signal in the 200 kHz span (the zoom)
    let c = PskGenCfg {
        baud: 4800.0,
        snr_db: 16.0,
        doppler: 150.0,
        ..Default::default()
    };
    let (rx, d, p) = psk(c, "1ACFFC1D", "none", "none", 6.0, 4096);
    assert!(rx.locked());
    assert!(psk_frames_ok(&d, &p) >= 10);
    let c = PskGenCfg {
        baud: 300.0,
        snr_db: 16.0,
        cfo_hz: 4000.0,
        ..Default::default()
    };
    let (rx, d, p) = psk(c, "1ACFFC1D", "none", "none", 10.0, 4096);
    assert!(rx.locked() && (rx.baud() - 300.0).abs() < 3.0);
    assert!(psk_frames_ok(&d, &p) >= 1);
    // noise alone never locks
    let mut g = crate::pskrx::PskGen::new(
        crate::pskrx::RATE,
        PskGenCfg {
            snr_db: -60.0,
            ..Default::default()
        },
    );
    let mut rx = crate::pskrx::PskReceiver::new(crate::pskrx::RATE);
    let _ = run(&mut g, &mut rx, (4.0 * crate::pskrx::RATE) as usize, 4096);
    assert!(!rx.locked());
    let mut res = Vec::new();
    for b in [1usize, 37, 4096] {
        let c = PskGenCfg {
            baud: 2400.0,
            snr_db: 14.0,
            cfo_hz: 500.0,
            ..Default::default()
        };
        let (_, d, _) = psk(c, "1ACFFC1D", "none", "none", 3.0, b);
        res.push(d.iter().map(|d| d.fields.clone()).collect::<Vec<_>>());
    }
    assert!(res[0].len() > 1);
    assert_eq!(res[0], res[1]);
    assert_eq!(res[0], res[2]);
}
