// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The generator through the receiver: numbered test packets bit exact at stated C/N, with carrier and clock
//! offsets, echoes, the automatic detection of the configuration, multiplex frames and their tables, the TV
//! test multiplex, block sizes and bad input.

use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};
use rusty_air_sdr_mode_cmmb::defs::*;
use rusty_air_sdr_mode_cmmb::mfs::MfsGen;
use rusty_air_sdr_mode_cmmb::receiver::*;
use rusty_air_sdr_mode_cmmb::signal::*;
use rusty_air_sdr_mode_cmmb::tx::PayloadSource;

struct Run {
    rx: CmmbReceiver,
    packets: Vec<[u8; 188]>,
    out: Vec<RxOutput>,
}

fn run(
    sc: SignalConfig,
    src: PayloadSource,
    secs: f64,
    block: usize,
    settings: &[(&str, &str)],
) -> Run {
    let mut g = CmmbGen::new(sc, src);
    let mut rx = CmmbReceiver::new();
    for (k, v) in settings {
        rx.set_param(k, v).unwrap();
    }
    rx.set_capture(true);
    let total = (secs * SAMPLE_RATE) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); 50_000];
    let mut outs = Vec::new();
    let mut done = 0;
    while done < total {
        let n = buf.len().min(total - done);
        g.generate_into(&mut buf[..n]);
        for c in buf[..n].chunks(block) {
            let mut o = RxOutput::default();
            rx.process(c, &mut o);
            if !(o.decodes.is_empty()
                && o.tables.is_empty()
                && o.images.is_empty()
                && o.audio.is_none())
            {
                outs.push(o);
            }
        }
        done += n;
    }
    let packets = rx.take_captured();
    Run {
        rx,
        packets,
        out: outs,
    }
}

/// The numbered packets: all of them valid, consecutive, and enough of them after the first one.
fn expect_numbered(name: &str, r: &Run, cfg: &TxConfig, secs: f64, min_fraction: f64) {
    let mut last: Option<u32> = None;
    let mut good = 0usize;
    for p in &r.packets {
        let k = check_test_packet(p, 1).unwrap_or_else(|| panic!("{name}: a wrong packet"));
        if let Some(l) = last {
            assert_eq!(k, l + 1, "{name}: packet {k} after {l}");
        }
        last = Some(k);
        good += 1;
    }
    let per_sec = cfg.net_bitrate() / 8.0 / 188.0;
    // the first packets come out after two slots (one byte interleaver block)
    let expect = per_sec * (secs - 0.1);
    eprintln!(
        "{name}: {good} packets of about {expect:.0}; {}",
        r.rx.status().text
    );
    assert!(
        good as f64 >= min_fraction * expect,
        "{name}: {good} packets, expected about {expect:.0}"
    );
    assert!(r.rx.status().locked, "{name}: not locked");
}

#[test]
fn qpsk_3db_carrier_and_clock_offset_auto() {
    // C/N 3 dB in 8 MHz, 3 kHz carrier offset, 20 ppm clock offset, everything on auto
    let sc = SignalConfig {
        snr_db: 3.0,
        cfo_hz: 3000.0,
        sro_ppm: 20.0,
        seed: 2,
        ..Default::default()
    };
    let cfg = sc.tx;
    let r = run(sc, test_packet_source(1), 0.6, 50_000, &[]);
    expect_numbered("QPSK 1/2 RS(240,224) 3 dB", &r, &cfg, 0.6, 0.8);
    assert_eq!(r.rx.config().modulation, Modulation::Qpsk);
    assert_eq!(r.rx.config().rs, RsCode::R224);
    let st = r.rx.status();
    assert!(
        st.snr_db.unwrap() > 1.5 && st.snr_db.unwrap() < 5.0,
        "MER {:?}",
        st.snr_db
    );
    // one decode for the signal parameters
    let d: Vec<_> = r
        .out
        .iter()
        .flat_map(|o| &o.decodes)
        .filter(|d| d.summary.starts_with("CMMB QPSK"))
        .collect();
    assert_eq!(d.len(), 1);
    assert!(
        r.out
            .iter()
            .flat_map(|o| &o.tables)
            .any(|t| t.key == "cmmb_signal")
    );
    assert!(
        r.out
            .iter()
            .flat_map(|o| &o.images)
            .any(|i| i.key == "constellation" && i.is_valid())
    );
}

#[test]
fn qam16_34_12db_large_offset_scrambler_auto() {
    // a configuration the receiver has to find: 16QAM 3/4 RS(240,192), scrambler option 5, -40 kHz, -15 ppm
    let tx = TxConfig {
        modulation: Modulation::Qam16,
        rate: LdpcRate::ThreeQuarters,
        rs: RsCode::R192,
        scrambler: 5,
        ..TxConfig::default()
    };
    let sc = SignalConfig {
        tx,
        snr_db: 12.0,
        cfo_hz: -40_000.0,
        sro_ppm: -15.0,
        seed: 3,
        ..Default::default()
    };
    let r = run(sc, test_packet_source(1), 0.6, 50_000, &[]);
    expect_numbered("16QAM 3/4 RS(240,192) 12 dB", &r, &tx, 0.6, 0.6);
    // the options 2 and 5 of Table 8 have the same initial value
    let c = r.rx.config();
    assert_eq!(
        (c.modulation, c.rate, c.rs),
        (tx.modulation, tx.rate, tx.rs)
    );
    assert!(c.scrambler == 2 || c.scrambler == 5);
}

#[test]
fn bpsk_echo_fixed_settings() {
    // BPSK 1/2 RS(240,176) at 4 dB with an echo 6 dB down, 60 samples later; the settings given
    let tx = TxConfig {
        modulation: Modulation::Bpsk,
        rs: RsCode::R176,
        ..TxConfig::default()
    };
    let sc = SignalConfig {
        tx,
        snr_db: 4.0,
        echoes: vec![(6.0, 60.0)],
        seed: 4,
        ..Default::default()
    };
    let set = [
        ("modulation", "BPSK"),
        ("ldpc_rate", "1/2"),
        ("rs", "176"),
        ("scrambler", "0"),
    ];
    let r = run(sc, test_packet_source(1), 0.5, 50_000, &set);
    expect_numbered("BPSK 1/2 RS(240,176) 4 dB echo", &r, &tx, 0.5, 0.8);
}

#[test]
fn multiplex_frames_tables_and_remux() {
    // GY/T 220.2 multiplex frames, RS(240,240) (found by trying the others first)
    let tx = TxConfig {
        rs: RsCode::R240,
        ..TxConfig::default()
    };
    let sc = SignalConfig {
        tx,
        snr_db: 15.0,
        cfo_hz: 1000.0,
        seed: 5,
        ..Default::default()
    };
    let mut g = MfsGen::new();
    let src: PayloadSource = Box::new(move |v: &mut Vec<u8>| v.extend_from_slice(&g.next_frame()));
    let r = run(sc, src, 0.8, 50_000, &[]);
    assert_eq!(r.rx.config().rs, RsCode::R240);
    let m = r.rx.remux();
    assert!(m.control_seen);
    assert_eq!(m.control, MfsGen::new().control);
    assert!(m.stats[1].video_aus > 20, "{:?}", m.stats[1]);
    let tables: Vec<_> = r
        .out
        .iter()
        .flat_map(|o| &o.tables)
        .filter(|t| t.key == "cmmb_multiplex")
        .collect();
    let t = tables.last().expect("the multiplex table");
    assert!(t.title.contains("RustyAirSDR CMMB"));
    assert!(
        t.rows
            .iter()
            .any(|row| row[0] == "1" && row[4] == "H.264" && row[6] == "0x0601")
    );
    let all: Vec<String> = r
        .out
        .iter()
        .flat_map(|o| &o.decodes)
        .map(|d| d.summary.clone())
        .collect();
    assert!(
        all.iter()
            .any(|d| d.contains("CMMB network RustyAirSDR CMMB: 1 services")),
        "{all:?}"
    );
    // the remuxed stream reaches the TV front end: a service with H.264 video
    let snap = r.rx.tv().snapshot();
    assert!(
        snap.services
            .iter()
            .any(|s| s.id == 1 && s.streams.iter().any(|st| st.pid == 0x101)),
        "{:?}",
        snap.services
    );
    assert!(all.iter().any(|d| d.starts_with("Service 1")), "{all:?}");
}

#[test]
fn tv_test_multiplex_through_the_mode_generator() {
    let mut g = rusty_air_sdr_mode_cmmb::MODES[0].generator.unwrap()();
    let mut rx = (rusty_air_sdr_mode_cmmb::MODES[0].receiver)();
    let mut buf = vec![Complex32::new(0.0, 0.0); 100_000];
    let mut decodes = Vec::new();
    let mut audio = 0usize;
    for _ in 0..100 {
        g.generate(&mut buf);
        let mut o = RxOutput::default();
        rx.process(&buf, &mut o);
        decodes.extend(o.decodes.into_iter().map(|d| d.summary));
        audio += o.audio.map_or(0, |a| a.samples.len());
    }
    eprintln!("{decodes:?} {} {:?}", rx.status().text, rx.status());
    assert!(
        decodes.iter().any(|d| d.contains("RustyAirSDR One")),
        "{decodes:?}"
    );
    assert!(rx.status().locked);
    assert!(audio > 0);
}

#[test]
fn block_sizes_give_the_same_packets() {
    let sc = SignalConfig {
        snr_db: 20.0,
        seed: 6,
        ..Default::default()
    };
    let set = [
        ("modulation", "QPSK"),
        ("ldpc_rate", "1/2"),
        ("rs", "224"),
        ("scrambler", "0"),
    ];
    let a = run(sc.clone(), test_packet_source(1), 0.2, 4096, &set).packets;
    let b = run(sc.clone(), test_packet_source(1), 0.2, 37, &set).packets;
    let c = run(sc, test_packet_source(1), 0.2, 1, &set).packets;
    assert!(a.len() > 100, "{}", a.len());
    assert!(a == b && a == c);
}

#[test]
fn bad_input_and_noise() {
    let mut rx = CmmbReceiver::new();
    let mut o = RxOutput::default();
    rx.process(&[], &mut o);
    let mut s = 12345u32;
    let mut rnd = || {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        (s as f32 / u32::MAX as f32) - 0.5
    };
    let noise: Vec<Complex32> = (0..1_200_000)
        .map(|_| Complex32::new(rnd(), rnd()))
        .collect();
    for c in noise.chunks(100_000) {
        rx.process(c, &mut o);
    }
    let odd = vec![
        Complex32::new(f32::NAN, 1.0),
        Complex32::new(f32::INFINITY, -1e30),
        Complex32::new(1e20, 0.0),
    ];
    for _ in 0..1000 {
        rx.process(&odd, &mut o);
    }
    rx.process(&vec![Complex32::new(0.0, 0.0); 600_000], &mut o);
    assert!(!rx.status().locked);
    assert_eq!(rx.ts_packets(), 0);
    assert!(rx.set_param("modulation", "64QAM").is_err());
    assert!(rx.set_param("nonsense", "1").is_err());
    assert!(rx.set_param("rs", "192").is_ok());
    rx.reset();
    // a signal buried in noise: nothing comes out
    let sc = SignalConfig {
        snr_db: -20.0,
        ..Default::default()
    };
    let r = run(sc, test_packet_source(1), 0.3, 50_000, &[]);
    assert!(r.packets.is_empty());
}
