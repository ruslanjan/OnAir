// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use crate::dsp::{Front, FrontConfig};
use crate::s1::{S1Tx, rx};
use crate::signal::{Signal, SignalConfig};
use rusty_air_sdr_core::Complex32;

fn counter_ts() -> crate::s1::PacketSource {
    let mut n = 0u32;
    Box::new(move || {
        let mut p = [0u8; 188];
        p[0] = 0x47;
        p[1] = 0x01;
        p[3] = 0x10 | (n & 15) as u8;
        p[4..8].copy_from_slice(&n.to_be_bytes());
        n += 1;
        p
    })
}

/// Symbol level (front end, hunt, tracker, FEC) at +15 kHz and 30 ppm, 2 Msym/s: Es/N0 = the standard's
/// quasi-error-free value + 1 dB, at least 95 % of the frames bit-exact.
#[test]
fn s2_symbol_level_thresholds() {
    use crate::s2::phy::qef_esn0;
    use crate::s2::tx::Step;
    for (m, r, short, pil) in [
        (0, 0, true, false),
        (0, 3, false, false),
        (0, 5, false, false),
        (1, 5, false, true),
        (1, 4, true, true),
        (2, 6, true, false),
        (3, 7, false, true),
    ] {
        let es = qef_esn0(m, r, short) + 1.0;
        let (n, ok, _) = s2_run(
            Step {
                modulation: m,
                rate: r,
                short,
                pilots: pil,
            },
            es,
            15000.0,
            30.0,
            0.5,
        );
        assert!(
            n > 10 && ok * 20 >= n * 19,
            "{m} {r} {short}: {n} frames, {ok} decoded at {es:.2} dB"
        );
    }
}

/// Runs a symbol source through the whole demodulator; returns the packets.
pub(crate) fn demod_run(
    src: crate::signal::SymbolSource,
    c: SignalConfig,
    secs: f64,
    standard: crate::demod::Standard,
) -> (crate::demod::Collect, crate::demod::DemodStatus) {
    let mut sig = Signal::new(c, src);
    let mut d = crate::demod::Demod::new(c.sample_rate);
    d.set_standard(standard);
    let mut out = crate::demod::Collect::default();
    let mut x = vec![Complex32::new(0.0, 0.0); 50000];
    let total = (secs * c.sample_rate) as usize;
    let mut done = 0;
    while done < total {
        sig.generate(&mut x);
        d.process(&x, &mut out);
        done += x.len();
    }
    d.flush(&mut out);
    (out, d.status())
}

/// Checks that the packets continue the counter stream with nothing missing in between; returns the count.
pub(crate) fn check_counter(pk: &[[u8; 188]]) -> usize {
    let mut prev: Option<u32> = None;
    let mut n = 0;
    for p in pk {
        assert_eq!(p[0], 0x47);
        if p[1] & 0x80 != 0 {
            continue;
        }
        let v = u32::from_be_bytes([p[4], p[5], p[6], p[7]]);
        if let Some(q) = prev {
            assert_eq!(v, q + 1, "gap after {q}");
        }
        prev = Some(v);
        n += 1;
    }
    n
}

#[test]
fn demod_s2_and_s1_quick() {
    use crate::s2::tx::{S2Tx, S2TxConfig};
    let c = SignalConfig {
        sample_rate: 10e6,
        symbol_rate: 5e6,
        esn0_db: 10.0,
        cfo_hz: 120e3,
        clock_ppm: 40.0,
        ..Default::default()
    };
    let mut tx = S2Tx::new(S2TxConfig::default(), Some(counter_ts()), None);
    let (o, st) = demod_run(
        Box::new(move |s| tx.generate(s)),
        c,
        0.6,
        crate::demod::Standard::Auto,
    );
    eprintln!("S2: {} packets, {:?}", o.packets.len(), st);
    assert!(check_counter(&o.packets) > 1000);
    let mut tx = S1Tx::new(2, Some(counter_ts()));
    let (o, st) = demod_run(
        Box::new(move |s| tx.generate(s)),
        c,
        0.6,
        crate::demod::Standard::Auto,
    );
    eprintln!("S1: {} packets, {:?}", o.packets.len(), st);
    assert!(check_counter(&o.packets) > 1000);
}

/// Every normal-frame MODCOD at its quasi-error-free Es/N0 (the standard's table) plus a margin, at symbol level, with
/// +15 kHz and 30 ppm: prints the frames decoded. `cargo test --release -p rusty-air-sdr-mode-dvbs modcod_sweep -- --ignored --nocapture`
#[test]
#[ignore]
fn modcod_sweep() {
    use crate::s2::phy::{Dims, qef_esn0};
    use crate::s2::tx::Step;
    let margin: f64 = std::env::var("MARGIN")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(0.7);
    for m in 0..4 {
        for r in 0..11 {
            for short in [false, true] {
                let Some(d) = Dims::new(m, r, short) else {
                    continue;
                };
                let es = qef_esn0(m, r, short) + margin;
                let (n, ok, h) = s2_run(
                    Step {
                        modulation: m,
                        rate: r,
                        short,
                        pilots: m > 0,
                    },
                    es,
                    15000.0,
                    30.0,
                    0.6,
                );
                println!(
                    "SWEEP {:24} Es/N0 {:6.2} dB: frames {n:4} ok {ok:4} hunts {h}",
                    d.name(),
                    es
                );
            }
        }
    }
}

/// One MODCOD from the environment (M, R, SHORT, PILOTS, ES), for debugging.
#[test]
#[ignore]
fn one_modcod() {
    let g = |k: &str, d: f64| {
        std::env::var(k)
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(d)
    };
    let step = crate::s2::tx::Step {
        modulation: g("M", 0.0) as usize,
        rate: g("R", 0.0) as usize,
        short: g("SHORT", 1.0) > 0.0,
        pilots: g("PILOTS", 0.0) > 0.0,
    };
    let r = s2_run(
        step,
        g("ES", -0.6),
        g("CFO", 15000.0),
        g("PPM", 30.0),
        g("SECS", 0.6),
    );
    println!("{r:?}");
}

/// A sink that keeps TS packets, BB frames and the IP packets the generic streams carry.
#[derive(Default)]
struct IpCollect {
    c: crate::demod::Collect,
    ip: crate::ip::BbIp,
    ips: Vec<Vec<u8>>,
}

impl crate::demod::DemodSink for IpCollect {
    fn ts_packet(&mut self, p: &[u8; 188]) {
        self.c.ts_packet(p);
    }
    fn ts_loss(&mut self) {
        self.c.ts_loss();
    }
    fn bbframe(&mut self, f: &crate::demod::BbFrame) {
        self.c.bbframe(f);
        self.ip.frame(f, &mut self.ips);
    }
    fn frame_lost(&mut self) {
        self.c.frame_lost();
        self.ip.discontinuity();
    }
}

fn run_with(
    d: &mut crate::demod::Demod,
    sig: &mut Signal,
    secs: f64,
    block: usize,
    sink: &mut dyn crate::demod::DemodSink,
) {
    let fs = d.sample_rate();
    let mut x = vec![Complex32::new(0.0, 0.0); 40000];
    let total = (secs * fs) as usize;
    let mut done = 0;
    while done < total {
        sig.generate(&mut x);
        for c in x.chunks(block) {
            d.process(c, sink);
        }
        done += x.len();
    }
    d.flush(sink);
}

/// UDP datagrams numbered from 0, as GSE data fields.
fn gse_source() -> crate::s2::tx::FieldSource {
    use crate::ip::gse::{GseEncapsulator, Label};
    let mut enc = GseEncapsulator::default();
    let mut n = 0u32;
    Box::new(move |len| {
        while enc.queued() < 8 {
            let mut pl = vec![0u8; 200 + (n as usize * 397) % 1300];
            pl[..4].copy_from_slice(&n.to_be_bytes());
            let d = crate::ip::build_udp_v4([10, 1, 1, 1], [239, 9, 9, 9], 4000, 5000, &pl, true);
            let label = if n.is_multiple_of(2) {
                Label::default()
            } else {
                Label::six([2, 0, 0, 0, 0, 1])
            };
            enc.push(0x0800, label, d);
            n += 1;
        }
        enc.fill(len)
    })
}

/// The datagram numbers in order with nothing missing in between; returns the count.
fn check_udp_counter(ips: &[Vec<u8>]) -> usize {
    let mut prev: Option<u32> = None;
    for d in ips {
        let i = crate::ip::parse_ip(d).expect("an IP packet");
        assert_eq!(crate::ip::udp_checksum_ok(d, &i), Some(true));
        let (_, port, pl) = crate::ip::udp_payload(d, &i).unwrap();
        assert_eq!(port, 5000);
        let v = u32::from_be_bytes([pl[0], pl[1], pl[2], pl[3]]);
        if let Some(q) = prev {
            assert_eq!(v, q + 1);
        }
        prev = Some(v);
    }
    ips.len()
}

/// VCM (seven MODCODs, normal and short, pilots on and off), dummy frames, a spectrum inverted by the receiver, roll-off
/// 0.20 and a 0.3 % symbol-rate error in the given rate: the whole demodulator at 4 Msps, 2 Msym/s, Es/N0 16 dB, -60 kHz.
#[test]
fn demod_vcm_dummy_inverted_rate_error() {
    use crate::s2::tx::{S2Tx, S2TxConfig};
    let c = SignalConfig {
        sample_rate: 4e6,
        symbol_rate: 2e6,
        roll_off: 0.20,
        esn0_db: 16.0,
        cfo_hz: -60e3,
        clock_ppm: -25.0,
        inverted: true,
        seed: 3,
        ..Default::default()
    };
    let mut tx = S2Tx::new(
        S2TxConfig {
            vcm: true,
            dummy_every: 5,
            roll_off: 0.20,
            ..Default::default()
        },
        Some(counter_ts()),
        None,
    );
    let mut sig = Signal::new(c, Box::new(move |s| tx.generate(s)));
    let mut d = crate::demod::Demod::new(c.sample_rate);
    d.set_standard(crate::demod::Standard::DvbS2);
    d.set_symbol_rate(Some(2e6 * 1.003));
    let mut o = IpCollect::default();
    run_with(&mut d, &mut sig, 0.8, 4096, &mut o);
    let st = d.status();
    eprintln!("{st:?} lost {}", o.c.frames_lost);
    assert!(st.vcm && st.inverted, "{st:?}");
    assert!(check_counter(&o.c.packets) > 1000, "{}", o.c.packets.len());
}

/// Multiple input streams: ISI 0 a transport stream, ISI 1 GSE with UDP datagrams; both come out bit-exact at
/// Es/N0 9 dB (QPSK 2/3), 4 Msps, 2 Msym/s, +80 kHz, +50 ppm.
#[test]
fn demod_mis_gse() {
    use crate::s2::tx::{S2Tx, S2TxConfig};
    let c = SignalConfig {
        sample_rate: 4e6,
        symbol_rate: 2e6,
        esn0_db: 9.0,
        cfo_hz: 80e3,
        clock_ppm: 50.0,
        seed: 4,
        ..Default::default()
    };
    let mut tx = S2Tx::new(
        S2TxConfig {
            mis: true,
            ..Default::default()
        },
        Some(counter_ts()),
        Some(gse_source()),
    );
    let mut sig = Signal::new(c, Box::new(move |s| tx.generate(s)));
    let mut d = crate::demod::Demod::new(c.sample_rate);
    d.set_isi(Some(0));
    let mut o = IpCollect::default();
    run_with(&mut d, &mut sig, 0.8, 4096, &mut o);
    let st = d.status();
    assert!(st.mis);
    assert!(check_counter(&o.c.packets) > 300, "{}", o.c.packets.len());
    assert!(check_udp_counter(&o.ips) > 100, "{}", o.ips.len());
}

/// DVB-S with the standard and the symbol rate given (rate 7/8 at Es/N0 9 dB, 1 Msym/s, 3 Msps, -20 kHz, 60 ppm).
#[test]
fn demod_dvbs_given_rate() {
    let c = SignalConfig {
        sample_rate: 3e6,
        symbol_rate: 1e6,
        esn0_db: 9.0,
        cfo_hz: -20e3,
        clock_ppm: 60.0,
        seed: 5,
        ..Default::default()
    };
    let mut tx = S1Tx::new(4, Some(counter_ts()));
    let mut sig = Signal::new(c, Box::new(move |s| tx.generate(s)));
    let mut d = crate::demod::Demod::new(c.sample_rate);
    d.set_standard(crate::demod::Standard::DvbS);
    d.set_symbol_rate(Some(1e6));
    let mut o = crate::demod::Collect::default();
    run_with(&mut d, &mut sig, 0.8, 4096, &mut o);
    assert!(check_counter(&o.packets) > 300, "{}", o.packets.len());
}

/// Blocks of 1, 37 and 4096 samples give the same packets (DVB-S2 and DVB-S, 2 Msps, 1 Msym/s, Es/N0 10 dB).
#[test]
fn block_sizes_same_output() {
    use crate::s2::tx::{S2Tx, S2TxConfig};
    let c = SignalConfig {
        sample_rate: 2e6,
        symbol_rate: 1e6,
        esn0_db: 10.0,
        cfo_hz: 7e3,
        clock_ppm: 20.0,
        seed: 6,
        ..Default::default()
    };
    for s2 in [true, false] {
        let mut runs = Vec::new();
        for block in [1usize, 37, 4096] {
            let src: crate::signal::SymbolSource = if s2 {
                let mut tx = S2Tx::new(S2TxConfig::default(), Some(counter_ts()), None);
                Box::new(move |s| tx.generate(s))
            } else {
                let mut tx = S1Tx::new(1, Some(counter_ts()));
                Box::new(move |s| tx.generate(s))
            };
            let mut sig = Signal::new(c, src);
            let mut d = crate::demod::Demod::new(c.sample_rate);
            let mut o = crate::demod::Collect::default();
            run_with(&mut d, &mut sig, 0.6, block, &mut o);
            assert!(
                check_counter(&o.packets) > 100,
                "{} {block}",
                o.packets.len()
            );
            runs.push(o.packets);
        }
        assert!(
            runs[0] == runs[1] && runs[1] == runs[2],
            "s2 {s2}: {} {} {}",
            runs[0].len(),
            runs[1].len(),
            runs[2].len()
        );
    }
}

/// Process CPU time (user + system) in seconds, from /proc (Linux; 0 elsewhere).
fn cpu_secs() -> f64 {
    let Ok(st) = std::fs::read_to_string("/proc/self/stat") else {
        return 0.0;
    };
    let Some(rest) = st.rsplit(')').next() else {
        return 0.0;
    };
    let f: Vec<&str> = rest.split_whitespace().collect();
    let t = |i: usize| f.get(i).and_then(|v| v.parse::<f64>().ok()).unwrap_or(0.0);
    (t(11) + t(12)) / 100.0
}

mod bench_receiver;
mod nip_mode_over_the_air;
use bench_receiver::*;
