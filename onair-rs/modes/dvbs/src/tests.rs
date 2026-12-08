// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use crate::dsp::{Front, FrontConfig};
use crate::s1::{S1Tx, rx};
use crate::signal::{Signal, SignalConfig};
use onair_core::Complex32;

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

#[test]
fn s1_chain_symbol_level() {
    for rate in 0..5 {
        let mut tx = S1Tx::new(rate, Some(counter_ts()));
        let c = SignalConfig {
            sample_rate: 4e6,
            symbol_rate: 1e6,
            esn0_db: 12.0,
            cfo_hz: 3000.0,
            clock_ppm: 20.0,
            ..Default::default()
        };
        let mut sig = Signal::new(c, Box::new(move |o| tx.generate(o)));
        let mut x = vec![Complex32::new(0.0, 0.0); 600_000];
        sig.generate(&mut x);
        let mut fe = Front::new(FrontConfig {
            fs: 4e6,
            symbol_rate: 1e6,
            center_hz: 0.0,
            roll_off: 0.35,
        });
        fe.timer().set_loop(0.02, 0.707);
        let mut sym = Vec::new();
        fe.process(&x, &mut sym);
        let w = &sym[20000..];
        let e = rx::qpsk_estimate(&w[..16384]);
        assert!(e.ok, "rate {rate}: {e:?}");
        let mut pll = rx::QpskPll::default();
        pll.start(e.freq, e.phase, 0.02);
        let mut y = vec![Complex32::new(0.0, 0.0); w.len()];
        pll.process(&w[..16384], &mut y[..16384]);
        pll.set_bandwidth(0.005);
        pll.process(&w[16384..], &mut y[16384..]);
        let h = rx::search(&y[16384..16384 + 32768], None);
        assert!(h.ok && h.rate == rate, "rate {rate}: {h:?}");
        let mut d = rx::S1Decoder::new();
        d.start(h, 0);
        d.push(&y[16384..]);
        d.flush();
        let mut pk = Vec::new();
        d.take_packets(&mut pk);
        assert!(pk.len() > 50, "rate {rate}: {}", pk.len());
        let mut prev: Option<u32> = None;
        for p in &pk {
            assert_eq!(p[1] & 0x80, 0);
            let n = u32::from_be_bytes([p[4], p[5], p[6], p[7]]);
            if let Some(q) = prev {
                assert_eq!(n, q + 1);
            }
            prev = Some(n);
        }
    }
}

fn s2_run(
    step: crate::s2::tx::Step,
    esn0: f64,
    cfo: f64,
    ppm: f64,
    secs: f64,
) -> (usize, usize, usize) {
    use crate::s2::rx::S2SymbolRx;
    use crate::s2::tx::{S2Tx, S2TxConfig};
    let cfg = S2TxConfig {
        step,
        ..Default::default()
    };
    let mut tx = S2Tx::new(cfg, Some(counter_ts()), None);
    let fs = 4e6;
    let rs = 2e6;
    let c = SignalConfig {
        sample_rate: fs,
        symbol_rate: rs,
        esn0_db: esn0,
        cfo_hz: cfo,
        clock_ppm: ppm,
        ..Default::default()
    };
    let mut sig = Signal::new(c, Box::new(move |o| tx.generate(o)));
    let mut fe = Front::new(FrontConfig {
        fs,
        symbol_rate: rs,
        center_hz: 0.0,
        roll_off: 0.35,
    });
    fe.timer().set_loop(0.004, 0.707);
    let mut rx = S2SymbolRx::new(0);
    let mut x = vec![Complex32::new(0.0, 0.0); 65536];
    let mut sym = Vec::new();
    let mut frames = Vec::new();
    let total = (secs * fs) as usize;
    let mut done = 0;
    while done < total {
        sig.generate(&mut x);
        sym.clear();
        fe.process(&x, &mut sym);
        rx.push(&sym, &mut frames);
        done += x.len();
    }
    let ok = frames.iter().filter(|f| f.bbframe.is_some()).count();
    eprintln!(
        "{step:?} esn0 {esn0}: hunt {:?} frames {} ok {ok} stats {:?}",
        rx.last_hunt.map(|h| (h.code, h.phi)),
        frames.len(),
        rx.stats
    );
    (frames.len(), ok, rx.stats.hunts as usize)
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
/// +15 kHz and 30 ppm: prints the frames decoded. `cargo test --release -p onair-mode-dvbs modcod_sweep -- --ignored --nocapture`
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

/// The engine mode: its test signal at Es/N0 8 dB, +250 kHz, -40 ppm gives the signal decode and the services of the
/// test multiplex; NaN, huge, random and empty input never panic.
#[test]
fn mode_receiver_and_bad_input() {
    use crate::receiver::{DvbsReceiver, GenConfig, RATE, make_generator};
    use crate::s2::tx::Step;
    use onair_core::{Generator, Receiver, RxOutput};
    let mut g = make_generator(
        crate::receiver::DVBS,
        GenConfig {
            s2: Some(Step {
                modulation: 0,
                rate: 5,
                short: false,
                pilots: false,
            }),
            s1_rate: 0,
            signal: SignalConfig {
                sample_rate: RATE,
                symbol_rate: 5e6,
                esn0_db: 8.0,
                cfo_hz: 250e3,
                clock_ppm: -40.0,
                seed: 7,
                ..Default::default()
            },
        },
    );
    let mut rx = DvbsReceiver::new();
    let mut out = RxOutput::default();
    let mut x = vec![Complex32::new(0.0, 0.0); 65536];
    let mut decodes = Vec::new();
    for _ in 0..(1.2 * RATE / 65536.0) as usize {
        g.generate(&mut x);
        out.clear();
        rx.process(&x, &mut out);
        decodes.extend(out.decodes.drain(..).map(|d| d.summary));
    }
    let st = rx.status();
    eprintln!("{decodes:?} {st:?}");
    assert!(
        decodes
            .iter()
            .any(|d| d.starts_with("Signal: DVB-S2 QPSK 2/3")),
        "{decodes:?}"
    );
    assert!(
        decodes.iter().any(|d| d.starts_with("Service ")),
        "{decodes:?}"
    );
    assert!(st.locked);
    // bad input
    let mut s = 9u32;
    let junk: Vec<Complex32> = (0..300_000)
        .map(|i| {
            s ^= s << 13;
            s ^= s >> 17;
            s ^= s << 5;
            match i % 5000 {
                0 => Complex32::new(f32::NAN, 0.0),
                1 => Complex32::new(f32::INFINITY, -1e30),
                _ => Complex32::new(
                    (s & 0xFFFF) as f32 / 32768.0 - 1.0,
                    (s >> 16) as f32 / 32768.0 - 1.0,
                ),
            }
        })
        .collect();
    for rx in [&mut rx, &mut DvbsReceiver::new()] {
        rx.process(&junk, &mut out);
        rx.process(&[], &mut out);
        rx.process(&vec![Complex32::new(f32::NAN, f32::NAN); 70000], &mut out);
        rx.process(&vec![Complex32::new(0.0, 0.0); 70000], &mut out);
        let _ = rx.status();
    }
    for p in rx.params() {
        let _ = rx.set_param(&p.key, &p.value);
    }
    assert!(rx.set_param("symbol_rate", "abc").is_err());
}

#[test]
#[ignore]
fn debug_demod_env() {
    use crate::s2::tx::{S2Tx, S2TxConfig};
    let g = |k: &str, d: f64| {
        std::env::var(k)
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(d)
    };
    let c = SignalConfig {
        sample_rate: 4e6,
        symbol_rate: 2e6,
        roll_off: 0.20,
        esn0_db: g("ES", 16.0),
        cfo_hz: -60e3,
        clock_ppm: -25.0,
        inverted: g("INV", 0.0) > 0.0,
        seed: 3,
        ..Default::default()
    };
    let mut tx = S2Tx::new(
        S2TxConfig {
            vcm: g("VCM", 0.0) > 0.0,
            dummy_every: g("DUMMY", 0.0) as usize,
            roll_off: 0.20,
            ..Default::default()
        },
        Some(counter_ts()),
        None,
    );
    let mut sig = Signal::new(c, Box::new(move |s| tx.generate(s)));
    let mut d = crate::demod::Demod::new(c.sample_rate);
    if g("S2", 1.0) > 0.0 {
        d.set_standard(crate::demod::Standard::DvbS2);
    }
    let r = g("RATE", 0.0);
    if r > 0.0 {
        d.set_symbol_rate(Some(r));
    }
    let mut o = IpCollect::default();
    run_with(&mut d, &mut sig, g("SECS", 0.8), 4096, &mut o);
    println!(
        "{:?} packets {} lost {}",
        d.status(),
        o.c.packets.len(),
        o.c.frames_lost
    );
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

/// Speed of the engine mode on its own test signal (pre-generated): `cargo test --release -p onair-mode-dvbs bench_ -- --ignored --nocapture`.
/// MODCOD from M, R (default QPSK 2/3), Es/N0 from ES.
#[test]
#[ignore]
fn bench_receiver() {
    use crate::receiver::{DvbsReceiver, GenConfig, RATE, make_generator};
    use crate::s2::tx::Step;
    use onair_core::{Generator, Receiver, RxOutput};
    let g = |k: &str, d: f64| {
        std::env::var(k)
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(d)
    };
    let rs = g("RS", 5e6);
    let mut sg = make_generator(
        crate::receiver::DVBS,
        GenConfig {
            s2: Some(Step {
                modulation: g("M", 0.0) as usize,
                rate: g("R", 5.0) as usize,
                short: false,
                pilots: g("M", 0.0) > 0.0,
            }),
            s1_rate: 0,
            signal: SignalConfig {
                sample_rate: RATE,
                symbol_rate: rs,
                esn0_db: g("ES", 12.0),
                cfo_hz: 100e3,
                ..Default::default()
            },
        },
    );
    let secs = g("SECS", 3.0);
    let mut x = vec![Complex32::new(0.0, 0.0); (secs * RATE) as usize];
    sg.generate(&mut x);
    // the front end alone
    let c0 = cpu_secs();
    let t = std::time::Instant::now();
    let mut fe = Front::new(FrontConfig {
        fs: RATE,
        symbol_rate: rs,
        center_hz: 100e3,
        roll_off: 0.35,
    });
    let mut sym = Vec::new();
    for c in x.chunks(65536) {
        sym.clear();
        fe.process(c, &mut sym);
    }
    println!(
        "BENCH front end {:.2} s, cpu {:.2} s",
        t.elapsed().as_secs_f64(),
        cpu_secs() - c0
    );
    {
        use crate::dsp::{MixDc, PolyResampler, SymbolTimer};
        let mut a = Vec::new();
        let t = std::time::Instant::now();
        let mut mx = MixDc::new(RATE, 100e3);
        for c in x.chunks(4096) {
            mx.process(c, &mut a);
        }
        println!("BENCH mix {:.2} s", t.elapsed().as_secs_f64());
        let mut b = Vec::new();
        let t = std::time::Instant::now();
        let mut r = PolyResampler::new(RATE / (2.0 * rs));
        for c in a.chunks(4096) {
            r.process(c, &mut b);
        }
        println!("BENCH resampler {:.2} s", t.elapsed().as_secs_f64());
        let mut o = Vec::new();
        let t = std::time::Instant::now();
        let mut tm = SymbolTimer::new(0.35, 6);
        for c in b.chunks(4096) {
            tm.process(c, &mut o);
        }
        println!("BENCH timer {:.2} s", t.elapsed().as_secs_f64());
    }
    // the symbol receiver alone (hunt, tracker, FEC)
    let t = std::time::Instant::now();
    let mut sym = Vec::new();
    let mut fe = Front::new(FrontConfig {
        fs: RATE,
        symbol_rate: rs,
        center_hz: 100e3,
        roll_off: 0.35,
    });
    fe.process(&x, &mut sym);
    println!(
        "BENCH front end, one block {:.2} s",
        t.elapsed().as_secs_f64()
    );
    let c0 = cpu_secs();
    let t = std::time::Instant::now();
    let mut s2 = crate::s2::rx::S2SymbolRx::new(0);
    let mut frames = Vec::new();
    for c in sym.chunks(32768) {
        s2.push(c, &mut frames);
    }
    println!(
        "BENCH symbol rx {:.2} s, cpu {:.2} s, {} frames",
        t.elapsed().as_secs_f64(),
        cpu_secs() - c0,
        frames.len()
    );
    let c0 = cpu_secs();
    let t = std::time::Instant::now();
    let mut d = crate::demod::Demod::new(RATE);
    let mut col = crate::demod::Collect::default();
    for c in x.chunks(65536) {
        d.process(c, &mut col);
    }
    println!(
        "BENCH demod {:.2} s, cpu {:.2} s, {} packets",
        t.elapsed().as_secs_f64(),
        cpu_secs() - c0,
        col.packets.len()
    );
    let mut rx = DvbsReceiver::new();
    let mut out = RxOutput::default();
    let c0 = cpu_secs();
    let t = std::time::Instant::now();
    let mut lock_t = None;
    let mut c1 = None;
    for (i, c) in x.chunks(65536).enumerate() {
        if i * 65536 >= RATE as usize && c1.is_none() {
            c1 = Some((cpu_secs(), t.elapsed().as_secs_f64()));
        }
        out.clear();
        rx.process(c, &mut out);
        if lock_t.is_none() && rx.status().locked {
            lock_t = Some((i * 65536) as f64 / RATE);
        }
    }
    let el = t.elapsed().as_secs_f64();
    let cpu = cpu_secs() - c0;
    if let Some((c, w)) = c1 {
        println!(
            "BENCH steady state (after 1 s): cpu {:.2} s per s of signal, wall {:.2} s per s",
            (cpu_secs() - c) / (secs - 1.0),
            (el - w) / (secs - 1.0)
        );
    }
    println!(
        "BENCH {secs} s of signal in {el:.2} s ({:.2}x real time), cpu {cpu:.2} s ({:.2} cores at real time), locked at {lock_t:?} s; {}",
        secs / el,
        cpu / secs,
        rx.status().text
    );
}

/// DVB-NIP over the air: the mode's test signal at Es/N0 7 dB (QPSK 2/3), +150 kHz, +35 ppm gives the announcement
/// channel, the NIF, the service list and every file of the three FLUTE sessions, MD5 checked.
#[test]
fn nip_mode_over_the_air() {
    use crate::nip::{NipReceiver, make_test_stream, nip_signal};
    use onair_core::{Receiver, RxOutput};
    let mut sig = nip_signal(SignalConfig {
        sample_rate: crate::receiver::RATE,
        symbol_rate: 2e6,
        esn0_db: 7.0,
        cfo_hz: 150e3,
        clock_ppm: 35.0,
        seed: 22,
        ..Default::default()
    });
    let mut rx = NipReceiver::new();
    let mut out = RxOutput::default();
    let mut x = vec![Complex32::new(0.0, 0.0); 37 * 1000];
    let mut decodes = Vec::new();
    for _ in 0..(1.4 * crate::receiver::RATE / x.len() as f64) as usize {
        sig.generate(&mut x);
        out.clear();
        rx.process(&x, &mut out);
        decodes.extend(out.decodes.drain(..).map(|d| d.summary));
    }
    eprintln!("{decodes:#?}\n{}", rx.status().text);
    let t = make_test_stream();
    for f in t
        .announce
        .iter()
        .chain(&t.config_files)
        .chain(&t.media_files)
    {
        assert_eq!(
            rx.stack().file_data(&f.location),
            Some(&f.data[..]),
            "{}",
            f.location
        );
    }
    assert!(
        decodes
            .iter()
            .any(|d| d.starts_with("Service list Test FTA: Test One HD, Test Two"))
    );
    assert!(
        decodes
            .iter()
            .any(|d| d.starts_with("Network information: TestSat (2 streams), Other (1 streams)"))
    );
    assert!(rx.status().locked);
}
