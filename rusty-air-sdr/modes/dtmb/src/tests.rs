// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! End-to-end tests: the test signal (numbered test packets, white noise at a stated C/N, offsets) through the demodulator; the
//! packets that come out must be the ones sent, bit for bit.

use crate::defs::*;
use crate::receiver::{DtmbGen, DtmbReceiver, RATE};
use crate::rx::{DtmbCore, TsEvent};
use crate::signal::{Echo, Signal, SignalConfig, check_test_packet, test_packet_source};
use crate::tx::TxConfig;
use rusty_air_sdr_core::{Complex32, Generator, Receiver, RxOutput};

#[derive(Debug, Default)]
struct Outcome {
    good: u64,
    wrong: u64,
    missing: u64,
    first_good: Option<f64>,
    numbers: Vec<u32>,
}

struct Case {
    header: Header,
    map: Mapping,
    rate: Rate,
    mode2: bool,
    carriers: usize,
    snr: f64,
    cfo: f64,
    ppm: f64,
    bw: f64,
    seconds: f64,
    echoes: Vec<Echo>,
}

impl Case {
    fn new(header: Header, map: Mapping, rate: Rate, snr: f64) -> Case {
        Case {
            header,
            map,
            rate,
            mode2: false,
            carriers: 3780,
            snr,
            cfo: 0.0,
            ppm: 0.0,
            bw: 8.0,
            seconds: 0.6,
            echoes: Vec::new(),
        }
    }

    fn config(&self) -> SignalConfig {
        SignalConfig {
            tx: TxConfig {
                header: self.header,
                carriers: self.carriers,
                profile: Profile {
                    map: self.map,
                    rate: self.rate,
                    mode2: self.mode2,
                },
                phase_rotate: self.header != Header::Pn595,
                ..TxConfig::default()
            },
            rate: RATE,
            symbol_rate: symbol_rate_for(self.bw),
            snr_db: self.snr,
            cfo_hz: self.cfo,
            sro_ppm: self.ppm,
            echoes: self.echoes.clone(),
            seed: 5,
            ..SignalConfig::default()
        }
    }

    /// Runs the case with blocks of `block` samples.
    fn run(&self, block: usize) -> Outcome {
        let mut sig = Signal::new(&self.config(), test_packet_source(1));
        let mut rx = DtmbCore::new();
        assert!(rx.configure(RATE, self.bw));
        let total = (self.seconds * RATE) as usize;
        let mut buf = vec![Complex32::new(0.0, 0.0); block];
        let mut o = Outcome::default();
        let mut expect: Option<u32> = None;
        let mut done = 0;
        while done < total {
            let n = block.min(total - done);
            sig.generate(&mut buf[..n]);
            rx.feed(&buf[..n]);
            done += n;
            for e in rx.events.drain(..) {
                if let TsEvent::Packets(p) = e {
                    for pk in p.chunks_exact(188) {
                        match check_test_packet(pk, 1) {
                            Some(k) => {
                                o.good += 1;
                                o.first_good.get_or_insert(done as f64 / RATE);
                                if let Some(x) = expect {
                                    o.missing += k.wrapping_sub(x).min(1 << 20) as u64;
                                }
                                expect = Some(k + 1);
                                o.numbers.push(k);
                            }
                            None => o.wrong += 1,
                        }
                    }
                }
            }
            rx.log.clear();
        }
        o
    }
}

fn expect_clean(name: &str, c: &Case, o: &Outcome) {
    let p = Profile {
        map: c.map,
        rate: c.rate,
        mode2: c.mode2,
    };
    let per_sec = net_bitrate(c.header, &p, symbol_rate_for(c.bw)) / TS_BITS as f64;
    println!(
        "{name}: {} good, {} wrong, {} missing, first at {:?} s (about {per_sec:.0} packets/s)",
        o.good, o.wrong, o.missing, o.first_good
    );
    assert_eq!(o.wrong, 0, "{name}: wrong packets");
    assert!(
        o.good as f64 > 0.3 * per_sec * c.seconds,
        "{name}: {} packets",
        o.good
    );
    assert_eq!(o.missing, 0, "{name}: packets missing");
}

#[test]
fn pn945_64qam_06() {
    let c = Case::new(Header::Pn945, Mapping::Qam64, Rate::R06, 22.0);
    let o = c.run(16384);
    expect_clean("PN945 64QAM 0.6 at 22 dB", &c, &o);
}

/// The six profiles of the C++ noise test, each 1 dB above the C/N where the C++ receiver starts to lose codewords
/// (4QAM 0.4 and 4QAM-NR 0.8: 2 dB, 16QAM 0.6: 10 dB, 32QAM 0.8: 16 dB, 64QAM 0.4: 12 dB, 64QAM 0.8: 18 dB).
#[test]
fn profiles_at_threshold() {
    let cases = [
        (
            "4QAM 0.4 PN945",
            Case::new(Header::Pn945, Mapping::Qam4, Rate::R04, 2.0),
        ),
        (
            "4QAM-NR 0.8 PN420",
            Case::new(Header::Pn420, Mapping::Qam4Nr, Rate::R08, 2.0),
        ),
        (
            "16QAM 0.6 PN420 mode 2",
            Case {
                mode2: true,
                seconds: 0.75,
                ..Case::new(Header::Pn420, Mapping::Qam16, Rate::R06, 10.0)
            },
        ),
        (
            "32QAM 0.8 PN945",
            Case::new(Header::Pn945, Mapping::Qam32, Rate::R08, 16.0),
        ),
        (
            "64QAM 0.4 PN595",
            Case::new(Header::Pn595, Mapping::Qam64, Rate::R04, 12.0),
        ),
        (
            "64QAM 0.8 PN945",
            Case::new(Header::Pn945, Mapping::Qam64, Rate::R08, 18.0),
        ),
    ];
    for (name, c) in &cases {
        let o = c.run(16384);
        expect_clean(name, c, &o);
    }
}

/// Single carrier (C=1, PN595) with an echo.
#[test]
fn single_carrier() {
    let c = Case {
        carriers: 1,
        echoes: vec![Echo {
            attenuation_db: 10.0,
            delay: 30.0,
        }],
        ..Case::new(Header::Pn595, Mapping::Qam16, Rate::R08, 20.0)
    };
    let o = c.run(16384);
    expect_clean("C=1 PN595 16QAM 0.8, echo -10 dB 3 us, 20 dB", &c, &o);
}

/// Carrier offset 25 kHz, clock 40 ppm, an echo, PN420 rotating.
#[test]
fn offsets_and_echo() {
    let c = Case {
        cfo: 25_000.0,
        ppm: 40.0,
        echoes: vec![Echo {
            attenuation_db: 6.0,
            delay: 45.0,
        }],
        seconds: 0.8,
        ..Case::new(Header::Pn420, Mapping::Qam16, Rate::R06, 18.0)
    };
    let o = c.run(16384);
    expect_clean("PN420 16QAM 0.6, 25 kHz, 40 ppm, echo -6 dB, 18 dB", &c, &o);
    let c = Case {
        cfo: -7_300.0,
        ppm: -25.0,
        ..Case::new(Header::Pn945, Mapping::Qam64, Rate::R06, 22.0)
    };
    let o = c.run(16384);
    expect_clean("PN945 64QAM 0.6, -7.3 kHz, -25 ppm, 22 dB", &c, &o);
}

/// A 6 MHz channel (5.67 Msym/s) decodes with the receiver at 6 MHz and not at 8 MHz.
#[test]
fn six_mhz() {
    let c = Case {
        bw: 6.0,
        cfo: 3_000.0,
        ..Case::new(Header::Pn945, Mapping::Qam64, Rate::R06, 22.0)
    };
    let o = c.run(16384);
    expect_clean("6 MHz PN945 64QAM 0.6, 3 kHz, 22 dB", &c, &o);
    // the same signal into a receiver set to 8 MHz: nothing
    let mut sig = Signal::new(&c.config(), test_packet_source(1));
    let mut rx = DtmbCore::new();
    rx.configure(RATE, 8.0);
    let mut buf = vec![Complex32::new(0.0, 0.0); 16384];
    let mut good = 0;
    for _ in 0..(0.5 * RATE) as usize / 16384 {
        sig.generate(&mut buf);
        rx.feed(&buf);
        for e in rx.events.drain(..) {
            if let TsEvent::Packets(p) = e {
                good += p
                    .chunks_exact(188)
                    .filter(|pk| check_test_packet(pk, 1).is_some())
                    .count();
            }
        }
    }
    assert_eq!(good, 0, "a 6 MHz signal decoded at 8 MHz");
}

/// Blocks of 1, 37 and 4096 samples give the same packets.
#[test]
fn block_sizes() {
    let c = Case {
        seconds: 0.25,
        ..Case::new(Header::Pn945, Mapping::Qam16, Rate::R08, 25.0)
    };
    let a = c.run(4096);
    let b = c.run(37);
    let d = c.run(1);
    assert!(a.good > 1000, "{} packets", a.good);
    assert_eq!(a.numbers, b.numbers);
    assert_eq!(a.numbers, d.numbers);
}

/// The mode's own test signal (the test multiplex) through the whole receiver: the services are found.
#[test]
fn receiver_with_test_multiplex() {
    let mut g = DtmbGen::default();
    let mut rx = DtmbReceiver::new();
    let mut out = RxOutput::default();
    let mut buf = vec![Complex32::new(0.0, 0.0); 50_000];
    let mut decodes = Vec::new();
    let mut tables = Vec::new();
    for _ in 0..(1.2 * RATE) as usize / buf.len() {
        g.generate(&mut buf);
        out.clear();
        rx.process(&buf, &mut out);
        decodes.extend(out.decodes.iter().map(|d| d.summary.clone()));
        tables.extend(out.tables.iter().map(|t| t.key.clone()));
    }
    let st = rx.status();
    println!("{decodes:?}\n{st:?}");
    assert!(
        decodes
            .iter()
            .any(|d| d.contains("PN945 64QAM 0.6 mode 1 C=3780")),
        "{decodes:?}"
    );
    assert!(
        decodes.iter().any(|d| d.contains("RustyAirSDR One")),
        "{decodes:?}"
    );
    assert!(tables.iter().any(|k| k == "dtmb") && tables.iter().any(|k| k == "services"));
    assert!(st.locked, "{st:?}");
    assert!(rx.params().iter().any(|p| p.key == "bandwidth"));
    assert!(rx.set_param("bandwidth", "6 MHz").is_ok());
    assert!(rx.set_param("bandwidth", "7 MHz").is_err());
    assert!(rx.set_param("bandwidth", "auto").is_ok());
}

/// Noise alone, NaN, huge values, empty and odd blocks: no panic, no packets.
#[test]
fn bad_input() {
    let mut rx = DtmbReceiver::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut s = 12345u32;
    let mut noise = vec![Complex32::new(0.0, 0.0); 300_000];
    for v in noise.iter_mut() {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        *v = Complex32::new(
            (s & 0xFFFF) as f32 / 65536.0 - 0.5,
            (s >> 16) as f32 / 65536.0 - 0.5,
        );
    }
    for _ in 0..4 {
        rx.process(&noise, &mut out);
    }
    rx.process(
        &vec![Complex32::new(f32::NAN, f32::INFINITY); 70_000],
        &mut out,
    );
    rx.process(&vec![Complex32::new(1e30, -1e30); 70_000], &mut out);
    rx.process(&vec![Complex32::new(1.0, 0.0); 300_000], &mut out);
    rx.process(&noise[..7], &mut out);
    assert!(!rx.status().locked);
    rx.reset();
    // a rate too low for the channel is refused
    let mut core = DtmbCore::new();
    assert!(!core.configure(6e6, 8.0));
    assert!(core.configure(6e6, 6.0));
    core.feed(&noise[..1000]);
}

/// Below the threshold codewords are lost, but no wrong packet ever comes out.
#[test]
fn below_threshold_no_wrong_packets() {
    for c in [
        Case::new(Header::Pn945, Mapping::Qam64, Rate::R08, 16.8),
        Case::new(Header::Pn420, Mapping::Qam4, Rate::R08, 3.0),
    ] {
        let o = c.run(16384);
        println!(
            "{:?} {:?} at {} dB: {} good, {} wrong",
            c.map, c.rate, c.snr, o.good, o.wrong
        );
        assert_eq!(o.wrong, 0);
    }
}

/// Samples lost on the way in (a radio overflow) and a run of zeros: the grid is found again and the stream goes on with no
/// wrong packet.
#[test]
fn lost_samples_and_gap() {
    let c = Case {
        seconds: 0.9,
        ..Case::new(Header::Pn945, Mapping::Qam16, Rate::R06, 22.0)
    };
    let mut sig = Signal::new(&c.config(), test_packet_source(1));
    let mut rx = DtmbCore::new();
    rx.configure(RATE, 8.0);
    let mut buf = vec![Complex32::new(0.0, 0.0); 16384];
    let (mut good, mut wrong, mut late) = (0u64, 0u64, 0u64);
    let total = (c.seconds * RATE) as usize / buf.len();
    for i in 0..total {
        sig.generate(&mut buf);
        let mut x: &mut [Complex32] = &mut buf;
        if i == total / 3 {
            x = &mut x[1234..]; // samples lost
        }
        if i == 2 * total / 3 {
            x[..5000]
                .iter_mut()
                .for_each(|v| *v = Complex32::new(0.0, 0.0)); // a gap filled with zeros
        }
        rx.feed(x);
        for e in rx.events.drain(..) {
            if let TsEvent::Packets(p) = e {
                for pk in p.chunks_exact(188) {
                    if check_test_packet(pk, 1).is_some() {
                        good += 1;
                        if i > total * 5 / 6 {
                            late += 1;
                        }
                    } else {
                        wrong += 1;
                    }
                }
            }
        }
    }
    println!(
        "lost samples: {good} good, {wrong} wrong, {late} at the end; {:?}",
        rx.log
    );
    assert_eq!(wrong, 0);
    assert!(late > 500, "{late}");
}

/// Speed against real time (run with --ignored --nocapture).
#[test]
#[ignore]
fn speed() {
    let mut g = DtmbGen::default();
    let mut rx = DtmbReceiver::new();
    let mut out = RxOutput::default();
    let n = (1.0 * RATE) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); n];
    let t = std::time::Instant::now();
    g.generate(&mut buf);
    let tg = t.elapsed();
    rx.process(&buf, &mut out);
    let t = std::time::Instant::now();
    for _ in 0..2 {
        g.generate(&mut buf);
        rx.process(&buf, &mut out);
    }
    println!(
        "generator {tg:?} per s of signal; generator + receiver {:?} per s",
        t.elapsed() / 2
    );
}

#[test]
#[ignore]
fn speed_parts() {
    use crate::front::SrrcResampler;
    let x = vec![Complex32::new(0.1, 0.2); 10_000_000];
    let mut f = SrrcResampler::default();
    f.configure(RATE, SYMBOL_RATE);
    let t = std::time::Instant::now();
    let mut out = Vec::new();
    for c in x.chunks(65536) {
        f.push(c);
        out.clear();
        f.pull(&mut out, usize::MAX);
    }
    println!("front end {:?}", t.elapsed());
    let mut core = DtmbCore::new();
    core.configure(RATE, 8.0);
    let mut g = DtmbGen::default();
    let mut buf = vec![Complex32::new(0.0, 0.0); 10_000_000];
    g.generate(&mut buf);
    core.feed(&buf);
    g.generate(&mut buf);
    let t = std::time::Instant::now();
    core.feed(&buf);
    println!("core {:?}", t.elapsed());
    g.generate(&mut buf);
    let t = std::time::Instant::now();
    for c in buf.chunks(65536) {
        core.feed(c);
    }
    println!("core in blocks {:?}", t.elapsed());
    let t = std::time::Instant::now();
    core.flush();
    println!("flush {:?}", t.elapsed());
}

#[test]
#[ignore]
fn profile_core() {
    let mut core = DtmbCore::new();
    core.configure(RATE, 8.0);
    let mut g = DtmbGen::default();
    let mut buf = vec![Complex32::new(0.0, 0.0); 65536];
    for _ in 0..60 {
        g.generate(&mut buf);
        core.feed(&buf);
    }
}
