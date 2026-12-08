// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! End-to-end tests: the test signal (numbered test packets, white noise at a stated C/N, offsets) through the demodulator; the
//! packets that come out must be the ones sent, bit for bit.

use crate::defs::*;
use crate::receiver::{DtmbGen, DtmbReceiver, RATE};
use crate::rx::{DtmbCore, TsEvent};
use crate::signal::{Echo, Signal, SignalConfig, check_test_packet, test_packet_source};
use crate::tx::TxConfig;
use onair_core::{Complex32, Generator, Receiver, RxOutput};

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
        Case { header, map, rate, mode2: false, carriers: 3780, snr, cfo: 0.0, ppm: 0.0, bw: 8.0, seconds: 0.6, echoes: Vec::new() }
    }

    fn config(&self) -> SignalConfig {
        SignalConfig {
            tx: TxConfig {
                header: self.header,
                carriers: self.carriers,
                profile: Profile { map: self.map, rate: self.rate, mode2: self.mode2 },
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
    let p = Profile { map: c.map, rate: c.rate, mode2: c.mode2 };
    let per_sec = net_bitrate(c.header, &p, symbol_rate_for(c.bw)) / TS_BITS as f64;
    println!("{name}: {} good, {} wrong, {} missing, first at {:?} s (about {per_sec:.0} packets/s)", o.good, o.wrong, o.missing, o.first_good);
    assert_eq!(o.wrong, 0, "{name}: wrong packets");
    assert!(o.good as f64 > 0.3 * per_sec * c.seconds, "{name}: {} packets", o.good);
    assert_eq!(o.missing, 0, "{name}: packets missing");
}

#[test]
fn pn945_64qam_06() {
    let c = Case::new(Header::Pn945, Mapping::Qam64, Rate::R06, 22.0);
    let o = c.run(16384);
    expect_clean("PN945 64QAM 0.6 at 22 dB", &c, &o);
}
