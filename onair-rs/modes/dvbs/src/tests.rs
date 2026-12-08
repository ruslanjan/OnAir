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
        let mut fe = Front::new(FrontConfig { fs: 4e6, symbol_rate: 1e6, center_hz: 0.0, roll_off: 0.35 });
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
            if let Some(q) = prev { assert_eq!(n, q + 1); }
            prev = Some(n);
        }
    }
}

fn s2_run(step: crate::s2::tx::Step, esn0: f64, cfo: f64, ppm: f64, secs: f64) -> (usize, usize, usize) {
    use crate::s2::rx::S2SymbolRx;
    use crate::s2::tx::{S2Tx, S2TxConfig};
    let cfg = S2TxConfig { step, ..Default::default() };
    let mut tx = S2Tx::new(cfg, Some(counter_ts()), None);
    let fs = 4e6;
    let rs = 2e6;
    let c = SignalConfig { sample_rate: fs, symbol_rate: rs, esn0_db: esn0, cfo_hz: cfo, clock_ppm: ppm, ..Default::default() };
    let mut sig = Signal::new(c, Box::new(move |o| tx.generate(o)));
    let mut fe = Front::new(FrontConfig { fs, symbol_rate: rs, center_hz: 0.0, roll_off: 0.35 });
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
    eprintln!("{step:?} esn0 {esn0}: hunt {:?} frames {} ok {ok} stats {:?}", rx.last_hunt.map(|h| (h.code, h.phi)), frames.len(), rx.stats);
    (frames.len(), ok, rx.stats.hunts as usize)
}

#[test]
fn s2_symbol_level_quick() {
    use crate::s2::tx::Step;
    for (m, r, short, pil, es) in [(0, 5, false, false, 8.0), (1, 5, false, true, 10.0), (2, 7, true, false, 14.0), (3, 8, false, true, 18.0)] {
        let (n, ok, _) = s2_run(Step { modulation: m, rate: r, short, pilots: pil }, es, 15000.0, 30.0, 1.0);
        assert!(n > 5 && ok + 1 >= n, "{m} {r}: {n} {ok}");
    }
}

/// Runs a symbol source through the whole demodulator; returns the packets.
pub(crate) fn demod_run(src: crate::signal::SymbolSource, c: SignalConfig, secs: f64, standard: crate::demod::Standard) -> (crate::demod::Collect, crate::demod::DemodStatus) {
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
        if p[1] & 0x80 != 0 { continue; }
        let v = u32::from_be_bytes([p[4], p[5], p[6], p[7]]);
        if let Some(q) = prev { assert_eq!(v, q + 1, "gap after {q}"); }
        prev = Some(v);
        n += 1;
    }
    n
}

#[test]
fn demod_s2_and_s1_quick() {
    use crate::s2::tx::{S2Tx, S2TxConfig};
    let c = SignalConfig { sample_rate: 10e6, symbol_rate: 5e6, esn0_db: 10.0, cfo_hz: 120e3, clock_ppm: 40.0, ..Default::default() };
    let mut tx = S2Tx::new(S2TxConfig::default(), Some(counter_ts()), None);
    let (o, st) = demod_run(Box::new(move |s| tx.generate(s)), c, 0.6, crate::demod::Standard::Auto);
    eprintln!("S2: {} packets, {:?}", o.packets.len(), st);
    assert!(check_counter(&o.packets) > 1000);
    let mut tx = S1Tx::new(2, Some(counter_ts()));
    let (o, st) = demod_run(Box::new(move |s| tx.generate(s)), c, 0.6, crate::demod::Standard::Auto);
    eprintln!("S1: {} packets, {:?}", o.packets.len(), st);
    assert!(check_counter(&o.packets) > 1000);
}
