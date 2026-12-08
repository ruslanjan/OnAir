// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use crate::fec::TiConfig;
use crate::ofdm_gen::OfdmGenerator;
use crate::ofdm::*;
use crate::rx::{OfdmReceiver, TsEvent};
use onair_core::Complex32;

/// Deterministic Gaussian noise (xorshift + Box-Muller).
pub struct Noise(u64);
impl Noise {
    pub fn new(seed: u64) -> Self {
        Noise(seed | 1)
    }
    fn u(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        ((self.0 >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    pub fn gauss(&mut self) -> f32 {
        let (a, b) = (self.u(), self.u());
        ((-2.0 * a.ln()).sqrt() * (std::f64::consts::TAU * b).cos()) as f32
    }
}

fn counter_source() -> crate::ofdm_gen::PacketSource {
    let mut n: u32 = 0;
    Box::new(move || {
        let mut p = [0u8; 188];
        p[0] = 0x47;
        p[1] = 0x01;
        p[2] = 0x00;
        p[3] = 0x10 | (n & 15) as u8;
        p[4..8].copy_from_slice(&n.to_be_bytes());
        n += 1;
        p
    })
}

/// Runs the SH-A chain at the native rate; returns the packets received.
fn ofdm_run(p: Params, snr_db: f64, cfo_hz: f64, symbols: usize, lp: bool) -> (Vec<[u8; 188]>, crate::rx::OfdmStatus) {
    let mut g = OfdmGenerator::new(p, counter_source(), Some(counter_source()));
    let fs = g.sample_rate();
    let mut rx = OfdmReceiver::new(fs);
    rx.set_low_priority(lp);
    let mut noise = Noise::new(7);
    let sigma = (10f64.powf(-snr_db / 10.0) / 2.0).sqrt() as f32;
    let mut sym = Vec::new();
    let mut ev = Vec::new();
    let mut ph = 0.0f64;
    let dph = std::f64::consts::TAU * cfo_hz / fs;
    for _ in 0..symbols {
        g.next_symbol(&mut sym);
        for v in sym.iter_mut() {
            *v = *v * Complex32::new(ph.cos() as f32, ph.sin() as f32)
                + Complex32::new(sigma * noise.gauss(), sigma * noise.gauss());
            ph = (ph + dph) % std::f64::consts::TAU;
        }
        rx.feed(&sym, &mut ev);
    }
    let pk = ev
        .iter()
        .filter_map(|e| match e {
            TsEvent::Packet(p) => Some(*p),
            _ => None,
        })
        .collect();
    (pk, rx.status())
}

fn check_counter(pk: &[[u8; 188]]) {
    for w in pk.windows(2) {
        let a = u32::from_be_bytes(w[0][4..8].try_into().unwrap());
        let b = u32::from_be_bytes(w[1][4..8].try_into().unwrap());
        assert_eq!(b, a + 1, "packet sequence");
    }
}

#[test]
fn ofdm_2k_qpsk() {
    let p = Params {
        ti: TiConfig { common_multiplier: 2, ..Default::default() },
        ..Default::default()
    };
    let t = std::time::Instant::now();
    let (pk, st) = ofdm_run(p, 8.0, 3000.0, 68 * 40, false);
    eprintln!("{} packets {:?} {:?}", pk.len(), st, t.elapsed());
    assert!(pk.len() > 300);
    check_counter(&pk);
}

fn tdm_run(
    p: crate::tdm::TdmParams,
    fs: f64,
    snr_db: f64,
    cfo_hz: f64,
    ppm: f64,
    seconds: f64,
    fixed_rate: bool,
) -> (Vec<[u8; 188]>, crate::tdm::TdmStatus) {
    use crate::tdm::*;
    let mut sig = TdmSignal::new(p, counter_source(), fs, snr_db, cfo_hz, ppm, 0.25, 3);
    let mut rx = TdmReceiver::new(fs, p.bw_mhz);
    if fixed_rate {
        rx.set_symbol_rate(p.symbol_rate());
    }
    let mut buf = vec![Complex32::new(0.0, 0.0); 8192];
    let mut ev = Vec::new();
    let mut done = 0.0;
    while done < seconds * fs {
        sig.generate(&mut buf);
        rx.feed(&buf, &mut ev);
        done += buf.len() as f64;
    }
    let pk = ev
        .iter()
        .filter_map(|e| match e {
            TsEvent::Packet(p) => Some(*p),
            _ => None,
        })
        .collect();
    (pk, rx.status())
}

#[test]
fn tdm_qpsk() {
    let p = crate::tdm::TdmParams {
        roll: 1,
        ofdm_guard: 2,
        ti: TiConfig { common_multiplier: 1, ..Default::default() },
        ..Default::default()
    };
    let t = std::time::Instant::now();
    let (pk, st) = tdm_run(p, 64e6 / 7.0, 8.0, 5000.0, 20.0, 1.2, true);
    eprintln!("{} packets {:?} {:?}", pk.len(), st, t.elapsed());
    assert!(pk.len() > 300);
    check_counter(&pk);
}
