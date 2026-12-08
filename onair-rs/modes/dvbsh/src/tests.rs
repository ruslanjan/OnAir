// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use crate::fec::TiConfig;
use crate::ofdm::*;
use crate::ofdm_gen::OfdmGenerator;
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
fn ofdm_run(
    p: Params,
    snr_db: f64,
    cfo_hz: f64,
    symbols: usize,
    lp: bool,
) -> (Vec<[u8; 188]>, crate::rx::OfdmStatus) {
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
        ti: TiConfig {
            common_multiplier: 2,
            ..Default::default()
        },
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
        ti: TiConfig {
            common_multiplier: 1,
            ..Default::default()
        },
        ..Default::default()
    };
    let t = std::time::Instant::now();
    let (pk, st) = tdm_run(p, 64e6 / 7.0, 8.0, 5000.0, 20.0, 1.2, true);
    eprintln!("{} packets {:?} {:?}", pk.len(), st, t.elapsed());
    assert!(pk.len() > 300);
    check_counter(&pk);
}

use crate::receiver::{DvbshGen, DvbshReceiver, GenConfig, RATE};
use onair_core::{Decode, Generator, Receiver, RxOutput};

/// Feeds `seconds` of the generator through the mode receiver in blocks of `block`; returns the decodes.
fn mode_run(
    c: GenConfig,
    seconds: f64,
    block: usize,
    settings: &[(&str, &str)],
) -> (Vec<Decode>, DvbshReceiver) {
    let mut g = DvbshGen::new(c);
    let mut rx = DvbshReceiver::new();
    for (k, v) in settings {
        rx.set_param(k, v).unwrap();
    }
    let mut buf = vec![Complex32::new(0.0, 0.0); block];
    let mut out = RxOutput::default();
    let mut dec = Vec::new();
    let mut done = 0.0;
    while done < seconds * RATE {
        g.generate(&mut buf);
        out.clear();
        rx.process(&buf, &mut out);
        dec.append(&mut out.decodes);
        done += block as f64;
    }
    (dec, rx)
}

fn summaries(d: &[Decode]) -> Vec<String> {
    d.iter().map(|d| d.summary.clone()).collect()
}

fn has_services(d: &[Decode]) -> bool {
    let s = summaries(d);
    s.iter().any(|x| x.contains("OnAir One")) && s.iter().any(|x| x.contains("OnAir Two"))
}

#[test]
fn mode_default_signal() {
    let t = std::time::Instant::now();
    let c = GenConfig {
        snr_db: 0.0,
        cfo_hz: 25e3,
        sro_ppm: 30.0,
        ..Default::default()
    };
    let (d, rx) = mode_run(c, 1.2, 4096, &[]);
    eprintln!(
        "{:?}\n{}\n{:?}",
        summaries(&d),
        rx.status().text,
        t.elapsed()
    );
    assert!(has_services(&d));
    assert!(summaries(&d)[0].starts_with("Signal: DVB-SH 2K QPSK GI 1/8 rate 1/3"));
    let t = rx.signal_table();
    assert!(
        t.rows
            .iter()
            .any(|r| r[0] == "code words" && r[1].contains(" good, 0 bad"))
    );
}

#[test]
fn mode_block_sizes_agree() {
    let c = GenConfig {
        ofdm: Params {
            ti: TiConfig::default(),
            ..Default::default()
        },
        snr_db: 15.0,
        ..Default::default()
    };
    let mut g = DvbshGen::new(c);
    let mut sig = vec![Complex32::new(0.0, 0.0); (0.9 * RATE) as usize];
    g.generate(&mut sig);
    let mut first: Option<Vec<String>> = None;
    for block in [4096usize, 37, 1] {
        let t = std::time::Instant::now();
        let mut rx = DvbshReceiver::new();
        let mut out = RxOutput::default();
        let mut d = Vec::new();
        for b in sig.chunks(block) {
            out.clear();
            rx.process(b, &mut out);
            d.append(&mut out.decodes);
        }
        let s = summaries(&d);
        eprintln!("block {block}: {s:?} {:?}", t.elapsed());
        assert!(has_services(&d), "block {block}");
        match &first {
            None => first = Some(s),
            Some(f) => assert_eq!(f, &s, "block {block}"),
        }
    }
}

#[test]
fn mode_auto_width_8k_16qam() {
    // 8 MHz, 8K, 16-QAM rate 1/2: found after the 5 MHz try (everything automatic)
    let c = GenConfig {
        ofdm: Params {
            mode: MODE_8K,
            modulation: QAM16,
            pat_hp: 8,
            guard: 3,
            bw_mhz: 8.0,
            cell_id: 0x0A0B,
            ..Default::default()
        },
        snr_db: 9.0,
        cfo_hz: -40e3,
        sro_ppm: -20.0,
        ..Default::default()
    };
    let t = std::time::Instant::now();
    let (d, rx) = mode_run(c, 1.3, 4096, &[]);
    eprintln!(
        "{:?}\n{}\n{:?}",
        summaries(&d),
        rx.status().text,
        t.elapsed()
    );
    assert!(has_services(&d));
    assert!(summaries(&d)[0].starts_with("Signal: DVB-SH 8K 16-QAM GI 1/4 rate 1/2, 8 MHz"));
    assert!(
        d[0].fields
            .iter()
            .any(|(k, v)| k == "cell_id" && v == "2571")
    );
}

#[test]
fn mode_tdm_automatic_rate() {
    // SH-B QPSK in a 5 MHz channel, roll-off 0.25, the symbol rate of OFDM GI 1/8; the symbol rate found automatically
    let c = GenConfig {
        tdm: Some(crate::tdm::TdmParams {
            roll: 1,
            ofdm_guard: 2,
            ..Default::default()
        }),
        snr_db: 3.0,
        cfo_hz: 15e3,
        sro_ppm: 40.0,
        ..Default::default()
    };
    let t = std::time::Instant::now();
    let (d, rx) = mode_run(
        c,
        3.0,
        4096,
        &[("waveform", "TDM (SH-B)"), ("bandwidth", "5 MHz")],
    );
    eprintln!(
        "{:?}\n{}\n{:?}",
        summaries(&d),
        rx.status().text,
        t.elapsed()
    );
    assert!(has_services(&d));
    assert!(summaries(&d)[0].starts_with("Signal: DVB-SH TDM QPSK"));
}

#[test]
fn ofdm_hierarchical_lp_4k() {
    let p = Params {
        mode: MODE_4K,
        modulation: QAM16,
        hier: 2,
        pat_hp: 4,
        pat_lp: 8,
        guard: 1,
        ti: TiConfig {
            common_multiplier: 1,
            ..Default::default()
        },
        ..Default::default()
    };
    let (pk, st) = ofdm_run(p, 14.0, -7000.0, 68 * 12, true);
    eprintln!("LP {} packets {:?}", pk.len(), st.stats);
    assert!(pk.len() > 200);
    check_counter(&pk);
    let (pk, _) = ofdm_run(p, 14.0, -7000.0, 68 * 12, false);
    eprintln!("HP {} packets", pk.len());
    assert!(pk.len() > 200);
    check_counter(&pk);
}

#[test]
fn ofdm_1k_narrow_channel() {
    let p = Params {
        mode: MODE_1K,
        guard: 0,
        pat_hp: 10,
        bw_mhz: 1.7,
        ti: TiConfig {
            common_multiplier: 1,
            ..Default::default()
        },
        ..Default::default()
    };
    let (pk, st) = ofdm_run(p, 7.0, 1200.0, 68 * 40, false);
    eprintln!("{} packets {:?}", pk.len(), st.stats);
    assert!(pk.len() > 200);
    check_counter(&pk);
}

#[test]
fn tdm_8psk_and_16apsk() {
    for (m, snr) in [(crate::tdm::TDM_8PSK, 7.0), (crate::tdm::TDM_16APSK, 9.0)] {
        let p = crate::tdm::TdmParams {
            modulation: m,
            roll: 2,
            ofdm_guard: 3,
            bw_mhz: 6.0,
            ti: TiConfig {
                common_multiplier: 1,
                ..Default::default()
            },
            ..Default::default()
        };
        let t = std::time::Instant::now();
        let (pk, st) = tdm_run(p, 64e6 / 7.0, snr, -9000.0, -30.0, 1.0, true);
        eprintln!(
            "mod {m}: {} packets {:?} {:?}",
            pk.len(),
            st.stats,
            t.elapsed()
        );
        assert!(pk.len() > 300, "mod {m}");
        check_counter(&pk);
    }
}

#[test]
fn junk_input_and_settings() {
    let mut rx = DvbshReceiver::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut junk = vec![Complex32::new(f32::NAN, f32::INFINITY); 5000];
    junk[7] = Complex32::new(1e30, -1e30);
    rx.process(&junk, &mut out);
    let mut n = Noise::new(99);
    let rnd: Vec<Complex32> = (0..300_000)
        .map(|_| Complex32::new(n.gauss(), n.gauss()))
        .collect();
    for w in ["OFDM (SH-A)", "TDM (SH-B)", "auto"] {
        rx.set_param("waveform", w).unwrap();
        rx.process(&rnd, &mut out);
        rx.process(&vec![Complex32::new(1.0, 0.0); 100_000], &mut out);
    }
    assert!(out.decodes.is_empty());
    assert!(!rx.status().locked);
    assert!(rx.set_param("bandwidth", "9 MHz").is_err());
    assert!(rx.set_param("tdm_symbol_rate", "NaN").is_err());
    assert!(rx.set_param("low_priority", "maybe").is_err());
    assert!(rx.set_param("no-such-key", "x").is_err());
    rx.set_param("tdm_symbol_rate", "4000000").unwrap();
    rx.set_param("bandwidth", "1.7 MHz").unwrap();
    rx.set_tuning(2177.5e6, 1e5);
    rx.process(&rnd, &mut out);
    rx.reset();
    let _ = rx.params();
}

#[test]
fn mode_auto_width_8k_16qam() {
    // 8 MHz, 8K, 16-QAM rate 1/2: found after the 5 MHz try (everything automatic)
    let c = GenConfig {
        ofdm: Params {
            mode: MODE_8K,
            modulation: QAM16,
            pat_hp: 8,
            guard: 3,
            bw_mhz: 8.0,
            cell_id: 0x0A0B,
            ..Default::default()
        },
        snr_db: 9.0,
        cfo_hz: -40e3,
        sro_ppm: -20.0,
        ..Default::default()
    };
    let t = std::time::Instant::now();
    let (d, rx) = mode_run(c, 1.3, 4096, &[]);
    eprintln!(
        "{:?}\n{}\n{:?}",
        summaries(&d),
        rx.status().text,
        t.elapsed()
    );
    assert!(has_services(&d));
    assert!(summaries(&d)[0].starts_with("Signal: DVB-SH 8K 16-QAM GI 1/4 rate 1/2, 8 MHz"));
    assert!(
        d[0].fields
            .iter()
            .any(|(k, v)| k == "cell_id" && v == "2571")
    );
}

#[test]
fn mode_tdm_automatic_rate() {
    // SH-B QPSK in a 5 MHz channel, roll-off 0.25, the symbol rate of OFDM GI 1/8; the symbol rate found automatically
    let c = GenConfig {
        tdm: Some(crate::tdm::TdmParams {
            roll: 1,
            ofdm_guard: 2,
            ..Default::default()
        }),
        snr_db: 3.0,
        cfo_hz: 15e3,
        sro_ppm: 40.0,
        ..Default::default()
    };
    let t = std::time::Instant::now();
    let (d, rx) = mode_run(
        c,
        3.0,
        4096,
        &[("waveform", "TDM (SH-B)"), ("bandwidth", "5 MHz")],
    );
    eprintln!(
        "{:?}\n{}\n{:?}",
        summaries(&d),
        rx.status().text,
        t.elapsed()
    );
    assert!(has_services(&d));
    assert!(summaries(&d)[0].starts_with("Signal: DVB-SH TDM QPSK"));
}

#[test]
fn ofdm_hierarchical_lp_4k() {
    let p = Params {
        mode: MODE_4K,
        modulation: QAM16,
        hier: 2,
        pat_hp: 4,
        pat_lp: 8,
        guard: 1,
        ti: TiConfig {
            common_multiplier: 1,
            ..Default::default()
        },
        ..Default::default()
    };
    let (pk, st) = ofdm_run(p, 14.0, -7000.0, 68 * 12, true);
    eprintln!("LP {} packets {:?}", pk.len(), st.stats);
    assert!(pk.len() > 200);
    check_counter(&pk);
    let (pk, _) = ofdm_run(p, 14.0, -7000.0, 68 * 12, false);
    eprintln!("HP {} packets", pk.len());
    assert!(pk.len() > 200);
    check_counter(&pk);
}

#[test]
fn ofdm_1k_narrow_channel() {
    let p = Params {
        mode: MODE_1K,
        guard: 0,
        pat_hp: 10,
        bw_mhz: 1.7,
        ti: TiConfig {
            common_multiplier: 1,
            ..Default::default()
        },
        ..Default::default()
    };
    let (pk, st) = ofdm_run(p, 7.0, 1200.0, 68 * 40, false);
    eprintln!("{} packets {:?}", pk.len(), st.stats);
    assert!(pk.len() > 200);
    check_counter(&pk);
}

#[test]
fn tdm_8psk_and_16apsk() {
    for (m, snr) in [(crate::tdm::TDM_8PSK, 7.0), (crate::tdm::TDM_16APSK, 9.0)] {
        let p = crate::tdm::TdmParams {
            modulation: m,
            roll: 2,
            ofdm_guard: 3,
            bw_mhz: 6.0,
            ti: TiConfig {
                common_multiplier: 1,
                ..Default::default()
            },
            ..Default::default()
        };
        let t = std::time::Instant::now();
        let (pk, st) = tdm_run(p, 64e6 / 7.0, snr, -9000.0, -30.0, 1.0, true);
        eprintln!(
            "mod {m}: {} packets {:?} {:?}",
            pk.len(),
            st.stats,
            t.elapsed()
        );
        assert!(pk.len() > 300, "mod {m}");
        check_counter(&pk);
    }
}

#[test]
fn junk_input_and_settings() {
    let mut rx = DvbshReceiver::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut junk = vec![Complex32::new(f32::NAN, f32::INFINITY); 5000];
    junk[7] = Complex32::new(1e30, -1e30);
    rx.process(&junk, &mut out);
    let mut n = Noise::new(99);
    let rnd: Vec<Complex32> = (0..300_000)
        .map(|_| Complex32::new(n.gauss(), n.gauss()))
        .collect();
    for w in ["OFDM (SH-A)", "TDM (SH-B)", "auto"] {
        rx.set_param("waveform", w).unwrap();
        rx.process(&rnd, &mut out);
        rx.process(&vec![Complex32::new(1.0, 0.0); 100_000], &mut out);
    }
    assert!(out.decodes.is_empty());
    assert!(!rx.status().locked);
    assert!(rx.set_param("bandwidth", "9 MHz").is_err());
    assert!(rx.set_param("tdm_symbol_rate", "NaN").is_err());
    assert!(rx.set_param("low_priority", "maybe").is_err());
    assert!(rx.set_param("no-such-key", "x").is_err());
    rx.set_param("tdm_symbol_rate", "4000000").unwrap();
    rx.set_param("bandwidth", "1.7 MHz").unwrap();
    rx.set_tuning(2177.5e6, 1e5);
    rx.process(&rnd, &mut out);
    rx.reset();
    let _ = rx.params();
}

#[test]
#[ignore]
fn tdm_timing_profile() {
    use crate::tdm::*;
    let p = TdmParams {
        roll: 1,
        ofdm_guard: 2,
        ..Default::default()
    };
    let fs = 64e6 / 7.0;
    let mut sig = TdmSignal::new(p, counter_source(), fs, 5.0, 0.0, 0.0, 0.25, 3);
    let mut v = vec![Complex32::new(0.0, 0.0); (fs * 1.0) as usize];
    let t = std::time::Instant::now();
    sig.generate(&mut v);
    eprintln!("gen {:?}", t.elapsed());
    let mut s2 = TdmSignal::new(p, counter_source(), fs, 200.0, 0.0, 0.0, 0.25, 3);
    let t = std::time::Instant::now();
    s2.generate(&mut v);
    eprintln!("gen no noise {:?}", t.elapsed());
    let mut g3 = TdmGenerator::new(p, counter_source());
    let t = std::time::Instant::now();
    let mut sl = Vec::new();
    for _ in 0..(p.symbol_rate() / 2176.0) as usize {
        g3.next_slot(&mut sl);
    }
    eprintln!("slots only {:?}", t.elapsed());
    let mut f = crate::front::Front::new(crate::front::FrontConfig {
        fs,
        symbol_rate: p.symbol_rate(),
        center_hz: 0.0,
        roll_off: 0.25,
    });
    let t = std::time::Instant::now();
    let mut o = Vec::new();
    for c in v.chunks(4096) {
        f.process(c, &mut o);
    }
    eprintln!("front {:?}", t.elapsed());
    for fixed in [true, false] {
        let mut rx = TdmReceiver::new(fs, 5.0);
        if fixed {
            rx.set_symbol_rate(p.symbol_rate());
        }
        let t = std::time::Instant::now();
        let mut ev = Vec::new();
        for c in v.chunks(4096) {
            rx.feed(c, &mut ev);
        }
        eprintln!("rx fixed {fixed} {:?} {:?}", t.elapsed(), rx.status().stats);
    }
    let mut rx = OfdmReceiver::new(sample_rate(5.0));
    let t = std::time::Instant::now();
    let mut ev = Vec::new();
    for c in v.chunks(4096) {
        rx.feed(c, &mut ev);
    }
    eprintln!("ofdm search on noise-like {:?}", t.elapsed());
}
