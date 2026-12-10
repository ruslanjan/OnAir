// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HD Radio: the test signal through the receiver.

use crate::hd::rx::{HdrReceiver, RATE};
use crate::hd::txgen::{CONTENT, GenConfig, HdrGen, Waveform};
use rusty_air_sdr_core::{Complex32, Generator, Receiver, RxOutput};
use rusty_air_sdr_dsp::resample::Resampler;

pub struct Run {
    pub rx: HdrReceiver,
    pub decodes: Vec<String>,
    pub positions: Vec<(f64, f64)>,
    pub images: Vec<String>,
    pub audio: usize,
}

#[derive(Clone, Copy, PartialEq)]
pub enum Channel {
    Clean,
    Mirror,
    /// sample clock error, ppm
    Clock(f64),
}

pub fn run(cfg: GenConfig, secs: f64, block: usize) -> Run {
    run_ch(cfg, secs, block, Channel::Clean)
}

pub fn run_ch(cfg: GenConfig, secs: f64, block: usize, ch: Channel) -> Run {
    let mut g = HdrGen::with_config(cfg);
    let mut rx = HdrReceiver::new();
    let total = (secs * RATE) as usize;
    let mut raw = vec![Complex32::new(0.0, 0.0); 65536];
    let mut buf: Vec<Complex32> = Vec::new();
    let mut rs = match ch {
        Channel::Clock(ppm) => Some(Resampler::with_passband(
            RATE,
            RATE * (1.0 + ppm * 1e-6),
            0.9,
        )),
        _ => None,
    };
    let mut tmp = Vec::new();
    let mut out = RxOutput::default();
    let mut r = Run {
        rx: HdrReceiver::new(),
        decodes: vec![],
        positions: vec![],
        images: vec![],
        audio: 0,
    };
    let mut done = 0;
    while done < total {
        while buf.len() < block.min(total - done) {
            g.generate(&mut raw);
            match (&mut rs, ch) {
                (Some(rs), _) => {
                    rs.process(&raw, &mut tmp);
                    buf.extend_from_slice(&tmp);
                }
                (None, Channel::Mirror) => buf.extend(raw.iter().map(|v| v.conj())),
                _ => buf.extend_from_slice(&raw),
            }
        }
        let n = block.min(total - done);
        out.clear();
        rx.process(&buf[..n], &mut out);
        buf.drain(..n);
        for d in &out.decodes {
            r.decodes.push(d.summary.clone());
            if let Some(p) = d.position {
                r.positions.push(p);
            }
        }
        for i in &out.images {
            if i.key.starts_with("hdr_lot") {
                assert!(i.is_valid());
                r.images.push(i.key.clone());
            }
        }
        if let Some(a) = &out.audio {
            r.audio += a.samples.len();
        }
        done += n;
    }
    r.rx = rx;
    r
}

fn cfg(w: Waveform, snr: f64, cfo: f64) -> GenConfig {
    GenConfig {
        waveform: w,
        snr_db: snr,
        cfo_hz: cfo,
        ..Default::default()
    }
}

/// The station, both programs' PSD and the logo, as decodes; the location on the station decode.
fn check_full(r: &Run, programs: usize) {
    let v = r.rx.view();
    assert_eq!(v.call_sign, CONTENT.call_sign, "{:?}", r.decodes);
    assert_eq!(v.station_name, CONTENT.name);
    assert_eq!(v.long_name, CONTENT.long_name);
    assert_eq!(v.slogan, CONTENT.slogan);
    assert_eq!(v.message, CONTENT.message);
    assert_eq!(v.country, "US");
    assert_eq!(v.facility_id, CONTENT.facility_id as i32);
    assert!(
        r.decodes
            .iter()
            .any(|d| d == "WONR \"RustyAirSDR HD\", ONAIR HD RADIO TEST STATION"),
        "{:?}",
        r.decodes
    );
    assert!(
        r.decodes
            .contains(&format!("WONR slogan: {}", CONTENT.slogan)),
        "{:?}",
        r.decodes
    );
    assert!(
        r.decodes
            .contains(&format!("WONR message: {}", CONTENT.message)),
        "{:?}",
        r.decodes
    );
    assert!(
        r.positions
            .iter()
            .any(|p| (p.0 - CONTENT.lat).abs() < 1e-3 && (p.1 - CONTENT.lon).abs() < 1e-3),
        "{:?}",
        r.positions
    );
    for p in CONTENT
        .programs
        .iter()
        .chain(std::iter::once(&CONTENT.extended))
        .take(programs)
    {
        let want = format!("HD{}: {} / {}", p.number + 1, p.title, p.artist);
        assert!(r.decodes.contains(&want), "{want} not in {:?}", r.decodes);
        let pr = v
            .programs
            .iter()
            .find(|x| x.number == p.number)
            .expect("program");
        assert_eq!(pr.name, p.sig_name);
        // (AM: the first P3 frame after sync may be partly wrong: its M bits are from before the sync)
        assert!(
            pr.packets_ok > 0 && pr.packets_bad * 4 <= pr.packets_ok,
            "{pr:?}"
        );
    }
    assert!(
        r.decodes
            .iter()
            .any(|d| d.starts_with("File rusty_air_sdr_logo.png (1180 bytes")),
        "{:?}",
        r.decodes
    );
    assert!(
        r.images.iter().any(|k| k == "hdr_lot_1000_1"),
        "{:?}",
        r.images
    );
    // one decode per message
    let mut s = r.decodes.clone();
    s.sort();
    s.dedup();
    assert_eq!(s.len(), r.decodes.len(), "{:?}", r.decodes);
    assert!(r.audio > 0);
}

#[test]
fn fm_mp1_decodes_everything() {
    let r = run(cfg(Waveform::FmMp1, 10.0, 1234.0), 8.0, 65536);
    check_full(&r, 2);
    let t = r.rx.telemetry();
    assert_eq!((t.band, t.mode_name.as_str(), t.p1_bad), (1, "MP1", 0));
    assert!((t.cfo_hz - 1234.0).abs() < 5.0, "{t:?}");
}

#[test]
fn fm_mp3_extended_partitions() {
    let r = run(cfg(Waveform::FmMp3, 10.0, -3000.0), 9.0, 65536);
    let t = r.rx.telemetry();
    assert_eq!(t.mode_name, "MP3", "{t:?}");
    assert!(t.p3_ok > 0 && t.p3_bad == 0, "{t:?}");
    check_full(&r, 3);
}

#[test]
fn am_ma1_decodes_everything() {
    let r = run(cfg(Waveform::AmMa1, 15.0, 40.0), 15.0, 65536);
    let t = r.rx.telemetry();
    assert_eq!((t.band, t.mode_name.as_str()), (2, "MA1"), "{t:?}");
    assert!(t.p3_ok > 0, "{t:?}");
    check_full(&r, 2);
}

#[test]
fn am_ma3_all_digital() {
    let r = run(cfg(Waveform::AmMa3, 16.0, -25.0), 15.0, 65536);
    let t = r.rx.telemetry();
    assert_eq!((t.band, t.mode_name.as_str()), (2, "MA3"), "{t:?}");
    assert!(t.p3_ok >= 3 && t.p3_bad <= 1, "{t:?}");
    check_full(&r, 2);
}

#[test]
fn fm_low_snr_threshold() {
    // P1 at rate 2/5 still decodes at 3 dB per subcarrier (2 dB is the edge)
    let r = run(
        GenConfig {
            seed: 5,
            ..cfg(Waveform::FmMp1, 3.0, 500.0)
        },
        8.0,
        65536,
    );
    let t = r.rx.telemetry();
    assert!(t.p1_ok >= 3, "{t:?}");
    assert_eq!(r.rx.view().call_sign, "WONR");
}

#[test]
fn am_low_snr_threshold() {
    let r = run(
        GenConfig {
            seed: 9,
            ..cfg(Waveform::AmMa1, 11.0, 0.0)
        },
        15.0,
        65536,
    );
    let t = r.rx.telemetry();
    // P1 (rate 5/12 on the primary sidebands) at 11 dB per primary subcarrier; P3 on the 13 dB weaker sidebands needs about 15 dB
    assert!(t.p1_ok >= 32 && t.p1_bad == 0, "{t:?}");
    assert_eq!(r.rx.view().call_sign, "WONR");
}

#[test]
fn emergency_alert() {
    let text = "Test of the emergency alert system";
    let c = GenConfig {
        alert: Some(text.into()),
        ..cfg(Waveform::FmMp1, 12.0, 0.0)
    };
    let r = run(c, 8.0, 65536);
    assert!(
        r.decodes
            .iter()
            .any(|d| d == &format!("Emergency alert: {text}")),
        "{:?}",
        r.decodes
    );
}

#[test]
fn mirrored_am_spectrum() {
    let r = run_ch(
        cfg(Waveform::AmMa1, 15.0, 0.0),
        15.0,
        65536,
        Channel::Mirror,
    );
    assert!(r.rx.telemetry().mirrored);
    assert_eq!(r.rx.view().call_sign, "WONR", "{:?}", r.rx.telemetry());
}

#[test]
fn clock_offset_fm() {
    let r = run_ch(
        cfg(Waveform::FmMp1, 12.0, 700.0),
        8.0,
        65536,
        Channel::Clock(40.0),
    );
    let t = r.rx.telemetry();
    assert!(t.p1_ok >= 3 && t.p1_bad == 0, "{t:?}");
    assert_eq!(r.rx.view().call_sign, "WONR");
}

#[test]
fn clock_offset_am() {
    let r = run_ch(
        cfg(Waveform::AmMa1, 20.0, 0.0),
        15.0,
        65536,
        Channel::Clock(-30.0),
    );
    let t = r.rx.telemetry();
    assert!(t.p1_ok >= 32 && t.p3_ok >= 2, "{t:?}");
    assert!(
        (r.rx.clock_step() - (1.0 - 30e-6)).abs() < 5e-6,
        "{}",
        r.rx.clock_step()
    );
    assert_eq!(r.rx.view().call_sign, "WONR");
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let c = || cfg(Waveform::FmMp1, 12.0, 10.0);
    let a = run(c(), 6.0, 4096).decodes;
    assert!(a.len() >= 3, "{a:?}");
    assert_eq!(a, run(c(), 6.0, 37).decodes);
    assert_eq!(a, run(c(), 6.0, 1).decodes);
}

#[test]
fn garbage_does_not_panic() {
    let mut rx = HdrReceiver::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut n = crate::util::Noise::new(3);
    let mut x: Vec<Complex32> = (0..400_000)
        .map(|_| Complex32::new(n.gauss() * 1e3, n.gauss()))
        .collect();
    for i in (0..x.len()).step_by(97) {
        x[i] = Complex32::new(f32::NAN, f32::INFINITY);
    }
    rx.process(&x, &mut out);
    let z = vec![Complex32::new(0.0, 0.0); 300_000];
    rx.process(&z, &mut out);
    assert!(out.decodes.is_empty());
    assert!(!rx.status().locked);
    rx.reset();
    rx.process(&x[..1000], &mut out);
}

#[test]
fn layer2_garbage_does_not_panic() {
    use crate::hd::l2::L2Decoder;
    let mut l2 = L2Decoder::new();
    let mut n = crate::util::Noise::new(77);
    for len in [80usize, 146_176, 4608, 2304, 3750, 24_000, 30_000, 5, 0] {
        for _ in 0..3 {
            let b: Vec<u8> = (0..len).map(|_| n.byte() & 1).collect();
            l2.push_pids(&b);
            l2.push_transfer(&b, 0);
        }
    }
    let _ = l2.view();
}
