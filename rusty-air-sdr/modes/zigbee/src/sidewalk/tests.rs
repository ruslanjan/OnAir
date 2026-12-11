// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::proto::{self, PhyFrame};
use super::rx::SidewalkReceiver;
use super::testsig::{self, SidewalkGen};
use crate::util::Rng;
use crate::{SIDEWALK, SIDEWALK_CENTER, SIDEWALK_RATE};
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput};

fn run(rate: f64, center: f64, snr: f64, cfo: f64, secs: f64, block: usize) -> Vec<Decode> {
    let mut g = SidewalkGen::new(SIDEWALK, rate, snr, cfo, 3);
    let mut rx = SidewalkReceiver::new(SIDEWALK, rate);
    rx.set_tuning(center, 0.0);
    let mut d = Vec::new();
    let mut left = (secs * rate) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); block];
    while left > 0 {
        let n = left.min(block);
        g.fill(&mut buf[..n]);
        let mut out = RxOutput::default();
        rx.process(&buf[..n], &mut out);
        d.extend(out.decodes);
        left -= n;
    }
    d
}

#[test]
fn phy_round_trip() {
    for (psdu, _, _) in testsig::frames() {
        for v in 0..proto::CRC_VARIANTS {
            for seed in [0x1FF, 0x00F] {
                let f = PhyFrame {
                    psdu: psdu.clone(),
                    whitened: true,
                    crc_variant: v,
                    seed,
                };
                let iq = proto::modulate(&proto::encode_phy(&f), 200e3, 0.0);
                let mut x = vec![Complex32::new(0.0, 0.0); 2000];
                x.extend(iq);
                x.extend(vec![Complex32::new(0.0, 0.0); 20000]);
                let r = proto::demodulate(&x, 200e3);
                assert_eq!(r.len(), 1);
                assert_eq!(r[0].phy.psdu, psdu);
                assert!(r[0].mac.ok);
            }
        }
    }
    let m = proto::parse_mac(&testsig::frames()[1].0);
    assert_eq!(
        (m.src, m.dst, m.seq_num, m.payload_len),
        (testsig::DEVICE, 0, 7, 40)
    );
}

#[test]
fn wide_capture_noise_offset() {
    let d = run(SIDEWALK_RATE, SIDEWALK_CENTER, 12.0, 3e3, 2.1, 4096);
    let s: Vec<&str> = d.iter().map(|x| x.summary.as_str()).collect();
    assert_eq!(d.len(), 4, "{s:#?}");
    assert!(
        s[0].starts_with("beacon gateway 1122334455 PAN 0A0B0C0D0E hop seq 100 on channel"),
        "{s:#?}"
    );
    assert!(
        s[1].starts_with("data 112233445 -> 0 seq 7, 40 bytes"),
        "{s:#?}"
    );
    assert_eq!(s[0], s[2]);
}

#[test]
fn centre_unknown_and_other_rate() {
    let d = run(1.2e6, 0.0, 15.0, -2e3, 1.05, 4096);
    let s: Vec<&str> = d.iter().map(|x| x.summary.as_str()).collect();
    // at 1.2 Msps only +-2 channels are listened to: the frames on channels further out are not seen
    let expect = testsig::frames().iter().filter(|f| f.1.abs() <= 2).count();
    assert_eq!(d.len(), expect, "{s:#?}");
}

#[test]
fn block_sizes_same() {
    let s = |b| {
        run(SIDEWALK_RATE, SIDEWALK_CENTER, 15.0, 0.0, 1.0, b)
            .iter()
            .map(|x| x.summary.clone())
            .collect::<Vec<_>>()
    };
    let a = s(4096);
    assert_eq!(a.len(), 2);
    assert_eq!(a, s(37));
    assert_eq!(a, s(1));
}

#[test]
fn garbage() {
    let mut rx = SidewalkReceiver::new(SIDEWALK, SIDEWALK_RATE);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut r = Rng::new(2);
    let x: Vec<Complex32> = (0..600_000).map(|_| r.noise(0.3)).collect();
    rx.process(&x, &mut out);
    assert!(out.decodes.is_empty());
    rx.process(&vec![Complex32::new(f32::NAN, 1e30); 5000], &mut out);
    rx.set_tuning(f64::NAN, 0.0);
    rx.process(&x[..1000], &mut out);
    let mut bad = SidewalkReceiver::new(SIDEWALK, 1.0e6 + 7.0);
    bad.process(&x, &mut out);
    let _ = bad.status();
    for _ in 0..20000 {
        let n = (r.next_u32() % 40) as usize;
        let d: Vec<u8> = (0..n).map(|_| r.next_u32() as u8).collect();
        let _ = proto::describe(&proto::parse_mac(&d));
    }
}
