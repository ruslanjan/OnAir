// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Generator through receiver: clean, noisy, multipath, offsets, block sizes and junk input.

use crate::fec::TS_BYTES;
use crate::modulator::{AtscGen, Channel, Echo};
use crate::receiver::{ATSC, AtscReceiver, RATE};
use onair_core::{Complex32, Generator, Receiver, RxOutput};

struct Run {
    rx: AtscReceiver,
    sent: Vec<[u8; TS_BYTES]>,
    got: Vec<([u8; TS_BYTES], bool)>,
    services: Vec<String>,
}

fn run(ch: Channel, seconds: f64, block: usize) -> Run {
    let mut g = AtscGen::new(ATSC, RATE, ch);
    g.set_log(true);
    let mut rx = AtscReceiver::new(RATE);
    rx.set_capture(true);
    let total = (seconds * RATE) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); 65536];
    let mut out = RxOutput::default();
    let mut services = Vec::new();
    let mut done = 0;
    while done < total {
        let n = buf.len().min(total - done);
        g.generate(&mut buf[..n]);
        for c in buf[..n].chunks(block) {
            rx.process(c, &mut out);
            for d in out.decodes.drain(..) {
                services.push(d.summary);
            }
            out.clear();
        }
        done += n;
    }
    let sent = g.take_log();
    let got = rx.take_capture();
    Run { rx, sent, got, services }
}

/// The received packets against the sent ones: (good, bad), after checking that every good
/// packet is the one sent at its place (aligned on the first good packet that is not a null packet).
fn compare(r: &Run) -> (usize, usize) {
    let is_null = |p: &[u8; TS_BYTES]| p[1] & 0x1F == 0x1F && p[2] == 0xFF;
    let Some(first) = r.got.iter().position(|p| p.1 && !is_null(&p.0)) else {
        return (0, r.got.len());
    };
    let start = r.sent.iter().position(|s| *s == r.got[first].0).expect("first good packet was never sent");
    let off = start as i64 - first as i64;
    let mut good = 0;
    let mut bad = 0;
    for (i, (p, ok)) in r.got.iter().enumerate() {
        let k = i as i64 + off;
        if *ok {
            assert!(k >= 0 && (k as usize) < r.sent.len(), "packet {i} out of range");
            assert_eq!(&p[..], &r.sent[k as usize][..], "packet {i} differs from the one sent");
            good += 1;
        } else {
            bad += 1;
        }
    }
    (good, bad)
}

fn has_services(r: &Run) -> bool {
    let a = r.services.iter().any(|s| s.contains("ONAIR-1"));
    let b = r.services.iter().any(|s| s.contains("ONAIR-2"));
    a && b
}

#[test]
fn clean_signal_bit_exact() {
    let r = run(Channel::default(), 0.6, 4096);
    let (good, bad) = compare(&r);
    eprintln!("clean: {good} good {bad} bad, services {:?}, {:?}", r.services, r.rx.telemetry().snr_db);
    assert!(good > 3000, "{good} packets");
    assert_eq!(bad, 0);
    assert!(has_services(&r), "{:?}", r.services);
    assert!(r.rx.status().locked);
}
