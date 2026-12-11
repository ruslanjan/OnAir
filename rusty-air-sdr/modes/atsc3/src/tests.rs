// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! End to end: the generator through a channel into the receiver.

use crate::generator::{AUDIO_TSI, Atsc3Gen, Channel, SERVICE_ID, slt_xml};
use crate::receiver::{Atsc3Receiver, RATE};
use rusty_air_sdr_core::{Complex32, Generator, Receiver, RxOutput};

struct Run {
    rx: Atsc3Receiver,
    sent: Vec<(u32, u32, Vec<u8>)>,
    out: RxOutput,
}

fn run(ch: Channel, seconds: f64, block: usize) -> Run {
    let mut g = Atsc3Gen::new(ch);
    g.station.keep_sent = true;
    let mut rx = Atsc3Receiver::new(RATE);
    rx.set_logging(true);
    let mut out = RxOutput::default();
    let total = (seconds * RATE) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); block.max(1)];
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        rx.process(&buf[..n], &mut out);
        done += n;
    }
    Run {
        rx,
        sent: g.station.sent.clone(),
        out,
    }
}

/// The objects received must be ones that were sent, bit for bit; returns how many media segments came.
fn check(r: &mut Run) -> usize {
    let log = r.rx.take_log();
    assert!(
        r.rx.services().iter().any(|s| s.service_id == SERVICE_ID),
        "no SLT"
    );
    assert!(log.lls.iter().any(|(id, x)| *id == 1 && *x == slt_xml()));
    let mut media = 0;
    for o in &log.objects {
        assert!(
            r.sent
                .iter()
                .any(|(t, i, d)| *t == o.tsi && *i == o.toi && *d == o.data),
            "object tsi {} toi {} not as sent",
            o.tsi,
            o.toi
        );
        if o.tsi == AUDIO_TSI && o.code_point == 8 {
            media += 1;
        }
    }
    assert_eq!(r.rx.selected(), Some(SERVICE_ID));
    assert_eq!(r.rx.components().len(), 1);
    media
}

#[test]
fn clean_signal_end_to_end() {
    let mut r = run(Channel::default(), 1.2, 4096);
    let media = check(&mut r);
    assert!(media >= 2, "{media} media segments");
    // the TV front end got the remuxed stream: a service with an audio stream, and sound
    let sv = &r.rx.frontend().snapshot().services;
    assert!(
        sv.iter()
            .any(|s| s.id as u32 == SERVICE_ID && !s.streams.is_empty()),
        "{sv:?}"
    );
    let sound = r.out.audio.as_ref().map(|a| a.samples.len()).unwrap_or(0);
    assert!(sound > 0, "no sound from the player");
    assert!(r.out.tables.iter().any(|t| t.key == "atsc3_services"));
    assert!(r.out.decodes.iter().any(|d| d.summary.contains("RustyAirSDR 3")));
    assert!(r.rx.status().locked);
}

fn objects(r: &mut Run) -> Vec<(u32, u32, Vec<u8>)> {
    r.rx.take_log()
        .objects
        .into_iter()
        .map(|o| (o.tsi, o.toi, o.data))
        .collect()
}

/// 2.5 dB SNR (noise over the whole 6.912 MHz band against the mean power of the signal), +3.21 kHz, +15 ppm.
#[test]
fn noise_and_offsets() {
    let ch = Channel {
        snr_db: Some(2.5),
        cfo_hz: 3_210.0,
        sro_ppm: 15.0,
        seed: 7,
        lead_in: 0.0137,
    };
    let mut r = run(ch, 1.3, 4096);
    let media = check(&mut r);
    assert!(media >= 3, "{media} media segments");
    let s = r.rx.sync_stats();
    assert!((s.cfo_hz - 3_210.0).abs() < 20.0, "cfo {}", s.cfo_hz);
    assert!((s.sro_ppm - 15.0).abs() < 2.0, "sro {}", s.sro_ppm);
    assert_eq!(r.rx.stats.blocks_bad, 0);
}

/// A large carrier offset (several carrier spacings of the bootstrap) and a slow clock at 10 dB.
#[test]
fn large_offset_slow_clock() {
    let ch = Channel {
        snr_db: Some(10.0),
        cfo_hz: -11_730.0,
        sro_ppm: -40.0,
        seed: 11,
        lead_in: 0.05,
    };
    let mut r = run(ch, 1.3, 4096);
    let media = check(&mut r);
    assert!(media >= 3, "{media} media segments");
    assert!((r.rx.sync_stats().cfo_hz + 11_730.0).abs() < 20.0);
}

/// Below the threshold nothing wrong comes out (the FEC checks hold the line), and nothing panics.
#[test]
fn below_threshold_no_false_output() {
    let ch = Channel {
        snr_db: Some(-1.0),
        seed: 3,
        ..Default::default()
    };
    let mut r = run(ch, 0.45, 4096);
    for (t, i, d) in objects(&mut r) {
        assert!(r.sent.iter().any(|x| x.0 == t && x.1 == i && x.2 == d));
    }
}

/// Blocks of 1, 37 and 4096 samples give the same objects.
#[test]
fn block_sizes_agree() {
    let ch = Channel {
        snr_db: Some(15.0),
        cfo_hz: 1_000.0,
        seed: 5,
        ..Default::default()
    };
    let mut want = None;
    for block in [4096, 37, 1] {
        let mut r = run(ch, 0.62, block);
        let got = objects(&mut r);
        assert!(
            got.iter().any(|o| o.0 == AUDIO_TSI && o.1 == 1),
            "block {block}: no media segment"
        );
        match &want {
            None => want = Some(got),
            Some(w) => assert_eq!(&got, w, "block {block}"),
        }
    }
}

/// Noise, NaN, huge values, empty blocks: no panic, no output.
#[test]
fn garbage_input() {
    let mut rx = Atsc3Receiver::new(RATE);
    rx.set_logging(true);
    let mut out = RxOutput::default();
    let mut nz = crate::util::Noise::new(99);
    rx.process(&[], &mut out);
    for k in 0..40 {
        let v: Vec<Complex32> = (0..50_000)
            .map(|i| match (k + i) % 97 {
                0 => Complex32::new(f32::NAN, 1.0),
                1 => Complex32::new(f32::INFINITY, -1e30),
                _ => Complex32::new(nz.gauss(), nz.gauss()),
            })
            .collect();
        rx.process(&v, &mut out);
    }
    let _ = rx.status();
    assert!(rx.services().is_empty());
    assert!(rx.take_log().objects.is_empty());
    // a real signal still decodes after the garbage
    let mut g = Atsc3Gen::new(Channel::default());
    let mut buf = vec![Complex32::new(0.0, 0.0); (0.5 * RATE) as usize];
    g.generate(&mut buf);
    rx.process(&buf, &mut out);
    assert!(rx.services().iter().any(|s| s.service_id == SERVICE_ID));
}

#[test]
fn params_and_reset() {
    let mut rx = Atsc3Receiver::new(RATE);
    assert!(rx.params().iter().any(|p| p.key == "atsc3_service"));
    assert!(rx.set_param("atsc3_service", "1001").is_ok());
    assert!(rx.set_param("atsc3_service", "x").is_err());
    assert!(rx.set_param("atsc3_service", "70000").is_err());
    rx.reset();
    assert_eq!(rx.params()[0].value, "1001");
}
