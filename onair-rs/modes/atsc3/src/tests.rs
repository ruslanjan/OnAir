// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! End to end: the generator through a channel into the receiver.

use crate::generator::{AUDIO_TSI, Atsc3Gen, Channel, SERVICE_ID, slt_xml};
use crate::receiver::{Atsc3Receiver, RATE};
use onair_core::{Complex32, Generator, Receiver, RxOutput};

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
    assert!(r.rx.services().iter().any(|s| s.service_id == SERVICE_ID), "no SLT");
    assert!(log.lls.iter().any(|(id, x)| *id == 1 && *x == slt_xml()));
    let mut media = 0;
    for o in &log.objects {
        assert!(
            r.sent.iter().any(|(t, i, d)| *t == o.tsi && *i == o.toi && *d == o.data),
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
    assert!(sv.iter().any(|s| s.id as u32 == SERVICE_ID && !s.streams.is_empty()), "{sv:?}");
    assert!(r.out.tables.iter().any(|t| t.key == "atsc3_services"));
    assert!(r.out.decodes.iter().any(|d| d.summary.contains("OnAir 3")));
    assert!(r.rx.status().locked);
}
