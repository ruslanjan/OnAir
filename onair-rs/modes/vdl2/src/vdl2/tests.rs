// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::tx::{Options, Vdl2Gen};
use super::rx::{RATE, Vdl2Rx};
use crate::common::testutil::{bad_input, run};
use onair_core::Receiver;

fn decode(o: Options, secs: f64, block: usize) -> (Vec<onair_core::Decode>, usize) {
    let mut g = Vdl2Gen::new(o);
    g.keep_log = true;
    let mut rx = Vdl2Rx::new();
    rx.set_param("track", "false").unwrap();
    let (d, _) = run(&mut g, &mut rx, RATE, secs, block);
    let sent = g.sent.iter().filter(|s| s.0 < secs - 0.1).count();
    (d, sent)
}

#[test]
fn clean_signal_decodes() {
    let (d, sent) = decode(Options::default(), 12.0, 4096);
    eprintln!("sent {sent} got {}", d.len());
    for x in d.iter().take(40) {
        eprintln!("{}", x.summary);
    }
    assert!(sent > 20);
    assert!(d.len() + 1 >= sent, "sent {sent} decoded {}", d.len());
}
