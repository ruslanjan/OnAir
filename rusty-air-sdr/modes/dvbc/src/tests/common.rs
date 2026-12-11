// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use rusty_air_sdr_mode_tvcore::tsgen::{TsGen, TsGenConfig};
use std::sync::{Arc, Mutex};

/// A packet source that remembers what it sent.
pub fn recorded_source() -> (
    Box<dyn FnMut() -> [u8; 188] + Send>,
    Arc<Mutex<Vec<[u8; 188]>>>,
) {
    let sent = Arc::new(Mutex::new(Vec::new()));
    let s2 = sent.clone();
    let mut g = TsGen::new(TsGenConfig::default());
    let mut n = 0u32;
    (
        Box::new(move || {
            let mut p = g.next_packet();
            // a counter in the payload of null packets makes every packet unique
            n = n.wrapping_add(1);
            if p[1] & 0x1F == 0x1F && p[2] == 0xFF {
                p[4..8].copy_from_slice(&n.to_be_bytes());
            }
            s2.lock().unwrap().push(p);
            p
        }),
        sent,
    )
}

/// The received packets continue the sent stream (every one equal to the sent packet at its place, none missing
/// in between); returns how many matched.
pub fn check_exact(sent: &[[u8; 188]], got: &[[u8; 188]]) -> usize {
    assert!(!got.is_empty(), "no packets received");
    // find where the first received packet sits (packets repeat: try every candidate)
    let starts: Vec<usize> = (0..sent.len()).filter(|&i| sent[i] == got[0]).collect();
    assert!(
        !starts.is_empty(),
        "first packet not found in the sent stream"
    );
    for &s in &starts {
        if got.len() + s <= sent.len() && got.iter().zip(&sent[s..]).all(|(a, b)| a == b) {
            return got.len();
        }
    }
    let s = starts[0];
    let bad = got
        .iter()
        .zip(&sent[s..])
        .position(|(a, b)| a != b)
        .unwrap_or(0);
    panic!(
        "received stream differs from the sent one at packet {bad} of {} (start {s})",
        got.len()
    );
}
