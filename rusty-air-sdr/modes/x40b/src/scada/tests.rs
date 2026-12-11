// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the SCADA mode (port of `tests/x40/test_x40_scada.cpp`).

use super::*;
use crate::common::testutil::*;
use rusty_air_sdr_core::RxOutput;

fn frame(t: f64, b: &[u8], proto: Proto, ok: bool) -> Frame {
    Frame {
        time_sec: t,
        bytes: b.to_vec(),
        proto: Some(proto),
        crc_ok: ok,
        link: "test".into(),
        ..Default::default()
    }
}
fn dev(t: &Tracker, proto: Proto, addr: i32) -> Option<Device> {
    t.devices()
        .into_iter()
        .find(|d| d.proto == proto && d.addr == addr)
}
fn point(t: &Tracker, proto: Proto, addr: i32, table: i32, idx: i32) -> String {
    dev(t, proto, addr).map_or("?".into(), |d| d.point(table, idx))
}
fn last(t: &Tracker) -> Message {
    t.messages().back().cloned().unwrap_or_default()
}

// ------------------------------------------------------------------ through the air

struct Got {
    raw: Vec<u8>,
    crc: String,
    proto: String,
    link: String,
    dir: String,
    pair: bool,
    rtt: f64,
}

fn got(o: &RxOutput) -> Vec<Got> {
    o.decodes
        .iter()
        .map(|d| {
            let f = |k: &str| {
                d.fields
                    .iter()
                    .find(|x| x.0 == k)
                    .map(|x| x.1.clone())
                    .unwrap_or_default()
            };
            let h = f("raw_hex");
            Got {
                raw: h
                    .split(' ')
                    .filter_map(|x| u8::from_str_radix(x, 16).ok())
                    .collect(),
                crc: f("crc"),
                proto: f("protocol"),
                link: f("link"),
                dir: f("direction"),
                pair: !f("pair_id").is_empty(),
                rtt: f("response_ms").parse().unwrap_or(-1.0),
            }
        })
        .collect()
}

#[derive(Default, Debug)]
struct Score {
    sent: usize,
    got: usize,
    wrong: usize,
    unknown: usize,
    crc_bad: usize,
    link: String,
}

fn score(o: &RxOutput, sent: &[Vec<u8>]) -> Score {
    let mut s = Score {
        sent: sent.len(),
        ..Default::default()
    };
    let mut used = vec![false; sent.len()];
    for m in got(o) {
        if m.proto == "not recognised" {
            s.unknown += 1;
            continue;
        }
        if m.crc == "failed" {
            s.crc_bad += 1;
            continue;
        }
        match (0..sent.len()).find(|&i| !used[i] && sent[i] == m.raw) {
            Some(i) => {
                used[i] = true;
                s.got += 1;
                s.link = m.link;
            }
            None => s.wrong += 1,
        }
    }
    s
}

#[derive(Clone, Copy, PartialEq)]
enum Fm {
    N1,
    E1,
    O1,
    Hdlc,
    HdlcNrzi,
}

fn bursts(frames: &[Vec<u8>], fm: Fm, gap: f64) -> Vec<(Vec<u8>, f64)> {
    frames
        .iter()
        .map(|f| {
            let b = match fm {
                Fm::Hdlc => hdlc_bits(f, false),
                Fm::HdlcNrzi => hdlc_bits(f, true),
                Fm::N1 => uart_bits(f, 0),
                Fm::E1 => uart_bits(f, 1),
                Fm::O1 => uart_bits(f, 2),
            };
            (b, gap)
        })
        .collect()
}

fn air(p: &Phy, a: &Air, fm: Fm, frames: &[Vec<u8>]) -> (Score, RxOutput) {
    let (x, _) = render(p, a, &bursts(frames, fm, 0.04), 0.25, 1.4);
    let o = run(receiver().as_mut(), &x, 4096);
    (score(&o, frames), o)
}

fn number_after(s: &str, key: &str) -> f64 {
    s.find(key)
        .map(|k| {
            let t: String = s[k + key.len()..]
                .chars()
                .take_while(|c| c.is_ascii_digit() || *c == '.' || *c == '-')
                .collect();
            t.parse().unwrap_or(-1.0)
        })
        .unwrap_or(-1.0)
}

mod air;
mod proto;
use proto::*;
