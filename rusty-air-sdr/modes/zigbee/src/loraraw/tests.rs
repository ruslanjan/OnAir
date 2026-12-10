// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::rx::LoraRawReceiver;
use super::testsig::{GenConfig, LoraRawGen, schedule};
use crate::util::{Rng, ascii};
use crate::{LORARAW, LORARAW_RATE};
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput};

fn run(rx: &mut LoraRawReceiver, c: GenConfig, block: usize) -> Vec<Decode> {
    let secs = LoraRawGen::pass_sec(&c) + 0.3;
    let rate = c.rate;
    let mut g = LoraRawGen::new(LORARAW, c);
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

fn texts(d: &[Decode]) -> Vec<String> {
    d.iter()
        .filter_map(|x| {
            x.fields
                .iter()
                .find(|(k, _)| k == "text")
                .map(|(_, v)| v.clone())
        })
        .collect()
}

#[test]
fn auto_search_whole_schedule() {
    let mut rx = LoraRawReceiver::new(LORARAW, LORARAW_RATE);
    let mut c = GenConfig::new(LORARAW_RATE, schedule(0x12));
    c.looping = false;
    c.snr_db = 0.0;
    c.cfo_hz = 5e3;
    c.sro_ppm = 20.0;
    let d = run(&mut rx, c, 4096);
    let want: Vec<String> = schedule(0x12).iter().map(|f| ascii(&f.payload)).collect();
    assert_eq!(texts(&d), want);
    assert!(d[3].fields.iter().any(|(k, v)| k == "crc" && v == "none"));
}

#[test]
fn fixed_settings_and_sync_words() {
    let mut rx = LoraRawReceiver::new(LORARAW, LORARAW_RATE);
    rx.set_param("sf", "9").unwrap();
    rx.set_param("bw", "125").unwrap();
    rx.set_param("sync", "").unwrap();
    let mut f = schedule(0x34);
    f.retain(|g| g.p.sf == 9 && g.p.bw_hz == 125e3);
    let mut c = GenConfig::new(LORARAW_RATE, f);
    c.looping = false;
    c.snr_db = -8.0;
    let d = run(&mut rx, c, 4096);
    assert_eq!(texts(&d), vec!["node=7 bat=3.71V".to_string()]);
    assert!(
        d[0].fields
            .iter()
            .any(|(k, v)| k == "sync_word" && v == "0x34")
    );
    // a sync word not searched gives nothing
    rx.set_param("sync", "12").unwrap();
    let mut f = schedule(0x34);
    f.retain(|g| g.p.sf == 9 && g.p.bw_hz == 125e3);
    let mut c = GenConfig::new(LORARAW_RATE, f);
    c.looping = false;
    assert!(run(&mut rx, c, 4096).is_empty());
}

#[test]
fn block_sizes_same() {
    let mk = || {
        let mut f = schedule(0x12);
        f.truncate(2);
        let mut c = GenConfig::new(LORARAW_RATE, f);
        c.looping = false;
        c.snr_db = 10.0;
        c
    };
    let s = |b| {
        let mut rx = LoraRawReceiver::new(LORARAW, LORARAW_RATE);
        rx.set_param("bw", "125").unwrap();
        rx.set_param("sf", "7").unwrap();
        texts(&run(&mut rx, mk(), b))
    };
    let a = s(4096);
    assert_eq!(a.len(), 1);
    assert_eq!(a, s(37));
    assert_eq!(a, s(1));
}

#[test]
fn garbage() {
    let mut rx = LoraRawReceiver::new(LORARAW, LORARAW_RATE);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut r = Rng::new(4);
    let x: Vec<Complex32> = (0..300_000).map(|_| r.noise(0.2)).collect();
    rx.process(&x, &mut out);
    rx.process(&vec![Complex32::new(f32::NAN, 1e30); 5000], &mut out);
    rx.process(&vec![Complex32::new(1e30, -1e30); 20000], &mut out);
    let _ = rx.status();
    assert!(rx.set_param("sf", "13").is_err());
    assert!(rx.set_param("bw", "7").is_err());
    assert!(rx.set_param("sync", "xyz").is_err());
    let mut low = LoraRawReceiver::new(LORARAW, 100e3);
    low.process(&x, &mut out);
    let _ = low.status();
}
