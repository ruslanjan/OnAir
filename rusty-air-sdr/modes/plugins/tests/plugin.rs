// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The plugin host with the example plugin (src/bin/rusty-air-sdr-plugin-example.rs, built by Cargo for
//! these tests): tone bursts with noise and offsets give one decode each, tables, status and a
//! setting reach the plugin, FM audio input, and plugins that hang, exit, flood garbage or are
//! slow never block or break the host.

use std::time::{Duration, Instant};

use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput};
use rusty_air_sdr_mode_plugins::{BURST_TONES, PluginRx, RATE, ToneBurstGen};

const PLUGIN: &str = env!("CARGO_BIN_EXE_rusty-air-sdr-plugin-example");

struct Rng(u64);
impl Rng {
    fn uni(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn gauss(&mut self) -> f32 {
        let u = self.uni().max(1e-300);
        ((-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * self.uni()).cos()) as f32
    }
}

/// Tone bursts (amplitude 0.5) at an extra frequency offset, white noise at `snr_db` (burst power
/// over the noise power in the 48 kHz band).
fn signal(seconds: f64, offset_hz: f64, snr_db: f64) -> Vec<Complex32> {
    let mut g = ToneBurstGen::new();
    let mut x = vec![Complex32::default(); (seconds * RATE) as usize];
    g.generate(&mut x);
    let mut rng = Rng(0x9E37_79B9_7F4A_7C15);
    let sd = (0.25 / 10f64.powf(snr_db / 10.0) / 2.0).sqrt() as f32;
    for (i, v) in x.iter_mut().enumerate() {
        let ph = std::f64::consts::TAU * offset_hz * i as f64 / RATE;
        *v *= Complex32::new(ph.cos() as f32, ph.sin() as f32);
        *v += Complex32::new(rng.gauss() * sd, rng.gauss() * sd);
    }
    x
}

/// Feed `iq` in blocks of `block`, then keep polling until `want` decodes came (or 10 s).
fn run(rx: &mut PluginRx, iq: &[Complex32], block: usize, want: usize) -> (Vec<Decode>, RxOutput) {
    let mut all = RxOutput::default();
    let mut out = RxOutput::default();
    let mut feed = |rx: &mut PluginRx, b: &[Complex32], all: &mut RxOutput| {
        out.clear();
        rx.process(b, &mut out);
        all.decodes.append(&mut out.decodes);
        all.tables.append(&mut out.tables);
        all.text.append(&mut out.text);
    };
    // about 8 times faster than real time, as a file source would (the plugin may drop blocks
    // when fed faster than it reads)
    let mut fed = 0;
    for b in iq.chunks(block) {
        feed(rx, b, &mut all);
        fed += b.len();
        if fed >= 8 * 2400 {
            fed = 0;
            std::thread::sleep(Duration::from_millis(50));
        }
    }
    let t0 = Instant::now();
    while all.decodes.len() < want && t0.elapsed() < Duration::from_secs(10) {
        std::thread::sleep(Duration::from_millis(5));
        feed(rx, &[], &mut all);
    }
    // a little more for late messages
    std::thread::sleep(Duration::from_millis(50));
    feed(rx, &[], &mut all);
    let d = std::mem::take(&mut all.decodes);
    (d, all)
}

fn freq_of(d: &Decode) -> f64 {
    d.fields
        .iter()
        .find(|(k, _)| k == "freq_hz")
        .and_then(|(_, v)| v.parse().ok())
        .unwrap_or(f64::NAN)
}

#[test]
fn bursts_with_noise_and_offset() {
    // 2.1 s: bursts at 0, 0.2, ... 2.0 s; the one at 0 s falls in the plugin's warm-up
    for (snr, offset, thr) in [
        (30.0, 0.0, None),
        (12.0, 1234.0, None),
        (6.0, -2500.0, Some("4")),
    ] {
        let mut rx = PluginRx::with_command(PLUGIN);
        if let Some(t) = thr {
            wait_hello(&mut rx);
            rx.set_param("plugin.threshold_db", t).unwrap();
        }
        let iq = signal(2.15, offset, snr);
        let (dec, all) = run(&mut rx, &iq, 4096, 10);
        // the first burst starts at sample 0, inside the plugin's warm-up, and is not reported
        let tol = if snr < 10.0 {
            60.0
        } else if snr < 20.0 {
            30.0
        } else {
            5.0
        };
        assert!(
            dec.len() >= 10,
            "snr {snr}: {:?}",
            dec.iter().map(|d| &d.summary).collect::<Vec<_>>()
        );
        let dec = &dec[dec.len() - 10..];
        // dec[0] is the burst at 0.2 s (tone index 1)
        for (k, d) in dec.iter().enumerate() {
            let want = BURST_TONES[(k + 1) % 3] + offset;
            assert!(
                (freq_of(d) - want).abs() < tol,
                "snr {snr}: {} want {want}",
                d.summary
            );
        }
        let t = all
            .tables
            .iter()
            .rev()
            .find(|t| t.key == "bursts")
            .expect("table");
        assert!(t.rows.len() >= 10);
        assert_eq!(t.columns.len(), 4);
        let st = rx.status();
        assert!(st.text.starts_with("Burst finder 1.0"), "{}", st.text);
        assert!(st.decodes >= 10);
    }
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let iq = signal(1.25, 500.0, 20.0);
    let mut want: Option<Vec<String>> = None;
    for block in [1usize, 37, 4096] {
        let mut rx = PluginRx::with_command(PLUGIN);
        let (dec, _) = run(&mut rx, &iq, block, 5);
        let s: Vec<String> = dec.into_iter().map(|d| d.summary).collect();
        assert!(s.len() >= 5, "block {block}: {s:?}");
        match &want {
            None => want = Some(s),
            Some(w) => assert_eq!(&s, w, "block {block}"),
        }
    }
}

fn wait_hello(rx: &mut PluginRx) {
    let mut out = RxOutput::default();
    let t0 = Instant::now();
    while !rx.params().iter().any(|p| p.key == "plugin.threshold_db") {
        assert!(t0.elapsed() < Duration::from_secs(10), "no hello");
        std::thread::sleep(Duration::from_millis(5));
        rx.process(&[], &mut out);
    }
}

#[test]
fn settings_reach_the_plugin() {
    let mut rx = PluginRx::with_command(PLUGIN);
    wait_hello(&mut rx);
    assert!(rx.set_param("plugin.threshold_db", "99").is_err());
    rx.set_param("plugin.threshold_db", "20").unwrap();
    let (_, all) = run(&mut rx, &signal(0.1, 0.0, 30.0), 4096, 0);
    assert!(
        all.text
            .iter()
            .any(|t| t.channel == "log" && t.text.contains("threshold 20")),
        "{:?}",
        all.text
    );
    // a threshold of 40 dB: bursts at 30 dB SNR are no longer found
    rx.set_param("plugin.threshold_db", "40").unwrap();
    let (dec, _) = run(&mut rx, &signal(1.0, 0.0, 30.0), 4096, 0);
    assert!(
        dec.is_empty(),
        "{:?}",
        dec.iter().map(|d| &d.summary).collect::<Vec<_>>()
    );
    assert!(rx.set_param("no-such", "1").is_err());
    assert!(rx.set_param("input", "spdif").is_err());
}

#[test]
fn fm_audio_input() {
    // a carrier that never stops, FM with 1 kHz and 2.5 kHz tone bursts (3 kHz deviation)
    let n = (1.2 * RATE) as usize;
    let mut ph = 0.0f64;
    let mut tph = 0.0f64;
    let iq: Vec<Complex32> = (0..n)
        .map(|i| {
            let t = i as f64 / RATE;
            let k = (t / 0.3) as usize;
            let on = t % 0.3 > 0.1 && t % 0.3 < 0.2;
            let tone = if k.is_multiple_of(2) { 1000.0 } else { 2500.0 };
            tph += std::f64::consts::TAU * tone / RATE;
            let m = if on { tph.sin() } else { 0.0 };
            ph += std::f64::consts::TAU * 3000.0 * m / RATE;
            Complex32::new(ph.cos() as f32, ph.sin() as f32)
        })
        .collect();
    let mut rx = PluginRx::new();
    rx.set_param("input", "fm audio").unwrap();
    rx.set_param("command", PLUGIN).unwrap();
    let (dec, _) = run(&mut rx, &iq, 4096, 4);
    assert_eq!(
        dec.len(),
        4,
        "{:?}",
        dec.iter().map(|d| &d.summary).collect::<Vec<_>>()
    );
    for (k, d) in dec.iter().enumerate() {
        let want = if k % 2 == 0 { 1000.0 } else { 2500.0 };
        assert!(d.summary.starts_with("tone "), "{}", d.summary);
        assert!(
            (freq_of(d) - want).abs() < 30.0,
            "{} want {want}",
            d.summary
        );
    }
}

/// The host must return quickly whatever the plugin does.
fn never_blocks(arg: &str) -> PluginRx {
    let mut rx = PluginRx::with_command(&format!("{PLUGIN} {arg}"));
    let iq = signal(0.5, 0.0, 20.0);
    let t0 = Instant::now();
    let mut out = RxOutput::default();
    for _ in 0..40 {
        rx.process(&iq, &mut out);
    }
    // 20 s of signal in well under that
    assert!(
        t0.elapsed() < Duration::from_secs(5),
        "{arg}: {:?}",
        t0.elapsed()
    );
    std::thread::sleep(Duration::from_millis(300));
    for _ in 0..20 {
        rx.process(&[], &mut out);
        std::thread::sleep(Duration::from_millis(10));
    }
    rx
}

#[test]
fn misbehaving_plugins() {
    // never reads: blocks are dropped and counted
    let rx = never_blocks("--hang");
    let t = rx.status().text;
    assert!(
        t.contains("dropped") || t.contains("no hello") || t.contains("starting"),
        "{t}"
    );
    // reads slowly: blocks dropped
    let rx = never_blocks("--slow");
    assert!(rx.status().text.contains("dropped"), "{}", rx.status().text);
    // exits: reported, the host goes on without it
    let mut rx = never_blocks("--exit");
    assert!(
        rx.status().text.contains("closed its output"),
        "{}",
        rx.status().text
    );
    assert!(
        rx.plugin_log()
            .iter()
            .any(|l| l.contains("leaving on purpose"))
            || rx.plugin_log().is_empty()
    );
    rx.process(&signal(0.1, 0.0, 20.0), &mut RxOutput::default());
    // garbage, bad values and an endless line: ignored, cut, then the plugin is dropped
    let mut out = RxOutput::default();
    let mut rx = PluginRx::with_command(&format!("{PLUGIN} --garbage"));
    let t0 = Instant::now();
    let mut decodes = Vec::new();
    while !rx.status().text.contains("longer than") && t0.elapsed() < Duration::from_secs(10) {
        out.clear();
        rx.process(&[], &mut out);
        decodes.append(&mut out.decodes);
        assert!(out.images.is_empty());
        for t in &out.tables {
            assert!(t.rows.iter().all(|r| r.len() == t.columns.len()));
        }
        std::thread::sleep(Duration::from_millis(5));
    }
    let st = rx.status().text;
    assert!(st.contains("longer than"), "{st}");
    assert!(st.contains("bad lines"), "{st}");
    assert_eq!(decodes.len(), 1);
    assert!(decodes[0].summary.len() <= 512 && decodes[0].position.is_none());
    // no such program
    let mut rx = PluginRx::new();
    assert!(rx.set_param("command", "/no/such/plugin --x").is_err());
    assert!(
        rx.status().text.contains("cannot start"),
        "{}",
        rx.status().text
    );
    // bad input without a plugin, and with one
    let junk = vec![Complex32::new(f32::NAN, f32::INFINITY); 5000];
    rx.process(&junk, &mut out);
    let mut rx = PluginRx::with_command(PLUGIN);
    rx.process(&junk, &mut out);
    rx.process(&[], &mut out);
    rx.reset();
}
