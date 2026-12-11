// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The trunking follower on a real engine: a capture with a P25 control channel that grants a talkgroup, and the voice
//! channel of that grant 175 kHz away. The follower reads the grant from the control channel's decodes and opens the voice
//! channel as the second mode, whose receiver then decodes the call.

use rusty_air_sdr_core::{Complex32, Generator, ModeId, SourceKind};
use rusty_air_sdr_dsp::fir::lowpass_taps;
use rusty_air_sdr_engine::{Engine, EngineConfig};
use rusty_air_sdr_mode_dmr::p25::signal::{CALL1, GenOptions, P25Gen};
use rusty_air_sdr_scan::trunkfollow::Follower;
use rusty_air_sdr_scan::trunkpool::PoolConfig;
use std::time::{Duration, Instant};

const UP: usize = 10;
const RATE: f64 = 48_000.0 * UP as f64;
/// The capture centre: the generator's control channel (identifier 1, channel 100); its grant is for 852.43125 MHz (channel 114).
const CENTER: f64 = 852.256_25e6;
const VOICE_HZ: f64 = 852.431_25e6;

/// 48 kHz baseband to the capture rate, moved by `shift` Hz.
fn upmix(x: &[Complex32], shift: f64, out: &mut [Complex32]) {
    let h: Vec<f32> = lowpass_taps(9_000.0 / RATE as f32, 6_000.0 / RATE as f32)
        .iter()
        .map(|t| t * UP as f32)
        .collect();
    for (n, o) in out.iter_mut().enumerate() {
        // zero-stuffed input: only every UP-th tap meets a sample
        let mut acc = Complex32::new(0.0, 0.0);
        let mut k = n % UP;
        while k < h.len() && k <= n {
            if let Some(&s) = x.get((n - k) / UP) {
                acc += s * h[k];
            }
            k += UP;
        }
        let ph = 2.0 * std::f64::consts::PI * shift * n as f64 / RATE;
        *o += acc * Complex32::new(ph.cos() as f32, ph.sin() as f32);
    }
}

#[test]
fn a_p25_grant_inside_the_capture_is_followed() {
    let secs = 6.0;
    let n48 = (48_000.0 * secs) as usize;
    let mut cc = vec![Complex32::new(0.0, 0.0); n48];
    P25Gen::control_channel(GenOptions {
        amp: 0.3,
        ..GenOptions::default()
    })
    .generate(&mut cc);
    let mut voice = vec![Complex32::new(0.0, 0.0); n48];
    P25Gen::new(GenOptions {
        amp: 0.3,
        ..GenOptions::default()
    })
    .generate(&mut voice);
    let mut iq = vec![Complex32::new(0.0, 0.0); n48 * UP];
    upmix(&cc, 0.0, &mut iq);
    upmix(&voice, VOICE_HZ - CENTER, &mut iq);
    let dir = std::env::temp_dir().join(format!("trunk_follow_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("p25.cf32");
    let bytes: Vec<u8> = iq
        .iter()
        .flat_map(|c| [c.re.to_le_bytes(), c.im.to_le_bytes()].concat())
        .collect();
    std::fs::write(&path, bytes).unwrap();

    let engine = Engine::spawn(
        EngineConfig {
            source: SourceKind::File {
                path: path.to_string_lossy().into(),
                rate: Some(RATE),
                center: Some(CENTER),
                looped: true,
            },
            mode: ModeId("p25"),
            audio: false,
            ..EngineConfig::default()
        },
        true,
    );
    let mut f = Follower::new(PoolConfig::default());
    f.pool.set_control_channel(CENTER);
    let t0 = Instant::now();
    let (mut opened, mut voice_calls) = (false, Vec::new());
    while t0.elapsed() < Duration::from_secs(20) && voice_calls.is_empty() {
        std::thread::sleep(Duration::from_millis(50));
        let snap = engine.snapshot();
        let decodes = engine.take_decodes(1000);
        for d in &decodes {
            // the control channel sends TSBKs only: a call decode comes from the voice channel
            if d.summary.starts_with("end of group call") {
                voice_calls.push(d.summary.clone());
            }
        }
        for c in f.step(&snap, &decodes, t0.elapsed().as_secs_f64()) {
            if let rusty_air_sdr_engine::Command::SetSecondMode(Some(s)) = &c {
                assert_eq!((s.mode.0, s.freq), ("p25", VOICE_HZ));
                opened = true;
            }
            engine.send(c);
        }
    }
    let _ = std::fs::remove_dir_all(&dir);
    eprintln!("calls decoded on the voice channel: {voice_calls:?}");
    assert!(
        opened,
        "no grant was followed: {} ({} grants read)",
        f.pool.status_line(0.0),
        f.grants_seen
    );
    assert!(
        f.pool
            .calls()
            .iter()
            .any(|r| r.tg == i64::from(CALL1.1) && r.followed)
    );
    assert!(
        voice_calls
            .iter()
            .any(|s| s.contains(&format!("TG {}", CALL1.1))),
        "the voice channel was not decoded: {voice_calls:?}"
    );
}
