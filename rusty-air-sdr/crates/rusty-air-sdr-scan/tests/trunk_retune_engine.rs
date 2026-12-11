// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One radio follows a call outside its capture on a real engine: the follower reads a P25 grant from the control
//! channel, moves the capture to the voice channel, the second mode decodes the call, and at the end of the call the
//! capture goes back to the control channel, where grants are read again.
//!
//! The radio is played by two recordings: the capture at the control channel, and the capture at the voice channel.
//! A `SetCenter` from the follower opens the recording of that centre, as a radio's tuner would move.

use rusty_air_sdr_core::{Complex32, Generator, ModeId, SourceKind};
use rusty_air_sdr_dsp::fir::lowpass_taps;
use rusty_air_sdr_engine::{Command, Engine, EngineConfig};
use rusty_air_sdr_mode_dmr::p25::signal::{CALL1, GenOptions, P25Gen};
use rusty_air_sdr_scan::trunkfollow::Follower;
use rusty_air_sdr_scan::trunkpool::PoolConfig;
use std::path::Path;
use std::time::{Duration, Instant};

const UP: usize = 10;
const RATE: f64 = 48_000.0 * UP as f64;
/// The generator's control channel (identifier 1, channel 100); its grant is for 852.43125 MHz (channel 114).
const CC: f64 = 852.256_25e6;
const VOICE_HZ: f64 = 852.431_25e6;

/// 48 kHz baseband to the capture rate.
fn upmix(x: &[Complex32]) -> Vec<Complex32> {
    let h: Vec<f32> = lowpass_taps(9_000.0 / RATE as f32, 6_000.0 / RATE as f32)
        .iter()
        .map(|t| t * UP as f32)
        .collect();
    (0..x.len() * UP)
        .map(|n| {
            let mut acc = Complex32::new(0.0, 0.0);
            let mut k = n % UP;
            while k < h.len() && k <= n {
                if let Some(&s) = x.get((n - k) / UP) {
                    acc += s * h[k];
                }
                k += UP;
            }
            acc
        })
        .collect()
}

fn write(path: &Path, iq: &[Complex32]) {
    let bytes: Vec<u8> = iq
        .iter()
        .flat_map(|c| [c.re.to_le_bytes(), c.im.to_le_bytes()].concat())
        .collect();
    std::fs::write(path, bytes).unwrap();
}

fn file(path: &Path, center: f64) -> SourceKind {
    SourceKind::File {
        path: path.to_string_lossy().into(),
        rate: Some(RATE),
        center: Some(center),
        looped: true,
    }
}

#[test]
fn one_radio_retunes_to_a_p25_call_outside_its_capture_and_comes_back() {
    let opt = GenOptions {
        amp: 0.3,
        ..GenOptions::default()
    };
    // At the control channel: the control channel only (the voice channel is outside this capture).
    let mut cc = vec![Complex32::new(0.0, 0.0); 48_000 * 6];
    P25Gen::control_channel(opt.clone()).generate(&mut cc);
    // At the voice channel: 5 s of the call, then 5 s of nothing (the call ended).
    let mut voice = vec![Complex32::new(0.0, 0.0); 48_000 * 10];
    P25Gen::new(opt).generate(&mut voice[..48_000 * 5]);
    let dir = std::env::temp_dir().join(format!("trunk_retune_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let (at_cc, at_voice) = (dir.join("cc.cf32"), dir.join("voice.cf32"));
    write(&at_cc, &upmix(&cc));
    write(&at_voice, &upmix(&voice));

    let engine = Engine::spawn(
        EngineConfig {
            source: file(&at_cc, CC),
            mode: ModeId("p25"),
            audio: false,
            ..EngineConfig::default()
        },
        true,
    );
    // The capture is "narrow": with this edge guard only +-40 kHz of it count, so the voice channel 175 kHz away is
    // outside it.
    let mut f = Follower::new(PoolConfig {
        leave_control: true,
        edge_guard_hz: 200_000.0,
        ..PoolConfig::default()
    });
    f.set_can_retune(true);
    let t0 = Instant::now();
    let (mut went, mut came_back, mut voice_calls) = (None, false, Vec::new());
    let mut grants_after_return = 0;
    while t0.elapsed() < Duration::from_secs(40) && !(came_back && grants_after_return > 0) {
        std::thread::sleep(Duration::from_millis(50));
        let snap = engine.snapshot();
        let decodes = engine.take_decodes(1000);
        for d in &decodes {
            if d.summary.starts_with("end of group call") {
                voice_calls.push(d.summary.clone());
            }
        }
        f.set_control_channel(snap.center);
        let before = f.grants_seen;
        let cmds = f.step(&snap, &decodes, t0.elapsed().as_secs_f64());
        if came_back {
            grants_after_return += f.grants_seen - before;
        }
        for c in cmds {
            match c {
                Command::SetCenter(hz) => {
                    if (hz - CC).abs() < 1.0 {
                        assert!(went.is_some(), "back home before leaving");
                        came_back = true;
                        engine.send(Command::SetSource(file(&at_cc, CC)));
                    } else {
                        // the voice channel goes where the control channel was: the centre
                        assert_eq!(hz, VOICE_HZ);
                        went = Some(t0.elapsed().as_secs_f64());
                        engine.send(Command::SetSource(file(&at_voice, VOICE_HZ)));
                    }
                }
                c => {
                    engine.send(c);
                }
            }
        }
    }
    let _ = std::fs::remove_dir_all(&dir);
    for m in &f.pool.messages {
        eprintln!("pool: {m}");
    }
    eprintln!("calls decoded on the voice channel: {voice_calls:?}");
    let r = f
        .pool
        .calls()
        .iter()
        .find(|r| r.tg == i64::from(CALL1.1) && r.followed)
        .unwrap_or_else(|| panic!("not followed: {:?}", f.pool.calls()));
    eprintln!(
        "call: setup {:.2} s, {:.1} s long, ended: {}",
        r.setup_s,
        r.duration_s(),
        r.end_reason
    );
    assert!(went.is_some(), "never left the control channel");
    assert!(
        voice_calls
            .iter()
            .any(|s| s.contains(&format!("TG {}", CALL1.1))),
        "the voice channel was not decoded: {voice_calls:?}"
    );
    assert!(came_back, "never came back: {}", f.pool.status_line(0.0));
    assert_eq!(r.end_reason, "hang time over");
    assert!(grants_after_return > 0, "no grant read after coming back");
}
