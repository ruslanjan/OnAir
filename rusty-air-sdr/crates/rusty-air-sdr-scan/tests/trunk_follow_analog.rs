// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The trunking follower on a real engine with an analog trunked system: an MPT 1327 control channel whose GTC sends
//! 5/1234 to channel 17, and an FM voice carrier on channel 17, 120 kHz away. The follower reads the GTC, opens the
//! voice channel as an NFM second mode, and the call goes active when that receiver hears the carrier.

use rusty_air_sdr_core::{Complex32, ModeId, SourceKind};
use rusty_air_sdr_dsp::fir::lowpass_taps;
use rusty_air_sdr_engine::{Command, Engine, EngineConfig};
use rusty_air_sdr_scan::trunkfollow::Follower;
use rusty_air_sdr_scan::trunkpool::{CallState, PoolConfig};
use std::time::{Duration, Instant};

const BASE: f64 = 24_000.0;
const UP: usize = 20;
const RATE: f64 = BASE * UP as f64;
const CENTER: f64 = 169.0e6;
const VOICE_HZ: f64 = 169.12e6;

/// 24 kHz baseband to the capture rate.
fn upmix(x: &[Complex32], out: &mut [Complex32]) {
    let h: Vec<f32> = lowpass_taps(7_000.0 / RATE as f32, 4_000.0 / RATE as f32)
        .iter()
        .map(|t| t * UP as f32)
        .collect();
    for (n, o) in out.iter_mut().enumerate() {
        let mut acc = Complex32::new(0.0, 0.0);
        let mut k = n % UP;
        while k < h.len() && k <= n {
            if let Some(&s) = x.get((n - k) / UP) {
                acc += s * h[k];
            }
            k += UP;
        }
        *o += acc;
    }
}

#[test]
fn an_mpt1327_gtc_is_followed_on_nfm() {
    let secs = 6.0;
    let n24 = (BASE * secs) as usize;
    let mut cc = vec![Complex32::new(0.0, 0.0); n24];
    let mut generator =
        rusty_air_sdr_modes::registry::generator(ModeId("mpt1327_trunking")).expect("test signal");
    generator.generate(&mut cc);
    let mut iq = vec![Complex32::new(0.0, 0.0); n24 * UP];
    upmix(&cc, &mut iq);
    // the voice: a carrier with a 1 kHz tone at 2.5 kHz deviation, as loud as the control channel
    let mut ph = 0.0f64;
    for (n, s) in iq.iter_mut().enumerate() {
        let t = n as f64 / RATE;
        let dev = 2_500.0 * (2.0 * std::f64::consts::PI * 1_000.0 * t).sin();
        ph += 2.0 * std::f64::consts::PI * (VOICE_HZ - CENTER + dev) / RATE;
        *s += Complex32::new(ph.cos() as f32, ph.sin() as f32) * 0.3;
    }
    let dir = std::env::temp_dir().join(format!("trunk_follow_mpt_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("mpt.cf32");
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
            mode: ModeId("mpt1327_trunking"),
            audio: false,
            ..EngineConfig::default()
        },
        true,
    );
    let mut f = Follower::new(PoolConfig::default());
    f.pool.set_control_channel(CENTER);
    f.pool.plan.set_channel(17, VOICE_HZ);
    let t0 = Instant::now();
    let (mut opened, mut active) = (false, false);
    while t0.elapsed() < Duration::from_secs(20) && !active {
        std::thread::sleep(Duration::from_millis(50));
        let snap = engine.snapshot();
        let decodes = engine.take_decodes(1000);
        for c in f.step(&snap, &decodes, t0.elapsed().as_secs_f64()) {
            if let Command::SetSecondMode(Some(s)) = &c {
                assert_eq!((s.mode.0, s.freq), ("nfm", VOICE_HZ));
                opened = true;
            }
            engine.send(c);
        }
        active = f
            .pool
            .calls()
            .iter()
            .any(|r| r.tg == 51_234 && r.src == 2003 && r.state == CallState::Active);
    }
    let _ = std::fs::remove_dir_all(&dir);
    assert!(
        opened,
        "no GTC was followed: {} ({} grants read)",
        f.pool.status_line(0.0),
        f.grants_seen
    );
    assert!(
        active,
        "the voice channel was never heard: {:?}",
        f.pool.calls()
    );
}
