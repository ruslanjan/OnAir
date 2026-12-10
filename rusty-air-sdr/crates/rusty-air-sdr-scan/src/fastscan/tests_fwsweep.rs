// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::fastscan::{FastScanStart, radio_profile};
use rusty_air_sdr_core::ModeId;
use std::sync::Arc;
use std::sync::atomic::AtomicU64;

/// A fake firmware: steps over the range, one block per step, a tone at
/// `tone_hz`, a small noise.
struct FakeFirmware {
    p: FwSweepPlan,
    k: u64,
    tone_hz: f64,
    noise: u32,
    t: Arc<AtomicU64>,
    /// Every this many blocks one is lost (0: none).
    lose_every: u64,
    blocks: u64,
}

impl SweepBlocks for FakeFirmware {
    fn next_block(&mut self, _wait: Duration) -> Result<Option<(f64, Vec<Complex32>)>, String> {
        let steps = ((self.p.hi_mhz - self.p.lo_mhz) as f64 * 1e6 / FW_STEP_HZ).round() as u64;
        let start = self.p.lo_mhz as f64 * 1e6 + (self.k % steps) as f64 * FW_STEP_HZ;
        self.k += 1;
        self.blocks += 1;
        // 0.65 ms for each step, as the firmware
        self.t.fetch_add(650, Ordering::Relaxed);
        if self.blocks > 20_000 {
            return Err("too many blocks".into());
        }
        if self.lose_every > 0 && self.k.is_multiple_of(self.lose_every) {
            return Ok(None);
        }
        let c = start + FW_OFFSET_HZ;
        let off = self.tone_hz - c;
        let x = (0..FW_BLOCK_SAMPLES)
            .map(|i| {
                self.noise = self
                    .noise
                    .wrapping_mul(1_664_525)
                    .wrapping_add(1_013_904_223);
                let n = ((self.noise >> 16) as f32 / 65536.0 - 0.5) * 0.004;
                let tone = if off.abs() < 7e6 {
                    let ph = std::f64::consts::TAU * off * i as f64 / FW_RATE_HZ;
                    Complex32::new(0.1 * ph.cos() as f32, 0.1 * ph.sin() as f32)
                } else {
                    Complex32::default()
                };
                tone + Complex32::new(n, -n)
            })
            .collect();
        Ok(Some((c, x)))
    }
}

fn before() -> Tuning {
    Tuning {
        mode: ModeId("nfm"),
        center: 433.92e6,
        offset: 0.0,
        source_rate: 10e6,
        channel_rate: 48e3,
        dc_shift: 0.0,
    }
}

#[test]
fn the_plan_has_whole_steps_and_excludes_the_gaps() {
    let mut s = FastScanStart::bands("118-137, 400-470", radio_profile("hackrf"));
    assert!(firmware_sweep_applies(&s));
    let (p, f) = plan_firmware_sweep(&s).unwrap();
    assert_eq!(
        p,
        FwSweepPlan {
            lo_mhz: 118,
            hi_mhz: 478
        }
    );
    assert_eq!(f.profile.bands, "118-477.999999");
    assert_eq!(f.profile.exclusions, "137-400, 470-478");
    assert_eq!(f.settle_s, Some(0.0));
    assert!(!f.park.record && !f.auto_params);
    s.park.record = true;
    assert!(!firmware_sweep_applies(&s));
    assert!(!firmware_sweep_applies(&FastScanStart::bands(
        "118-130",
        radio_profile("hackrf")
    )));
    assert!(!firmware_sweep_applies(&FastScanStart::bands(
        "100-600",
        radio_profile("rtlsdr")
    )));
}

fn run(lose_every: u64) {
    let t = Arc::new(AtomicU64::new(1_700_000_000_000_000));
    let t2 = t.clone();
    let (mut tap, h) =
        FastScanTap::with_clock(Arc::new(move || t2.load(Ordering::Relaxed) as f64 / 1e6));
    let mut s = FastScanStart::bands("400-500", radio_profile("hackrf"));
    s.profile.min_dur_s = 0.0;
    s.max_passes = 3;
    let (p, f) = plan_firmware_sweep(&s).unwrap();
    let plan_hops = (p.hi_mhz - p.lo_mhz) as usize * 1_000_000 / FW_STEP_HZ as usize;
    assert!(h.start(f));
    let mut fw = FakeFirmware {
        p,
        k: 3,
        tone_hz: 446.1e6,
        noise: 1,
        t,
        lose_every,
        blocks: 0,
    };
    run_firmware_sweep(&mut tap, &mut fw, before(), &AtomicBool::new(false)).unwrap();
    let snap = h.snapshot();
    assert!(!snap.running);
    assert_eq!(snap.pass, 3);
    assert_eq!(snap.restored_center, Some(433.92e6));
    assert_eq!(snap.plan.as_ref().map(|p| p.hops), Some(plan_hops));
    let found = snap
        .channels
        .iter()
        .any(|c| (c.hit.freq_hz - 446.1e6).abs() < 50e3);
    assert!(
        found,
        "{:?}",
        snap.channels
            .iter()
            .map(|c| c.hit.freq_hz)
            .collect::<Vec<_>>()
    );
    // without lost blocks the scan takes the blocks in the order of the firmware
    if lose_every == 0 {
        assert!(fw.blocks <= 4 * plan_hops as u64, "{} blocks", fw.blocks);
    }
}

#[test]
fn the_runner_finds_a_tone_and_stops_after_its_passes() {
    run(0);
}

#[test]
fn a_lost_block_is_taken_in_the_next_round() {
    run(5);
}

#[test]
fn stop_and_radio_errors_end_the_run() {
    let (mut tap, h) = FastScanTap::new();
    let s = FastScanStart::bands("400-500", radio_profile("hackrf"));
    let (p, f) = plan_firmware_sweep(&s).unwrap();
    assert!(h.start(f.clone()));
    let t = Arc::new(AtomicU64::new(0));
    let mut fw = FakeFirmware {
        p,
        k: 0,
        tone_hz: 0.0,
        noise: 1,
        t: t.clone(),
        lose_every: 0,
        blocks: 19_990,
    };
    assert!(run_firmware_sweep(&mut tap, &mut fw, before(), &AtomicBool::new(false)).is_err());
    let snap = h.snapshot();
    assert!(
        !snap.running && snap.note.contains("firmware sweep stopped"),
        "{}",
        snap.note
    );
    assert!(h.start(f));
    run_firmware_sweep(&mut tap, &mut fw, before(), &AtomicBool::new(true)).unwrap();
    assert!(!h.snapshot().running);
}
