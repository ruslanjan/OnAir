// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use std::sync::atomic::{AtomicU64, Ordering};

/// A fake engine: it keeps the tuning, applies the tap's commands and
/// makes spectrum frames with signals at given frequencies.
struct Fake {
    tap: ScannerTap,
    h: ScanHandle,
    time: Arc<AtomicU64>,
    tuning: Tuning,
    /// Frequencies with a carrier now.
    signals: Vec<Hz>,
    log: Vec<Command>,
}

const RATE: f64 = 2.4e6;
const BINS: usize = 1024;

impl Fake {
    fn new() -> Fake {
        let time = Arc::new(AtomicU64::new(0f64.to_bits()));
        let t2 = time.clone();
        let clock: Clock = Arc::new(move || f64::from_bits(t2.load(Ordering::Relaxed)));
        let (tap, h) = ScannerTap::with_clock(clock);
        let tuning = Tuning {
            mode: ModeId("fm"),
            center: 100e6,
            offset: 0.0,
            source_rate: RATE,
            channel_rate: 48e3,
            dc_shift: 0.0,
        };
        let mut f = Fake {
            tap,
            h,
            time,
            tuning,
            signals: Vec::new(),
            log: Vec::new(),
        };
        let t = f.tuning;
        f.event(&TapEvent::Tuned(&t));
        f
    }

    fn now(&self) -> f64 {
        f64::from_bits(self.time.load(Ordering::Relaxed))
    }

    fn event(&mut self, ev: &TapEvent<'_>) {
        let mut out = Vec::new();
        self.tap.step(ev, &mut out);
        let before = self.tuning;
        for c in &out {
            match c {
                Command::SetCenter(f) => self.tuning.center = *f,
                Command::SetOffset(o) => self.tuning.offset = *o,
                Command::SetMode(m) => self.tuning.mode = *m,
                _ => {}
            }
        }
        self.log.extend(out);
        if self.tuning != before {
            let t = self.tuning;
            self.event(&TapEvent::Tuned(&t));
        }
    }

    /// Run for `secs` with a frame every 40 ms.
    fn run(&mut self, secs: f64) {
        let end = self.now() + secs;
        while self.now() < end {
            let t = self.now() + 0.04;
            self.time.store(t.to_bits(), Ordering::Relaxed);
            let mut db = vec![-90.0f32; BINS];
            let bin = RATE / BINS as f64;
            for (i, v) in db.iter_mut().enumerate() {
                // a little ripple so the median is a real floor
                *v += ((i * 7919) % 13) as f32 * 0.1;
            }
            for &s in &self.signals {
                let p = (s - (self.tuning.center - RATE / 2.0)) / bin;
                if p >= 0.0 && (p as usize) < BINS {
                    db[p as usize..(p as usize + 4).min(BINS)].fill(-60.0);
                }
            }
            let tn = self.tuning;
            self.event(&TapEvent::Spectrum {
                db: &db,
                tuning: &tn,
            });
        }
    }

    fn freq(&self) -> Hz {
        self.tuning.center + self.tuning.offset
    }
}

fn chans(fs: &[f64]) -> Vec<Channel> {
    fs.iter()
        .map(|&f| Channel {
            freq_hz: f,
            mode: String::new(),
            name: String::new(),
            priority: false,
            squelch_db: None,
        })
        .collect()
}

fn start(f: &mut Fake, ch: Vec<Channel>, s: ScanSettings) {
    f.h.send(ScanCmd::Start {
        channels: ch,
        settings: s,
    });
    f.run(0.0001);
}

#[test]
fn steps_through_empty_channels_with_the_dwell() {
    let mut f = Fake::new();
    let s = ScanSettings {
        dwell_s: 0.2,
        ..ScanSettings::default()
    };
    start(&mut f, chans(&[100.1e6, 100.2e6, 100.3e6]), s);
    assert_eq!(f.freq(), 100.1e6);
    // inside the band: only the offset moves
    assert!(f.log.iter().all(|c| !matches!(c, Command::SetCenter(_))));
    let mut seen = vec![f.freq()];
    for _ in 0..60 {
        f.run(0.04);
        if *seen.last().unwrap() != f.freq() {
            seen.push(f.freq());
        }
    }
    assert_eq!(&seen[..4], &[100.1e6, 100.2e6, 100.3e6, 100.1e6]);
    // each channel: settle (0.05) + 1 frame + dwell (0.2) ≈ 0.3 s
    assert!(f.h.status().passes >= 1);
}

#[test]
fn far_channel_retunes_the_centre_off_dc() {
    let mut f = Fake::new();
    start(&mut f, chans(&[433.92e6]), ScanSettings::default());
    assert_eq!(f.tuning.center, 433.92e6 - RATE * 0.25);
    assert_eq!(f.tuning.offset, RATE * 0.25);
}

#[test]
fn holds_an_open_channel_for_the_hang_then_logs_and_auto_locks() {
    let mut f = Fake::new();
    let s = ScanSettings {
        dwell_s: 0.2,
        hang_s: 1.0,
        ..ScanSettings::default()
    };
    f.signals = vec![100.2e6];
    start(&mut f, chans(&[100.1e6, 100.2e6, 100.3e6]), s);
    f.run(0.6);
    assert_eq!(f.freq(), 100.2e6);
    assert_eq!(f.h.status().phase, Phase::Open);
    f.run(3.0);
    assert_eq!(f.freq(), 100.2e6, "held while the signal stays");
    f.signals.clear();
    f.run(0.5);
    assert_eq!(f.freq(), 100.2e6, "the hang");
    f.run(0.7);
    assert_ne!(f.freq(), 100.2e6, "left after the hang");
    let ev = f.h.take_events(100);
    let hit = ev
        .iter()
        .find_map(|e| match e {
            ScanEvent::Hit(h) => Some(h.clone()),
            _ => None,
        })
        .unwrap();
    assert_eq!(hit.freq_hz, 100.2e6);
    assert!(
        (3400..=4500).contains(&hit.duration_ms),
        "{}",
        hit.duration_ms
    );
    assert!(hit.level_db > 20.0);
    assert_eq!(hit.mode, "fm");
    // three empty opens lock it
    for _ in 0..2 {
        f.signals = vec![100.2e6];
        while f.freq() != 100.2e6 {
            f.run(0.04);
        }
        f.run(0.3);
        f.signals.clear();
        f.run(1.5);
    }
    let ev = f.h.take_events(100);
    assert!(ev.contains(&ScanEvent::AutoLocked(100_200_000)));
    let st = f.h.status();
    assert_eq!(st.locks.len(), 1);
    assert_eq!(st.locks[0].kind, LockKind::Auto);
    // locked: skipped
    f.signals = vec![100.2e6];
    for _ in 0..40 {
        f.run(0.04);
        assert_ne!(f.freq(), 100.2e6);
    }
}

#[test]
fn a_decode_proves_the_hit() {
    let mut f = Fake::new();
    f.signals = vec![100.1e6];
    start(&mut f, chans(&[100.1e6, 100.3e6]), ScanSettings::default());
    f.run(0.4);
    let d = Decode::new(ModeId("fm"), "RDS PS=TEST");
    f.event(&TapEvent::Decode(&d));
    f.signals.clear();
    f.run(3.0);
    let hit =
        f.h.take_events(100)
            .into_iter()
            .find_map(|e| match e {
                ScanEvent::Hit(h) => Some(h),
                _ => None,
            })
            .unwrap();
    assert_eq!(hit.proof, "RDS PS=TEST");
    let b = f.h.lockouts();
    assert_eq!(b.record(100_100_000).unwrap().proven_hits, 1);
}

#[test]
fn hold_skip_lock_and_stop_restore() {
    let mut f = Fake::new();
    let s = ScanSettings {
        dwell_s: 0.1,
        ..ScanSettings::default()
    };
    start(&mut f, chans(&[100.1e6, 100.2e6, 300e6]), s);
    f.h.send(ScanCmd::Hold);
    f.run(2.0);
    assert_eq!(f.freq(), 100.1e6);
    assert!(f.h.status().held);
    f.h.send(ScanCmd::Skip);
    f.run(0.01);
    assert_eq!(f.freq(), 100.2e6);
    f.h.send(ScanCmd::Lock {
        freq_hz: 100_200_000,
        kind: LockKind::Perm,
        seconds: 0.0,
    });
    f.run(0.01);
    assert_eq!(f.freq(), 300e6);
    f.h.send(ScanCmd::Resume);
    f.run(2.0);
    f.h.send(ScanCmd::Stop);
    f.run(0.01);
    assert_eq!(f.tuning.center, 100e6);
    assert_eq!(f.tuning.offset, 0.0);
    assert_eq!(f.h.status().phase, Phase::Idle);
}

#[test]
fn priority_channel_is_visited_and_modes_are_set() {
    let mut f = Fake::new();
    let mut ch = chans(&[100.1e6, 100.2e6, 100.3e6, 100.4e6]);
    ch[3].priority = true;
    ch[1].mode = "am".into();
    let s = ScanSettings {
        dwell_s: 0.1,
        priority_every_s: 0.3,
        ..ScanSettings::default()
    };
    start(&mut f, ch, s);
    let mut seq = vec![f.freq()];
    for _ in 0..30 {
        f.run(0.04);
        if *seq.last().unwrap() != f.freq() {
            seq.push(f.freq());
        }
    }
    // the priority channel comes between the others
    let p = seq.iter().filter(|&&x| x == 100.4e6).count();
    assert!(p >= 2, "{seq:?}");
    assert!(
        f.log
            .iter()
            .any(|c| matches!(c, Command::SetMode(m) if *m == ModeId::intern("am")))
    );
}

#[test]
fn all_locked_waits() {
    let mut f = Fake::new();
    f.h.send(ScanCmd::Lock {
        freq_hz: 100_100_000,
        kind: LockKind::Timed,
        seconds: 1.0,
    });
    start(&mut f, chans(&[100.1e6]), ScanSettings::default());
    assert_eq!(f.h.status().phase, Phase::AllLocked);
    f.run(1.5);
    assert_ne!(f.h.status().phase, Phase::AllLocked);
}

#[test]
fn levels() {
    let t = Tuning {
        mode: ModeId("fm"),
        center: 100e6,
        offset: 0.0,
        source_rate: 1.024e6,
        channel_rate: 0.0,
        dc_shift: 0.0,
    };
    let mut db = vec![-80.0f32; 1024];
    db[612] = -50.0; // 100.1 MHz
    let l = channel_level(&db, &t, 100.1e6, 500.0).unwrap();
    assert!((l.snr_db - 30.0).abs() < 1e-6);
    assert!(channel_level(&db, &t, 200e6, 500.0).is_none());
    assert!(channel_level(&[], &t, 100e6, 500.0).is_none());
    let nan = vec![f32::NAN; 64];
    assert!(channel_level(&nan, &t, 100e6, 1e4).is_none());
}

#[test]
fn no_spectrum_still_moves_on() {
    let mut f = Fake::new();
    start(&mut f, chans(&[100.1e6, 100.2e6]), ScanSettings::default());
    for _ in 0..100 {
        let t = f.now() + 0.05;
        f.time.store(t.to_bits(), Ordering::Relaxed);
        f.event(&TapEvent::Status(&RxStatus::default()));
    }
    assert!(f.h.status().passes >= 1);
}

#[test]
fn the_proof_filter_leaves_a_hit_with_no_proof() {
    let s = ScanSettings { dwell_s: 0.2, hang_s: 1.0, proof_wait_s: 1.0, auto_lockout: false, ..ScanSettings::default() };
    // no proof: left after the proof time although the signal stays
    let mut f = Fake::new();
    f.signals = vec![100.2e6];
    start(&mut f, chans(&[100.1e6, 100.2e6]), s.clone());
    f.run(0.6);
    assert_eq!(f.freq(), 100.2e6);
    // (the hunt comes back to the signal on its next pass: look at each step)
    let mut left = false;
    for _ in 0..30 {
        f.run(0.04);
        left |= f.freq() != 100.2e6;
    }
    assert!(left, "no proof: the hunt goes on");
    // a decode proves it: held while the signal stays
    let mut f = Fake::new();
    f.signals = vec![100.2e6];
    start(&mut f, chans(&[100.1e6, 100.2e6]), s);
    f.run(0.6);
    assert_eq!(f.freq(), 100.2e6);
    f.event(&TapEvent::Decode(&Decode::new(ModeId("nfm"), "voice")));
    f.run(3.0);
    assert_eq!(f.freq(), 100.2e6, "proven: held");
}
