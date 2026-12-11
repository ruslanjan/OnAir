// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Taps: a mask that changes, the shared IQ block, the status on request.

use super::*;
use rusty_air_sdr_core::Complex32;
use std::sync::atomic::{AtomicBool, AtomicU32};

/// Wants IQ only while `on` is set; keeps the shared block of each event.
struct SwitchTap {
    on: Arc<AtomicBool>,
    events: Arc<AtomicUsize>,
    blocks: Kept,
}

impl Tap for SwitchTap {
    fn name(&self) -> &str {
        "switch"
    }
    fn wants(&self) -> TapMask {
        if self.on.load(Ordering::Relaxed) {
            TapMask::IQ
        } else {
            TapMask::NONE
        }
    }
    fn event(&mut self, ev: &TapEvent<'_>, ctx: &mut TapCtx) {
        if let TapEvent::Iq { samples, .. } = ev {
            self.events.fetch_add(1, Ordering::Relaxed);
            let block = ctx.share(samples);
            assert_eq!(&block[..], *samples);
            let mut kept = self.blocks.lock().unwrap();
            kept.push(block);
            let n = kept.len();
            kept.drain(..n.saturating_sub(4));
        }
    }
}

type Kept = Arc<Mutex<Vec<Arc<[Complex32]>>>>;

fn switch_tap(on: &Arc<AtomicBool>) -> (Box<SwitchTap>, Arc<AtomicUsize>, Kept) {
    let t = SwitchTap {
        on: on.clone(),
        events: Arc::default(),
        blocks: Arc::default(),
    };
    let (events, blocks) = (t.events.clone(), t.blocks.clone());
    (Box::new(t), events, blocks)
}

#[test]
fn a_tap_that_is_off_is_not_called_and_taps_share_one_block() {
    let (f, _) = factories(tone_src(1000.0), 1, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), true, f);
    let on = Arc::new(AtomicBool::new(false));
    let (a, a_events, a_blocks) = switch_tap(&on);
    let (b, b_events, b_blocks) = switch_tap(&on);
    e.add_tap(a).unwrap();
    e.add_tap(b).unwrap();
    wait_for(&e, 5.0, |s| s.taps.len() == 2 && s.spectrum_seq >= 3);
    assert_eq!(a_events.load(Ordering::Relaxed), 0);
    on.store(true, Ordering::Relaxed);
    wait_for(&e, 5.0, |_| {
        a_events.load(Ordering::Relaxed) >= 3 && b_events.load(Ordering::Relaxed) >= 3
    });
    assert!(e.send(Command::Stop));
    wait_for(&e, 5.0, |s| !s.running);
    // the two taps hold the same allocation, not two copies
    let (a, b) = (a_blocks.lock().unwrap(), b_blocks.lock().unwrap());
    let (x, y) = (a.last().unwrap(), b.last().unwrap());
    assert!(Arc::ptr_eq(x, y));
    drop((a, b));
    // off again: no more events
    on.store(false, Ordering::Relaxed);
    assert!(e.send(Command::Start));
    wait_for(&e, 5.0, |s| s.running);
    std::thread::sleep(Duration::from_millis(50));
    let n = a_events.load(Ordering::Relaxed);
    let seq = e.snapshot().spectrum_seq;
    wait_for(&e, 5.0, |s| s.spectrum_seq >= seq + 3);
    assert_eq!(a_events.load(Ordering::Relaxed), n);
}

#[test]
fn share_makes_a_new_block_for_other_samples() {
    let mut ctx = TapCtx::default();
    let x = [Complex32::new(1.0, 2.0); 8];
    let y = [Complex32::new(3.0, 4.0); 8];
    let a = ctx.share(&x);
    assert!(Arc::ptr_eq(&a, &ctx.share(&x)));
    let b = ctx.share(&y);
    assert!(!Arc::ptr_eq(&a, &b));
    assert_eq!(b[0], y[0]);
    assert_eq!(ctx.share(&x[..4]).len(), 4);
}

/// Counts the blocks and the calls of `status`.
struct StatusRx {
    blocks: Arc<AtomicU32>,
    calls: Arc<AtomicU32>,
}

impl Receiver for StatusRx {
    fn mode(&self) -> ModeId {
        ModeId("ais")
    }
    fn process(&mut self, _iq: &[Complex32], _out: &mut RxOutput) {
        self.blocks.fetch_add(1, Ordering::Relaxed);
    }
    fn status(&self) -> RxStatus {
        self.calls.fetch_add(1, Ordering::Relaxed);
        RxStatus {
            text: "counted".into(),
            ..RxStatus::default()
        }
    }
    fn reset(&mut self) {}
}

#[test]
fn the_status_is_read_for_a_publish_and_not_for_each_block() {
    let (blocks, calls) = (Arc::new(AtomicU32::new(0)), Arc::new(AtomicU32::new(0)));
    let (b, c) = (blocks.clone(), calls.clone());
    let (mut f, _) = factories(tone_src(1000.0), 1, None);
    f.make_receiver = Box::new(move |_| {
        let rx = StatusRx {
            blocks: b.clone(),
            calls: c.clone(),
        };
        Some(Box::new(rx) as Box<dyn Receiver>)
    });
    // not paced: many blocks between two publishes
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, true), true, f);
    let s = wait_for(&e, 5.0, |s| {
        s.status.text == "counted" && s.spectrum_seq >= 20
    });
    let calls = calls.load(Ordering::Relaxed);
    let blocks = blocks.load(Ordering::Relaxed);
    assert!(blocks > 40, "{blocks}");
    assert!(
        calls < blocks / 2,
        "{calls} status calls for {blocks} blocks"
    );
    assert_eq!(s.receiver_status.text, "counted");
}

/// Reads the snapshot when a spectrum frame comes, as the window does.
struct FrameTap {
    shared: Arc<crate::Shared>,
    /// (frames, frames that the snapshot did not hold yet)
    seen: Arc<Mutex<(u32, u32)>>,
}

impl Tap for FrameTap {
    fn name(&self) -> &str {
        "frame"
    }
    fn wants(&self) -> TapMask {
        TapMask::SPECTRUM
    }
    fn event(&mut self, ev: &TapEvent<'_>, _ctx: &mut TapCtx) {
        if let TapEvent::Spectrum { db, .. } = ev {
            let mut seen = self.seen.lock().unwrap();
            seen.0 += 1;
            if self.shared.snapshot().spectrum != *db {
                seen.1 += 1;
            }
        }
    }
}

#[test]
fn the_snapshot_holds_a_spectrum_frame_before_the_taps_get_it() {
    let (f, _) = factories(tone_src(1000.0), 1, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), false, f);
    let seen = Arc::new(Mutex::new((0, 0)));
    e.add_tap(Box::new(FrameTap { shared: e.shared.clone(), seen: seen.clone() })).unwrap();
    assert!(e.send(Command::Start));
    wait_for(&e, 5.0, |_| seen.lock().unwrap().0 >= 5);
    assert_eq!(seen.lock().unwrap().1, 0, "a tap got a frame that the snapshot did not hold");
}
