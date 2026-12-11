// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The engine's side of the audio ring: how frames go into it.
//!
//! - A radio ([`Feed::push_live`]) never waits. The clock loop holds the
//!   fill at the target. After the device ran dry (the start, a pause of
//!   the sound, a stall of the engine) the feed adds silence up to the
//!   target, so the next sound has its reserve at once. When the ring gets
//!   too full (a burst after a stall) the feed drops sound until the fill
//!   is at the target again: one gap, and the delay is short again.
//! - A file ([`Feed::push_file`]) loses no sound: frames that have no room
//!   stay in a backlog, and the engine waits for the device in short steps
//!   ([`Feed::wait_step`]) between which it answers commands.

use super::clock::ClockLoop;
use super::ring::{Frame, RingWriter};
use std::time::Duration;

/// Fill the clock loop holds for a radio, seconds.
const TARGET_SECONDS: f64 = 0.1;

/// What [`Feed::wait_step`] found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Wait {
    /// The backlog is in the ring.
    Done,
    /// Frames still wait: wait a little and call again.
    Again,
    /// The device is stalled: the backlog was dropped.
    GaveUp,
}

pub(crate) struct Feed {
    ring: RingWriter,
    clock: ClockLoop,
    /// Frames one device callback takes: the largest of the last callbacks
    /// (a single large one is forgotten in some seconds).
    callback: usize,
    /// `RingWriter::underruns` at the last live block.
    seen_underruns: u64,
    /// Sound is dropped until the fill is at the target again.
    overfull: bool,
    /// The last block came from a radio.
    live: bool,
    /// Frames of a file that had no room.
    backlog: Vec<Frame>,
    /// The last wait timed out: do not wait again until the ring has room.
    stalled: bool,
}

impl Feed {
    pub(crate) fn new(ring: RingWriter, rate: u32) -> Feed {
        let target = (f64::from(rate) * TARGET_SECONDS) as usize;
        Feed {
            clock: ClockLoop::new(rate, target.min(ring.capacity() / 2)),
            ring,
            callback: 0,
            seen_underruns: 0,
            overfull: false,
            live: false,
            backlog: Vec::new(),
            stalled: false,
        }
    }

    /// The fill to hold: 100 ms, or two device callbacks when that is more,
    /// at most half of the ring.
    fn target(&mut self) -> usize {
        let decayed = self.callback - self.callback.div_ceil(256);
        self.callback = self.ring.callback_frames().max(decayed);
        let base = (self.clock.rate() * TARGET_SECONDS) as usize;
        base.max(2 * self.callback).min(self.ring.capacity() / 2)
    }

    /// The factor for the ratio of the audio resampler (1 for a file).
    pub(crate) fn trim(&self) -> f64 {
        if self.live { self.clock.trim() } else { 1.0 }
    }

    /// The clock correction in parts per million.
    #[cfg(test)]
    pub(crate) fn ppm(&self) -> f64 {
        self.clock.ppm()
    }

    /// Queue a block from a radio. False when sound was dropped.
    pub(crate) fn push_live(&mut self, frames: &[Frame]) -> bool {
        self.backlog.clear();
        self.stalled = false;
        let target = self.target();
        self.clock.set_target(target);
        let mut fill = self.ring.fill();
        let underruns = self.ring.underruns();
        let ran_dry = underruns != self.seen_underruns || fill == 0;
        self.seen_underruns = underruns;
        if !self.live {
            self.live = true;
            self.clock.restart(fill);
        }
        if self.overfull {
            if fill > target {
                return false;
            }
            self.overfull = false;
            self.clock.restart(fill);
        }
        if ran_dry && fill < target {
            fill += self.ring.silence(target - fill);
            self.clock.restart(fill);
        }
        let high = (target + self.ring.capacity()) / 2;
        if fill > high {
            self.overfull = true;
            return false;
        }
        self.clock.update(fill, frames.len());
        if self.ring.push(frames) < frames.len() {
            self.overfull = true;
            return false;
        }
        true
    }

    /// Queue a block with no wait and no correction (a source that runs
    /// faster than real time). False when frames had no room.
    pub(crate) fn push_plain(&mut self, frames: &[Frame]) -> bool {
        self.leave_live();
        self.backlog.clear();
        self.ring.push(frames) == frames.len()
    }

    /// Queue a block of a file. Frames with no room stay in the backlog
    /// (see [`Feed::wait_step`]). False when the backlog was full and its
    /// oldest frames were dropped.
    pub(crate) fn push_file(&mut self, frames: &[Frame]) -> bool {
        self.leave_live();
        if self.backlog.is_empty() {
            let n = self.ring.push(frames);
            self.backlog.extend_from_slice(&frames[n..]);
        } else {
            self.backlog.extend_from_slice(frames);
            self.flush();
        }
        let over = self.backlog.len().saturating_sub(self.ring.capacity());
        self.backlog.drain(..over);
        over == 0
    }

    fn leave_live(&mut self) {
        self.live = false;
        self.overfull = false;
    }

    /// Move what has room from the backlog to the ring; gives the frames
    /// that still wait.
    fn flush(&mut self) -> usize {
        let n = self.ring.push(&self.backlog);
        self.backlog.drain(..n);
        self.backlog.len()
    }

    /// Frames of a file that wait for room.
    pub(crate) fn backlog(&self) -> usize {
        self.backlog.len()
    }

    /// Forget the frames that wait (the source stopped or changed).
    pub(crate) fn clear_backlog(&mut self) {
        self.backlog.clear();
    }

    /// One step of the wait for the device: `waited` is the time since the
    /// wait started, `limit` the longest wait. After a wait that timed out
    /// (a stalled device) the next blocks do not wait: they drop at once,
    /// as for a radio, until the ring takes a full backlog again.
    pub(crate) fn wait_step(&mut self, waited: Duration, limit: Duration) -> Wait {
        if self.flush() == 0 {
            self.stalled = false;
            return Wait::Done;
        }
        if self.stalled || waited >= limit {
            self.stalled = true;
            self.backlog.clear();
            return Wait::GaveUp;
        }
        Wait::Again
    }
}

#[cfg(test)]
mod tests {
    use super::super::ring::{RingReader, ring};
    use super::*;

    const MS: Duration = Duration::from_millis(1);

    fn feed() -> (Feed, RingReader) {
        let (w, r) = ring(24_000);
        (Feed::new(w, 48_000), r)
    }

    fn block(n: usize) -> Vec<Frame> {
        vec![[0.5, -0.5]; n]
    }

    /// The device plays `n` frames; gives the number that were sound.
    fn play(r: &mut RingReader, n: usize) -> usize {
        r.take(n).filter(|f| f[0] != 0.0).count()
    }

    #[test]
    fn a_radio_starts_with_a_reserve_of_silence() {
        let (mut f, mut r) = feed();
        assert_eq!(play(&mut r, 480), 0); // the device runs before the sound
        assert!(f.push_live(&block(480)));
        assert_eq!(f.ring.fill(), 4800 + 480);
        // steady: no more silence is added
        for _ in 0..200 {
            assert_eq!(r.take(480).count(), 480);
            assert!(f.push_live(&block(480)));
        }
        assert_eq!(f.ring.fill(), 4800 + 480);
        assert_eq!(f.trim(), 1.0);
        // a pause of the sound (squelch): the ring runs dry, then fills again
        for _ in 0..11 {
            assert_eq!(r.take(480).count(), 480);
        }
        assert_eq!(r.take(480).count(), 0);
        assert!(f.push_live(&block(480)));
        assert_eq!(f.ring.fill(), 4800 + 480);
    }

    #[test]
    fn a_large_device_callback_makes_the_reserve_larger() {
        let (mut f, mut r) = feed();
        assert_eq!(play(&mut r, 4096), 0);
        assert!(f.push_live(&block(480)));
        assert_eq!(f.ring.fill(), 2 * 4096 + 480);
        // at most half of the ring
        assert_eq!(play(&mut r, 20_000), 480);
        assert!(f.push_live(&block(480)));
        assert_eq!(f.ring.fill(), 12_000 + 480);
        // the usual callback again: the large one is forgotten
        for _ in 0..3000 {
            r.take(480).count();
            f.push_live(&block(480));
        }
        r.take(24_000).count();
        r.take(480).count();
        assert!(f.push_live(&block(480)));
        assert_eq!(f.ring.fill(), 4800 + 480);
    }

    #[test]
    fn a_burst_makes_one_gap_and_the_delay_stays_short() {
        let (mut f, mut r) = feed();
        r.take(1).count();
        assert!(f.push_live(&block(480)));
        // the engine catches up after a stall: 0.5 s of sound at once
        let mut dropped = 0;
        for _ in 0..50 {
            dropped += usize::from(!f.push_live(&block(480)));
        }
        assert!(dropped > 0 && dropped < 50, "{dropped}");
        assert!(f.ring.fill() <= 15_000, "{}", f.ring.fill());
        // sound is dropped until the device has played down to the target
        r.take(4800).count();
        assert!(!f.push_live(&block(480)));
        r.take(f.ring.fill() - 4800).count();
        assert!(f.push_live(&block(480)));
        assert_eq!(f.ring.fill(), 4800 + 480);
    }

    #[test]
    fn a_fast_radio_is_slowed_and_loses_nothing() {
        // the radio gives 480 frames while the device plays 478 (4000 ppm)
        let (mut f, mut r) = feed();
        r.take(1).count();
        for i in 0..6000 {
            let n = (480.0 / f.trim()).round() as usize;
            assert!(f.push_live(&block(n)), "block {i}");
            assert_eq!(r.take(478).count(), 478, "block {i}");
        }
        assert!(f.ppm() > 3000.0, "{}", f.ppm());
        assert!(f.ring.fill() < 12_000, "{}", f.ring.fill());
    }

    #[test]
    fn a_file_loses_nothing() {
        let (mut f, mut r) = feed();
        assert!(f.push_file(&block(20_000)));
        assert!(f.push_file(&block(6000)));
        assert_eq!((f.ring.fill(), f.backlog()), (24_000, 2000));
        assert_eq!(f.trim(), 1.0);
        assert_eq!(f.wait_step(Duration::ZERO, 500 * MS), Wait::Again);
        assert!(f.push_file(&block(1000))); // goes behind the backlog
        assert_eq!(play(&mut r, 2500), 2500);
        assert_eq!(f.wait_step(2 * MS, 500 * MS), Wait::Again);
        assert_eq!(f.backlog(), 500);
        assert_eq!(play(&mut r, 2500), 2500);
        assert_eq!(f.wait_step(4 * MS, 500 * MS), Wait::Done);
        assert_eq!(play(&mut r, 48_000), 27_000 - 5000);
    }

    #[test]
    fn a_stalled_device_is_waited_for_once() {
        let (mut f, mut r) = feed();
        assert!(f.push_file(&block(25_000)));
        assert_eq!(f.wait_step(499 * MS, 500 * MS), Wait::Again);
        assert_eq!(f.wait_step(500 * MS, 500 * MS), Wait::GaveUp);
        assert_eq!(f.backlog(), 0);
        // the next blocks do not wait while the ring stays full
        for _ in 0..10 {
            assert!(f.push_file(&block(1000)));
            assert_eq!(f.wait_step(Duration::ZERO, 500 * MS), Wait::GaveUp);
        }
        // room again: the wait comes back
        r.take(3000).count();
        assert!(f.push_file(&block(1000)));
        assert_eq!(f.wait_step(Duration::ZERO, 500 * MS), Wait::Done);
        assert!(f.push_file(&block(3000)));
        assert_eq!(f.wait_step(Duration::ZERO, 500 * MS), Wait::Again);
    }

    #[test]
    fn the_backlog_has_a_limit() {
        let (mut f, _r) = feed();
        assert!(f.push_file(&block(48_000)));
        assert_eq!(f.backlog(), 24_000);
        assert!(!f.push_file(&block(10)));
        assert_eq!(f.backlog(), 24_000);
        f.clear_backlog();
        assert_eq!(f.backlog(), 0);
        // a source faster than real time drops what has no room
        assert!(!f.push_plain(&block(10)));
    }
}
