// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A lock that follows the last good result. `RxStatus::locked` says "the
//! receiver decodes now". A receiver of bursts or of search passes has no
//! synchroniser state to show, so it holds the lock for a time after each
//! good frame and loses it when no more come. "Decoded once since the
//! start" is not a lock.

/// The lock of a receiver that knows only its good results.
///
/// The unit of the hold and of [`LockHold::pass`] is the caller's: seconds
/// of input for most receivers, search passes for a cell scanner.
#[derive(Debug, Clone, Copy)]
pub struct LockHold {
    hold: f64,
    age: f64,
    seen: u64,
}

impl LockHold {
    /// Not locked; locked for `hold` after each good result.
    pub const fn new(hold: f64) -> Self {
        Self {
            hold,
            age: f64::INFINITY,
            seen: 0,
        }
    }

    /// A good result now.
    pub fn good(&mut self) {
        self.age = 0.0;
    }

    /// `dt` of input passed.
    pub fn pass(&mut self, dt: f64) {
        if dt.is_finite() && dt > 0.0 {
            self.age += dt;
        }
    }

    /// `dt` of input passed, with a good result in it or not.
    pub fn step(&mut self, good: bool, dt: f64) {
        if good {
            self.age = 0.0;
        } else {
            self.pass(dt);
        }
    }

    /// `dt` of input passed; `count` is the receiver's count of good results
    /// (frames, CRC-good blocks). A higher count than the last one is a good
    /// result, a lower one (the receiver began again) is not.
    pub fn count(&mut self, count: u64, dt: f64) {
        let good = count > self.seen;
        self.seen = count;
        self.step(good, dt);
    }

    /// True for the hold time after the last good result.
    pub fn locked(&self) -> bool {
        self.age < self.hold
    }
}

#[cfg(test)]
mod tests {
    use super::LockHold;

    #[test]
    fn locks_on_a_good_result_and_loses_it() {
        let mut l = LockHold::new(2.0);
        assert!(!l.locked());
        l.pass(100.0);
        assert!(!l.locked());
        l.good();
        assert!(l.locked());
        l.pass(1.5);
        assert!(l.locked());
        l.pass(0.6);
        assert!(!l.locked());
    }

    #[test]
    fn follows_a_count_of_good_results() {
        let mut l = LockHold::new(1.0);
        l.count(0, 0.5);
        assert!(!l.locked());
        l.count(3, 0.5);
        assert!(l.locked());
        l.count(3, 0.5);
        assert!(l.locked());
        l.count(3, 0.6);
        assert!(!l.locked());
        // the receiver began again: a lower count is not a decode
        l.count(0, 0.1);
        assert!(!l.locked());
        l.count(1, 0.1);
        assert!(l.locked());
        l.pass(f64::NAN);
        assert!(l.locked());
    }
}
