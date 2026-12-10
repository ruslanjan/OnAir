// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! What the engine does after a receiver panicked. A receiver that fails
//! on its input would fail again on the next block of the same input, so a
//! new receiver alone gives a loop: a panic, a new receiver, a panic, with
//! the log and the processor busy and nothing received.
//!
//! * After a failure the new receiver gets no signal for a while: 0.5 s,
//!   then 1, 2 and 4 s of signal (at most 30 s).
//! * After [`LIMIT`] failures with less than [`QUIET`] seconds of good
//!   running between them the receiver is stopped: it gets no signal until
//!   the user changes the mode, the frequency or the input, or starts again.
//!   The text of the last failure stays in the snapshot.
//!
//! The times are seconds of signal, not of the clock: a file that plays
//! faster than real time skips the same part of the recording.

use super::*;

/// The first wait after a failure, seconds of signal.
const FIRST_WAIT: f64 = 0.5;
/// The longest wait.
const MAX_WAIT: f64 = 30.0;
/// Failures in a row that stop the receiver.
pub(super) const LIMIT: u32 = 5;
/// Seconds of running with no failure that clear the count.
const QUIET: f64 = 60.0;

/// What a failure leads to.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Verdict {
    /// The new receiver gets signal again after this many seconds.
    Wait(f64),
    /// Stopped after this many failures.
    Stopped(u32),
}

/// The failures of one receiver.
#[derive(Debug, Default)]
pub(super) struct Faults {
    count: u32,
    /// The signal time of the last failure and when the receiver runs again.
    last: f64,
    resume: f64,
    stopped: bool,
}

impl Faults {
    /// True while the receiver must get no signal (`now`: seconds of signal).
    pub(super) fn held(&mut self, now: f64) -> bool {
        if now < self.last {
            // a new input counts its time from zero again
            *self = Faults::default();
        }
        self.stopped || now < self.resume
    }

    /// The receiver panicked at `now`.
    pub(super) fn failed(&mut self, now: f64) -> Verdict {
        if now - self.resume > QUIET {
            self.count = 0;
        }
        self.count += 1;
        self.last = now;
        if self.count >= LIMIT {
            self.stopped = true;
            return Verdict::Stopped(self.count);
        }
        let wait = (FIRST_WAIT * f64::from(1u32 << (self.count - 1))).min(MAX_WAIT);
        self.resume = now + wait;
        Verdict::Wait(wait)
    }

    /// The user changed the mode, the frequency or the input, or started
    /// again: the receiver may run.
    pub(super) fn reset(&mut self) {
        *self = Faults::default();
    }
}

/// The text for the user after a failure of the receiver `name`.
pub(super) fn failure_text(name: &str, why: &str, v: Verdict) -> String {
    match v {
        Verdict::Wait(w) => {
            format!("receiver {name} failed ({why}); restarted it, it gets signal again in {w} s")
        }
        Verdict::Stopped(n) => format!(
            "receiver {name} failed {n} times ({why}); stopped it. Change the mode, the frequency or the input, \
             or start again, to try it again"
        ),
    }
}

impl Worker {
    /// The receiver of the first mode panicked in `process`: note it, make
    /// a new receiver and hold it back (see the module text).
    pub(super) fn receiver_failed(&mut self, why: &str) {
        let v = self.faults.failed(self.seconds);
        let text = failure_text(registry::name(self.mode), why, v);
        log::error!("{text}");
        self.error = None;
        match self.new_receiver() {
            Some(rx) => {
                if let Some(p) = self.pipeline.as_mut() {
                    p.rx = rx;
                }
                self.error = Some(text);
            }
            // the reason is in self.error
            None => self.pipeline = None,
        }
        self.dirty = true;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn waits_grow_then_the_receiver_stops() {
        let mut f = Faults::default();
        assert!(!f.held(0.0));
        let mut now = 10.0;
        for want in [0.5, 1.0, 2.0, 4.0] {
            assert_eq!(f.failed(now), Verdict::Wait(want));
            assert!(f.held(now) && f.held(now + want - 0.01));
            now += want;
            assert!(!f.held(now));
        }
        assert_eq!(f.failed(now), Verdict::Stopped(5));
        // stopped: no time ends it, a reset does
        assert!(f.held(now + 1e6));
        f.reset();
        assert!(!f.held(now));
    }

    #[test]
    fn good_running_clears_the_count_and_a_new_input_starts_again() {
        let mut f = Faults::default();
        for _ in 0..3 {
            f.failed(100.0);
        }
        // more than a minute with no failure: the next one is a first one
        assert_eq!(f.failed(100.0 + 2.0 + QUIET + 1.0), Verdict::Wait(0.5));
        // failures far apart never stop the receiver
        let mut now = 1000.0;
        for _ in 0..20 {
            now += 2.0 * QUIET;
            assert_eq!(f.failed(now), Verdict::Wait(0.5));
        }
        // the signal time went back (a new input): not held
        let mut f = Faults::default();
        for _ in 0..LIMIT {
            f.failed(500.0);
        }
        assert!(f.held(500.0) && !f.held(0.0));
        let t = failure_text("AIS", "bug", Verdict::Stopped(5));
        assert!(t.contains("failed 5 times (bug); stopped it"));
    }
}
