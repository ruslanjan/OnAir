// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The place of the activity that is current (`android`). Android can
//! destroy the activity and make a new one in the same process, and then it
//! calls `android_main` again with a new `AndroidApp`. So the place is not
//! set once: each `android_main` puts its activity in, and takes it out when
//! its window closes. The code that calls Java reads the place at each call.
//!
//! The type is apart from `android` so that the tests run on each system.

use std::sync::{PoisonError, RwLock};

/// The current value and its number. The number is 1 for the first value
/// and one more for each next value; 0 means that there was no value yet.
pub(crate) struct Current<T> {
    slot: RwLock<(u64, Option<T>)>,
}

impl<T: Clone> Current<T> {
    pub(crate) const fn new() -> Self {
        Self { slot: RwLock::new((0, None)) }
    }

    /// Puts a new value in the place of the old one. Returns its number.
    pub(crate) fn set(&self, value: T) -> u64 {
        let mut slot = self.slot.write().unwrap_or_else(PoisonError::into_inner);
        slot.0 += 1;
        slot.1 = Some(value);
        slot.0
    }

    /// Takes out the value with this number. A newer value stays: the old
    /// `android_main` can end after the new one started. True when the value
    /// was taken out.
    pub(crate) fn clear(&self, number: u64) -> bool {
        let mut slot = self.slot.write().unwrap_or_else(PoisonError::into_inner);
        if slot.0 != number || slot.1.is_none() {
            return false;
        }
        slot.1 = None;
        true
    }

    /// A copy of the current value and its number (`None`: no activity).
    pub(crate) fn get(&self) -> Option<(u64, T)> {
        let slot = self.slot.read().unwrap_or_else(PoisonError::into_inner);
        slot.1.clone().map(|v| (slot.0, v))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_new_activity_replaces_the_old_one() {
        let c = Current::new();
        assert_eq!(c.get(), None);
        let first = c.set("first");
        assert_eq!(c.get(), Some((first, "first")));
        // Android made the activity again: the second `android_main`
        let second = c.set("second");
        assert_ne!(first, second);
        assert_eq!(c.get(), Some((second, "second")));
    }

    #[test]
    fn the_end_of_an_old_activity_leaves_the_new_one() {
        let c = Current::new();
        let first = c.set("first");
        let second = c.set("second");
        // the first `android_main` ends after the second one started
        assert!(!c.clear(first));
        assert_eq!(c.get(), Some((second, "second")));
        assert!(c.clear(second));
        assert_eq!(c.get(), None);
        // a second end does nothing
        assert!(!c.clear(second));
    }

    #[test]
    fn no_activity_after_the_window_closed() {
        let c = Current::new();
        let n = c.set(7);
        assert!(c.clear(n));
        assert_eq!(c.get(), None);
        // the next activity has a new number, so a value kept for the old one is not used
        assert!(c.set(8) > n);
    }
}
