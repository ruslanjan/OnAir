// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The place of the one state of a plugin instance (used by `export_mode!` and `export_codec!`).

use core::cell::UnsafeCell;

/// Holds the receiver or the decoder of this instance.
pub struct Slot<T>(UnsafeCell<Option<T>>);

// SAFETY: a WebAssembly instance of a plugin has one thread, and the program calls one
// exported function at a time; the host functions do not call back into the plugin.
unsafe impl<T> Sync for Slot<T> {}

impl<T> Slot<T> {
    #[allow(clippy::new_without_default)]
    pub const fn new() -> Slot<T> {
        Slot(UnsafeCell::new(None))
    }

    /// Puts the state in place. Returns 0 when there is a state, 1 when `value` is None.
    pub fn set(&self, value: Option<T>) -> i32 {
        let rc = if value.is_some() { 0 } else { 1 };
        // SAFETY: see the `Sync` note: no other reference to the content is live.
        unsafe { *self.0.get() = value };
        rc
    }

    /// Runs `f` on the state; None when `open` was not called or failed.
    pub fn with<R>(&self, f: impl FnOnce(&mut T) -> R) -> Option<R> {
        // SAFETY: see the `Sync` note.
        unsafe { (*self.0.get()).as_mut().map(f) }
    }
}
