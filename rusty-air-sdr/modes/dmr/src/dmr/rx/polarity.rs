// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A mirrored spectrum (I and Q swapped by the radio or in a recording) turns the 4FSK levels over. The voice and data
//! syncs of DMR are each other's negatives, so the sync alone cannot tell: an inverted signal finds its syncs, and the
//! bursts behind them fail (a voice burst reads as a data burst whose slot type passes one time in three, with a colour
//! code that is noise). So the receiver counts the strong, clean syncs that bring nothing that passed a check (a CRC, a
//! Reed-Solomon code, the embedded signalling of a superframe, a short LC) and turns the levels over when there are
//! many. Weak syncs are not counted: near the decoding limit the bursts fail in either reading.

use super::*;

/// Strong syncs with nothing checked before the levels are turned over: while the reading is not confirmed, and after
/// it was (a channel that decoded is not turned over by a short run of bursts that are hard to read).
const HUNT: u32 = 4;
const HOLD: u32 = 48;
/// A sync counts when all its 24 symbols are right and the SNR of its fit is at least this (dB): far above the
/// decoding limit, where a burst in the right reading passes its checks.
const STRONG_SNR_DB: f32 = 15.0;

impl DmrReceiver {
    /// Something that passed a check was read: the levels are read the right way round.
    pub(super) fn confirm_polarity(&mut self) {
        self.unchecked = 0;
        self.pol_sure = true;
    }

    /// A sync whose burst may confirm the reading (`bad`: wrong sync symbols, `snr`: of its fit). True when the
    /// levels were turned over and the sync is no longer valid.
    pub(super) fn note_sync(&mut self, bad: usize, snr: f32) -> bool {
        if bad > 0 || snr < STRONG_SNR_DB {
            return false;
        }
        self.unchecked += 1;
        if self.unchecked < if self.pol_sure { HOLD } else { HUNT } {
            return false;
        }
        self.flip_polarity();
        true
    }

    fn flip_polarity(&mut self) {
        self.inverted = !self.inverted;
        self.unchecked = 0;
        self.pol_sure = false;
        self.ring.negate();
        self.pend.clear();
        self.recent.clear();
        self.slots = Default::default();
        self.last_bs = None;
        self.slc_have = 0;
        self.cc = None;
        self.family = None;
        self.last_good = 0;
    }

    /// True when the receiver reads the spectrum mirrored.
    pub fn inverted(&self) -> bool {
        self.inverted
    }
}
