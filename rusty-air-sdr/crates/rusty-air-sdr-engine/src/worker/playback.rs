// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Sound to the taps and the sound card. A radio never waits for the
//! device: the clock correction of `crate::audio` holds the ring at its
//! target. A file loses no sound: it waits for the device, and the engine
//! answers commands during that wait.

use super::*;
use crate::audio::Wait;
use rusty_air_sdr_core::AudioBlock;

/// The engine looks at the ring this often while a file waits for it.
const WAIT_SLICE: Duration = Duration::from_millis(2);

impl Worker {
    /// Send a block of sound to the taps and the speakers.
    pub(super) fn play_audio(&mut self, a: &AudioBlock) {
        if self.tap_mask.contains(TapMask::AUDIO) {
            let mut taps = std::mem::take(&mut self.taps);
            let err = dispatch(&mut taps, &TapEvent::Audio(a), &mut self.tap_commands);
            self.taps = taps;
            self.after_dispatch(err);
        }
        let live = self.source.as_ref().is_none_or(|s| s.is_realtime());
        let Some((dev, rs)) = self.audio.as_mut() else {
            return;
        };
        // the clock correction of a radio: a small change of the ratio
        rs.set_trim(dev.feed.trim());
        self.audio_frames.clear();
        rs.process(a, &mut self.audio_frames);
        if let Some(c) = self.cleanup.as_mut() {
            c.process(self.audio_frames.as_flattened_mut());
        }
        let ok = if live {
            dev.feed.push_live(&self.audio_frames)
        } else if self.cfg.unpaced {
            dev.feed.push_plain(&self.audio_frames)
        } else {
            // the frames with no room wait for `drain_audio`
            dev.feed.push_file(&self.audio_frames)
        };
        if !ok {
            self.shared.dropped.fetch_add(1, Ordering::Relaxed);
        }
    }

    /// True when sound of a file waits for room in the ring.
    pub(super) fn audio_waits(&self) -> bool {
        self.audio
            .as_ref()
            .is_some_and(|(d, _)| d.feed.backlog() > 0)
    }

    /// Wait until the sound card has taken the sound of a file that waits
    /// (at most `AUDIO_WAIT_MAX`), and handle the commands that arrive
    /// meanwhile. A stalled device drops the sound, as for a radio.
    pub(super) fn drain_audio(&mut self) -> Flow {
        let t0 = Instant::now();
        loop {
            let Some((dev, _)) = self.audio.as_mut() else {
                return Flow::Go;
            };
            match dev.feed.wait_step(t0.elapsed(), AUDIO_WAIT_MAX) {
                Wait::Done => return Flow::Go,
                Wait::GaveUp => {
                    self.shared.dropped.fetch_add(1, Ordering::Relaxed);
                    return Flow::Go;
                }
                Wait::Again => {}
            }
            match self.cmd_rx.recv_timeout(WAIT_SLICE) {
                Ok(c) => {
                    if let Flow::Quit = self.handle(c) {
                        return Flow::Quit;
                    }
                    if !self.running || self.source.is_none() {
                        self.forget_audio_backlog();
                        return Flow::Go;
                    }
                    if self.dirty {
                        self.publish(); // the answer does not wait for the device
                    }
                }
                Err(RecvTimeoutError::Timeout) => {}
                Err(RecvTimeoutError::Disconnected) => return Flow::Quit,
            }
        }
    }

    /// The source stopped or changed: its sound that waits is not played.
    pub(super) fn forget_audio_backlog(&mut self) {
        if let Some((dev, _)) = self.audio.as_mut() {
            dev.feed.clear_backlog();
        }
    }
}
