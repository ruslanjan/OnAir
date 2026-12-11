// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Audio output. The engine pushes stereo frames at the device rate into a
//! ring (`ring`); the device callback (`device`) takes them, plays silence
//! when the ring is empty, and applies volume and mute. `feed` is the
//! engine's side: a radio gets clock correction (`clock`), a file waits for
//! the device and loses no sound.
//! Every failure is returned as text: the engine shows it and goes on.

// without the `audio` feature no device opens, so the ring has no user
#![cfg_attr(not(feature = "audio"), allow(dead_code))]

mod clock;
#[cfg(feature = "audio")]
mod device;
mod feed;
mod ring;

pub(crate) use feed::{Feed, Wait};
pub(crate) use ring::Frame;
#[cfg(test)]
pub(crate) use ring::RingReader;

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};

/// Volume and mute, shared with the device callback.
pub struct AudioCtl {
    volume: AtomicU32,
    muted: AtomicBool,
}

impl AudioCtl {
    pub fn new() -> Arc<AudioCtl> {
        Arc::new(AudioCtl {
            volume: AtomicU32::new(1.0f32.to_bits()),
            muted: AtomicBool::new(false),
        })
    }
    pub fn set_volume(&self, v: f32) {
        let v = if v.is_finite() {
            v.clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.volume.store(v.to_bits(), Ordering::Relaxed);
    }
    pub fn set_muted(&self, m: bool) {
        self.muted.store(m, Ordering::Relaxed);
    }
    /// The gain to apply now.
    #[cfg_attr(not(feature = "audio"), allow(dead_code))]
    pub fn gain(&self) -> f32 {
        if self.muted.load(Ordering::Relaxed) {
            0.0
        } else {
            f32::from_bits(self.volume.load(Ordering::Relaxed))
        }
    }
}

/// The open sound card and the engine's side of its ring.
pub struct AudioOut {
    pub(crate) feed: Feed,
    rate: u32,
    /// None in the tests (a ring with no device).
    #[cfg(feature = "audio")]
    _device: Option<device::Device>,
}

impl AudioOut {
    #[cfg(feature = "audio")]
    pub fn open(ctl: Arc<AudioCtl>) -> Result<AudioOut, String> {
        let (dev, rate, ring) = device::Device::open(ctl)?;
        Ok(AudioOut {
            feed: Feed::new(ring, rate),
            rate,
            _device: Some(dev),
        })
    }

    /// A ring of `capacity` frames with no device: the test plays the
    /// device with the reader.
    #[cfg(test)]
    pub(crate) fn for_test(rate: u32, capacity: usize) -> (AudioOut, ring::RingReader) {
        let (w, r) = ring::ring(capacity);
        let out = AudioOut {
            feed: Feed::new(w, rate),
            rate,
            #[cfg(feature = "audio")]
            _device: None,
        };
        (out, r)
    }

    /// Stand-in when the crate is built without the `audio` feature.
    #[cfg(not(feature = "audio"))]
    pub fn open(_ctl: Arc<AudioCtl>) -> Result<AudioOut, String> {
        Err("this build has no audio output".into())
    }

    /// The device rate, frames each second.
    pub fn rate(&self) -> u32 {
        self.rate
    }
}
