// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SEAM: the only place where the engine reaches the other crates.
//!
//! Today every item here points at the engine's own small fallback code in
//! `src/fallback/` because `onair-source`, `onair-modes` and `onair-dsp` are
//! still empty. To integrate, change the bodies / aliases below to the real
//! crates and delete `src/fallback/`. Nothing else in the engine needs to change.

use onair_core::{Generator, ModeId, Receiver, Result, Source, SourceKind};

// SEAM: onair_source::open(kind, &make_generator)
pub fn open_source(kind: &SourceKind) -> Result<Box<dyn Source>> {
    crate::fallback::source::open(kind, &make_generator)
}

// SEAM: onair_modes::receiver(mode)
pub fn make_receiver(mode: ModeId) -> Box<dyn Receiver> {
    crate::fallback::rx::receiver(mode)
}

// SEAM: onair_modes::generator(mode)
pub fn make_generator(mode: ModeId) -> Box<dyn Generator> {
    crate::fallback::rx::generator(mode)
}

// SEAM: onair-dsp blocks. Interfaces the engine uses:
//   Spectrum::new(fft_size, rate, fps), size(), set_rate(rate), push(&[C]) -> bool (new frame), frame() -> &[f32] (dBFS, DC centred)
//   Mixer::new(shift_hz, rate), process(&mut [C])
//   Resampler::new(in_rate, out_rate), process(&[C], &mut Vec<C>)
//   AudioResampler::new(device_rate), process(&AudioBlock, &mut Vec<[f32; 2]>)
pub use crate::fallback::dsp::{AudioResampler, Mixer, Resampler, Spectrum};
