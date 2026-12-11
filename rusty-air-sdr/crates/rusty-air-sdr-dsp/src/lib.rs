// SPDX-License-Identifier: GPL-3.0-or-later
//! DSP blocks of RustyAirSDR.
//!
//! One module per area. Every block is streaming (keeps its state across
//! blocks), never panics on any input (empty, NaN, huge blocks) and resets
//! its state when a non-finite value would poison it.
//!
//! Conventions:
//! * Normalised frequencies are in cycles per sample (0 ..= 0.5).
//! * `process(&mut self, input, out: &mut Vec<_>)` **clears** `out` and fills it.
//!   Reuse the same `Vec` from block to block: no allocation in steady state.
//! * `process_in_place(&mut self, buf)` exists where the output has the
//!   same length as the input.
//! * Generic blocks take any [`util::Sample`]: `f32` or [`Complex32`].
//!
//! | Module | Contents |
//! |---|---|
//! | [`spectrum`] | windowed FFT power spectrum (dBFS, DC in the middle) |
//! | [`zoom`] | spectrum of a size that follows the zoom of the plot |
//! | [`fir`] | low-pass / band-pass design, FIR filters, FIR decimator |
//! | [`resample`] | arbitrary-ratio resampler (complex and audio) |
//! | [`nco`] | oscillator and frequency shifter |
//! | [`channel`] | frequency shift and rate change in one block (the engine's channel) |
//! | [`condition`] | first pass over a source block: finite samples, peak, DC removal |
//! | [`demod`] | FM, AM, SSB demodulators, de-emphasis, DC blocker, AGC, squelch |
//! | [`pll`] | phase-locked loop (pilot, carrier) |
//! | [`goertzel`] | single-tone detector |
//! | [`clock`] | Gardner symbol timing recovery |
//! | [`biquad`] | RBJ cookbook biquads |
//! | [`util`] | power / dB helpers, the `Sample` trait |
//! | [`cleanup`] | audio clean-up chain for listening (noise reduction, notch, leveller ...) |

pub mod biquad;
pub mod channel;
pub mod cleanup;
pub mod clock;
pub mod condition;
pub mod demod;
pub mod fir;
pub mod fixed_fft;
pub mod goertzel;
pub mod iq_balance;
pub mod nco;
pub mod noise;
pub mod pll;
pub mod resample;
pub mod scfront;
pub mod spectrum;
pub mod station;
pub mod util;
pub mod zoom;

pub use rusty_air_sdr_core::Complex32;

pub use biquad::Biquad;
pub use channel::Channelizer;
pub use cleanup::{
    AudioProfile, CleanupBank, CleanupChain, CleanupChoice, CleanupSettings, CleanupStats,
};
pub use clock::ClockRecovery;
pub use condition::condition;
pub use demod::{Agc, AmDemod, DcBlocker, Deemphasis, FmDemod, Sideband, Squelch, SsbDemod};
pub use fir::{ComplexFir, ComplexTapFir, Fir, FirDecimator, RealFir, Window};
pub use goertzel::Goertzel;
pub use iq_balance::IqBalance;
pub use nco::{Mixer, Nco};
pub use pll::Pll;
pub use resample::{AudioResampler, Resampler};
pub use spectrum::Spectrum;
pub use station::StationFinder;
pub use util::Sample;
pub use zoom::ZoomSpectrum;
