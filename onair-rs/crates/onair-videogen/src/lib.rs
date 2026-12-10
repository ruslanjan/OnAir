// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Digital video generator: a test picture or a still picture becomes an MPEG transport stream (MPEG-2 video,
//! MPEG-1 Layer II sound) in a `.ts` file or as a UDP or RTP stream, with an overlay of text and a logo. Also the
//! bitrate estimate of the settings and the DVB mode selector. Pure Rust, no FFmpeg. See README.md.

pub mod dvb_modes;
pub mod generator;
pub mod media;
pub mod mp2tone;
pub mod mpeg2;
pub mod mux;
pub mod output;
pub mod overlay;
pub mod overlay_draw;
pub mod params;
pub mod picture;
pub mod t2profile;

#[cfg(test)]
mod tests;
