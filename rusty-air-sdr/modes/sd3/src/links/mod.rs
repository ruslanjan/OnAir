// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The link tables of the SatDump tier 3 modes (port of core/src/sd3/sd3_links.cpp and sd3_links.inc). Every link is one line:
//! symbol rate, modulation, convolutional code, frame length, NRZ-M, randomiser, Reed-Solomon, sync word.
//!
//! Numbers from SatDump's resources/pipelines (https://github.com/SatDump/SatDump, GPL-3.0, Copyright Aang23 and contributors);
//! see THIRD_PARTY.md.

mod sband;
mod tables;

pub use sband::*;
pub use tables::*;

/// The modulation of a link.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mod {
    Bpsk,
    Qpsk,
    Oqpsk,
    /// Phase modulation with a residual carrier (the data in the quadrature part).
    Pm,
    /// FSK (or GMSK) through a frequency discriminator.
    Fsk,
}

/// One downlink.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Link {
    pub id: &'static str,
    pub name: &'static str,
    /// Downlink frequency, MHz (0: SatDump lists none).
    pub mhz: f64,
    pub sym: f64,
    /// Root raised cosine roll-off.
    pub rrc: f64,
    pub md: Mod,
    /// K = 7 r = 1/2 convolutional code.
    pub conv: bool,
    /// Frame length with the sync word, bits.
    pub frame_bits: usize,
    pub nrzm: bool,
    /// CCSDS randomiser.
    pub derand: bool,
    /// The randomiser is undone after Reed-Solomon (the check symbols cover the randomised data).
    pub derand_after_rs: bool,
    /// Reed-Solomon symbols in the dual basis.
    pub dual: bool,
    /// Reed-Solomon interleave depth (0: no Reed-Solomon).
    pub rs_i: usize,
    /// 223 (E = 16) or 239 (E = 8).
    pub rs_type: usize,
    pub sync: u32,
    pub iq_swap: bool,
}

impl Link {
    /// Bytes of a frame with its sync word.
    pub fn frame_bytes(&self) -> usize {
        self.frame_bits.div_ceil(8)
    }
}

#[allow(clippy::too_many_arguments)]
const fn l(
    id: &'static str,
    name: &'static str,
    mhz: f64,
    sym: f64,
    rrc: f64,
    md: Mod,
    conv: bool,
    frame_bits: usize,
    nrzm: bool,
    derand: bool,
    derand_after_rs: bool,
    dual: bool,
    rs_i: usize,
    rs_type: usize,
    sync: u32,
    iq_swap: bool,
) -> Link {
    Link {
        id,
        name,
        mhz,
        sym,
        rrc,
        md,
        conv,
        frame_bits,
        nrzm,
        derand,
        derand_after_rs,
        dual,
        rs_i,
        rs_type,
        sync,
        iq_swap,
    }
}

pub const ASM: u32 = 0x1ACF_FC1D;

/// Sync word of the GOES-N CDA PM link.
pub const CDA_N_SYNC: u32 = 0xFAF3_201C;

/// Sync word of the GOES-N MDL frames.
pub const MDL_SYNC: u32 = 0x0BEB_CC80;

/// Sync word of the Geoscan frames.
pub const GEOSCAN_SYNC: u32 = 0x930B_51DE;

/// Sync word of the Spino frames.
pub const SPINO_SYNC: u32 = 0x2EFC_9827;

/// The profiles: one per mode of the C++ mode list.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Profile {
    Grb,
    Gvar,
    Cda,
    Mdl,
    Uhrit,
    Cdas,
    Sband,
    Geoscan,
    Lucky7,
    Spino,
    Erminaz,
}

impl Profile {
    pub fn links(self) -> &'static [Link] {
        match self {
            Profile::Grb => GRB,
            Profile::Gvar => GVAR,
            Profile::Cda => CDA,
            Profile::Mdl => MDL,
            Profile::Uhrit => UHRIT,
            Profile::Cdas => CDAS,
            Profile::Sband => SBAND,
            Profile::Geoscan => GEOSCAN,
            Profile::Lucky7 => LUCKY7,
            Profile::Spino => SPINO,
            Profile::Erminaz => ERMINAZ,
        }
    }
    /// The link at `i` (the first when out of range).
    pub fn link(self, i: usize) -> Link {
        let t = self.links();
        t.get(i).copied().unwrap_or(t[0])
    }
    /// The UHF cubesats: bursts with noise between them.
    pub fn cubesat(self) -> bool {
        matches!(
            self,
            Profile::Geoscan | Profile::Lucky7 | Profile::Spino | Profile::Erminaz
        )
    }
}

/// The link of the table closest to `mhz` (within 1 MHz).
pub fn link_for_frequency(p: Profile, mhz: f64) -> Option<usize> {
    let mut best = None;
    let mut bd = 1.0;
    for (i, l) in p.links().iter().enumerate() {
        if l.mhz <= 0.0 {
            continue;
        }
        let d = (l.mhz - mhz).abs();
        if d <= bd {
            bd = d;
            best = Some(i);
        }
    }
    best
}
