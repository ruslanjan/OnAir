// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The links (port of core/src/xband/xband_proto.cpp's table and xband_tel.h): one profile per mode-list row.
// Link parameters from SatDump's pipelines (https://github.com/SatDump/SatDump, GPL-3.0, Copyright Aang23
// and contributors), as the C++ has them.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mod {
    Bpsk,
    Qpsk,
    Oqpsk,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fec {
    None,
    /// K = 7, r = 1/2 (171, 133 octal), the second output inverted (CCSDS).
    Conv,
    /// LDPC 7/8 on the air: not decoded from IQ (the test signal sends the CADUs uncoded).
    Ldpc,
    /// CCSDS turbo code on the air: not decoded from IQ (the test signal sends the CADUs uncoded).
    Turbo,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Profile {
    Npp,
    Jpss2,
    AquaAura,
    Terra,
    MetopDump,
    MetopSg,
    LandsatX,
    LandsatS,
    ProbaS,
    ProbaVX,
    GcomW1,
    GcomC1,
    Stereo,
    Oceansat2,
    Oceansat3,
    SaralL,
    Oceansat3X,
    SaralX,
    Kanopus,
    Dmsp,
}

pub const ALL: [Profile; 20] = [
    Profile::Npp,
    Profile::Jpss2,
    Profile::AquaAura,
    Profile::Terra,
    Profile::MetopDump,
    Profile::MetopSg,
    Profile::LandsatX,
    Profile::LandsatS,
    Profile::ProbaS,
    Profile::ProbaVX,
    Profile::GcomW1,
    Profile::GcomC1,
    Profile::Stereo,
    Profile::Oceansat2,
    Profile::Oceansat3,
    Profile::SaralL,
    Profile::Oceansat3X,
    Profile::SaralX,
    Profile::Kanopus,
    Profile::Dmsp,
];

/// The parameters of one link.
#[derive(Clone, Copy, Debug)]
pub struct Link {
    pub id: &'static str,
    pub name: &'static str,
    pub mhz: f64,
    /// The receiver's input rate (what the C++ asks the radio for).
    pub sample_rate: f64,
    /// Below this the C++ refused to run; kept for the description.
    pub min_rate: f64,
    pub symbol_rate: f64,
    pub alpha: f64,
    pub md: Mod,
    pub fec: Fec,
    /// With the 4-byte sync word; 0: not a CADU link (the profile has its own deframer).
    pub cadu: usize,
    /// Reed-Solomon interleave; 0: none.
    pub rs_i: usize,
    /// 16: (255,223), 8: (255,239).
    pub rs_e: usize,
    /// Shortening (virtual fill bytes).
    pub rs_fill: usize,
    /// Bit-level NRZ-M after the convolutional decoder (or on the bits of an uncoded link).
    pub nrzm: bool,
    /// NRZ-M per rail on the symbols (Aqua).
    pub rail_diff: bool,
    pub derand: bool,
    /// First randomised byte of the CADU (the sync word counted).
    pub derand_from: usize,
    pub derand_after_rs: bool,
    /// The frame bytes are inverted (MetOp dump).
    pub invert: bool,
    /// The two code bits of a pair are swapped (SatDump's bpsk_90).
    pub swap_pairs: bool,
    /// Data bytes of an M_PDU zone; 0: no space packets.
    pub mpdu: usize,
    pub insert_zone: usize,
    /// CCSDS TM transfer frames, not AOS (Proba).
    pub tm_frames: bool,
    pub instruments: &'static str,
    pub needs: &'static str,
}

pub(super) const DISH8: &str = "Needs a tracking X-band dish (1.2 m or more), a down-converter to L-band and a very fast radio";

pub(super) const DISH2: &str = "Needs a tracking S-band dish";

pub(super) const DISH1: &str = "Needs a tracking L-band dish";

#[allow(clippy::too_many_arguments)]
pub(super) const fn l(
    id: &'static str,
    name: &'static str,
    mhz: f64,
    sample_rate: f64,
    min_rate: f64,
    symbol_rate: f64,
    alpha: f64,
    md: Mod,
    fec: Fec,
    cadu: usize,
    rs: (usize, usize, usize),
    nrzm: bool,
    rail_diff: bool,
    derand: (bool, usize, bool),
    invert: bool,
    swap_pairs: bool,
    mpdu: usize,
    insert_zone: usize,
    tm_frames: bool,
    instruments: &'static str,
    needs: &'static str,
) -> Link {
    Link {
        id,
        name,
        mhz,
        sample_rate,
        min_rate,
        symbol_rate,
        alpha,
        md,
        fec,
        cadu,
        rs_i: rs.0,
        rs_e: rs.1,
        rs_fill: rs.2,
        nrzm,
        rail_diff,
        derand: derand.0,
        derand_from: derand.1,
        derand_after_rs: derand.2,
        invert,
        swap_pairs,
        mpdu,
        insert_zone,
        tm_frames,
        instruments,
        needs,
    }
}
