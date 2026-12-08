// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The links (port of core/src/xband/xband_proto.cpp's table and xband_tel.h): one profile per mode-list row.
//! Link parameters from SatDump's pipelines (https://github.com/SatDump/SatDump, GPL-3.0, Copyright Aang23
//! and contributors), as the C++ has them.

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

const DISH8: &str = "Needs a tracking X-band dish (1.2 m or more), a down-converter to L-band and a very fast radio";
const DISH2: &str = "Needs a tracking S-band dish";
const DISH1: &str = "Needs a tracking L-band dish";

#[allow(clippy::too_many_arguments)]
const fn l(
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

use Fec as F;
use Mod as M;

pub const LINKS: [Link; 20] = [
    l("jpss_hrd_npp_noaa_20", "JPSS HRD (NPP, NOAA-20)", 7812.0, 25e6, 18e6, 15e6, 0.5, M::Qpsk, F::Conv, 1024, (4, 16, 0), true, false, (true, 4, false), false, false, 884, 0, false, "VIIRS, ATMS", DISH8),
    l("jpss_hrd_noaa_21", "JPSS HRD (NOAA-21)", 7812.0, 40e6, 32e6, 25e6, 0.5, M::Oqpsk, F::Conv, 1279, (5, 16, 0), true, false, (true, 4, false), false, false, 1094, 9, false, "VIIRS, ATMS", DISH8),
    l("eos_db_aqua_aura", "EOS DB (Aqua, Aura)", 8160.0, 15e6, 10e6, 7.5e6, 0.5, M::Oqpsk, F::None, 1024, (4, 16, 0), false, true, (true, 4, false), false, false, 884, 0, false, "MODIS", DISH8),
    l("eos_db_terra", "EOS DB (Terra)", 8212.5, 45e6, 30e6, 13.125e6, 0.5, M::Bpsk, F::Conv, 1024, (4, 16, 0), true, false, (true, 10, true), false, true, 884, 0, false, "MODIS", DISH8),
    l("metop_x_band_dump", "MetOp X-band dump", 7800.0, 45e6, 40e6, 35e6, 0.5, M::Qpsk, F::None, 1024, (4, 16, 0), false, false, (true, 4, false), true, false, 882, 2, false, "AVHRR", DISH8),
    l("metop_sg_ddb", "MetOp-SG DDB", 7825.0, 140e6, 105e6, 93.3e6, 0.5, M::Qpsk, F::Conv, 1024, (4, 16, 0), false, false, (true, 4, true), false, false, 884, 0, false, "METimage", DISH8),
    l("landsat_8_9_x_band", "Landsat 8/9 X-band", 8200.5, 300e6, 240e6, 220.4e6, 0.5, M::Oqpsk, F::Ldpc, 1034, (0, 0, 0), false, false, (false, 4, false), false, false, 1022, 0, false, "TIRS (from .cadu files; no LDPC decoding of IQ)", DISH8),
    l("landsat_8_9_s_band", "Landsat 8/9 S-band", 2200.0, 6e6, 2e6, 1.067e6, 0.5, M::Oqpsk, F::Conv, 1279, (5, 16, 0), true, false, (true, 4, false), false, false, 0, 0, false, "frames only", DISH2),
    l("proba_s_band_dump", "Proba S-band dump", 2235.0, 4e6, 3e6, 2e6, 0.5, M::Bpsk, F::Conv, 1279, (5, 16, 0), false, false, (true, 4, true), false, false, 1103, 0, true, "Proba-V VEGETATION", DISH2),
    l("proba_v_x_band_dump", "Proba-V X-band dump", 8300.0, 45e6, 38e6, 35e6, 0.5, M::Oqpsk, F::Conv, 1279, (5, 16, 0), false, false, (true, 4, false), false, false, 1103, 0, true, "VEGETATION", DISH8),
    l("gcom_w1", "GCOM-W1", 8245.0, 20e6, 13e6, 10e6, 0.5, M::Oqpsk, F::Conv, 1264, (5, 8, 3), true, false, (true, 4, false), false, false, 1092, 0, false, "AMSR2", DISH8),
    l("gcom_c1", "GCOM-C1", 8200.0, 90e6, 75e6, 69.416e6, 0.5, M::Oqpsk, F::None, 1264, (0, 0, 0), true, false, (true, 4, false), false, false, 0, 0, false, "frames only", DISH8),
    l("stereo_high_rate", "STEREO high rate", 8443.52, 3e6, 2e6, 1.44e6, 0.35, M::Bpsk, F::Turbo, 1119, (0, 0, 0), false, false, (false, 4, false), false, false, 0, 0, false, "frames only from .cadu files (no turbo decoding, no ICER images)", "Needs a large tracking X-band dish (STEREO is in deep space, about 18 m and up)"),
    l("oceansat_2_db", "Oceansat-2 DB", 8200.0, 35e6, 28e6, 21.226e6, 0.5, M::Qpsk, F::None, 0, (0, 0, 0), false, false, (false, 0, false), false, false, 0, 0, false, "OCM", DISH8),
    l("oceansat_3_l_band", "Oceansat-3 L-band", 1703.0, 3e6, 1.5e6, 1e6, 0.5, M::Qpsk, F::Conv, 1024, (4, 16, 0), true, false, (true, 4, false), false, false, 0, 0, false, "frames only", DISH1),
    l("saral_l_band", "Saral L-band", 1698.4, 3e6, 0.6e6, 0.4e6, 0.5, M::Qpsk, F::Conv, 1024, (4, 16, 0), true, false, (true, 4, false), false, false, 0, 0, false, "frames only", DISH1),
    l("oceansat_3_x_band_dump", "Oceansat-3 X-band dump", 8200.0, 120e6, 90e6, 80e6, 0.35, M::Qpsk, F::None, 2044, (8, 8, 0), false, false, (true, 4, false), false, false, 0, 0, false, "frames only", DISH8),
    l("saral_x_band_dump", "Saral X-band dump", 8200.0, 25e6, 20e6, 16e6, 0.5, M::Qpsk, F::Conv, 1279, (5, 16, 0), false, false, (true, 4, false), false, false, 0, 0, false, "frames only", DISH8),
    l("kanopus_v", "Kanopus-V", 8200.0, 90e6, 72e6, 61.44e6, 0.25, M::Qpsk, F::None, 0, (0, 0, 0), false, false, (false, 0, false), false, false, 0, 0, false, "PSS, MSS", DISH8),
    l("dmsp_rtd", "DMSP RTD", 2252.5, 2e6, 1.5e6, 1.024e6, 0.5, M::Bpsk, F::None, 0, (0, 0, 0), false, false, (false, 0, false), false, false, 0, 0, false, "OLS", DISH2),
];

impl Profile {
    pub fn link(self) -> &'static Link {
        &LINKS[self as usize]
    }
    pub fn from_id(id: &str) -> Option<Profile> {
        ALL.iter().copied().find(|p| p.link().id == id)
    }
    /// The spacecraft id and virtual channel of the test signal's frames.
    pub fn test_scid_vcid(self) -> (u32, u32) {
        use Profile::*;
        let scid = match self {
            Npp => 159,
            Jpss2 => 177,
            AquaAura => 154,
            Terra => 42,
            MetopDump => 11,
            MetopSg => 3,
            _ => 1,
        };
        let vcid = match self {
            Npp | Jpss2 => 16,
            AquaAura => 30,
            Terra => 42,
            MetopDump => 9,
            GcomW1 => 17,
            LandsatX => 5,
            MetopSg => 16,
            ProbaS => 4,
            _ => 0,
        };
        (scid, vcid)
    }
    /// The virtual channel whose packets carry the instrument.
    pub fn wanted_vcid(self, vcid: u32) -> bool {
        use Profile::*;
        match self {
            Npp | Jpss2 | MetopSg => vcid == 16,
            AquaAura => vcid == 30,
            Terra => vcid == 42,
            MetopDump => vcid == 9,
            GcomW1 => vcid == 17,
            LandsatX => vcid == 5,
            ProbaS => vcid == 4,
            _ => false,
        }
    }
    /// The satellite of a spacecraft id, where the link tells them apart.
    pub fn sat_name(self, scid: u32) -> Option<&'static str> {
        use Profile::*;
        match (self, scid) {
            (Npp | Jpss2, 157) => Some("Suomi NPP"),
            (Npp | Jpss2, 159) => Some("NOAA-20"),
            (Npp | Jpss2, 177) => Some("NOAA-21"),
            (AquaAura, 154) => Some("Aqua"),
            (AquaAura, 204) => Some("Aura"),
            (Terra, 42) => Some("Terra"),
            (MetopDump, 12) => Some("MetOp-A"),
            (MetopDump, 11) => Some("MetOp-B"),
            (MetopDump, 13) => Some("MetOp-C"),
            (MetopSg, 3) => Some("MetOp-SG A1"),
            (MetopSg, 0x42) => Some("MetOp-SG B1"),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_is_consistent() {
        for (i, p) in ALL.iter().enumerate() {
            assert_eq!(*p as usize, i);
            let l = p.link();
            assert_eq!(Profile::from_id(l.id), Some(*p));
            if l.cadu > 0 && l.rs_i > 0 {
                assert_eq!(4 + l.rs_i * (255 - l.rs_fill), l.cadu, "{}", l.name);
            }
            if l.mpdu > 0 {
                let data = l.cadu - 4 - l.rs_i * 2 * l.rs_e;
                let head = if l.tm_frames { 6 } else { 8 + l.insert_zone };
                assert!(head + l.mpdu <= data, "{}", l.name);
            }
            assert!(l.sample_rate > l.symbol_rate);
        }
    }
}
