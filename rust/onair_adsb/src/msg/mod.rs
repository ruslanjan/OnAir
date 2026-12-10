// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Field extraction of a whole Mode S message (DF0 / 4 / 5 / 11 / 16 / 17 / 18 / 19 / 20 / 21) and of the ADS-B extended squitter: identification,
//! surface and airborne position, velocity, aircraft status, target state and operational status (DO-260B 2.2.3.2.*; the Riddle chapters).
use crate::altitude::{decode_ac13, decode_id13};
use crate::bits::get;
use crate::commb::{self, CommB};
use crate::crc::df_length;

mod extended;

use extended::decode_extended;

/// The decoded message. `repr(C)`: this is the C ABI struct (core/include/dect2/rs/adsb.h, `OnairAdsbMsg`); the fields keep the order and meaning of
/// the C++ `dect2::adsb::Msg`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct Msg {
    pub df: i32,
    pub nbits: i32,
    /// DF11 / 17 / 18 / 19: the AA field. Address / parity formats: set by the caller from the remainder.
    pub icao: u32,
    /// Capability (DF11, DF17) or control field (DF18).
    pub ca: i32,
    /// On the ground (flight status, surface position, capability).
    pub ground: bool,
    pub alert: bool,
    pub spi: bool,
    /// Flight status (DF4 / 5 / 20 / 21), -1 when none.
    pub fs: i32,
    /// Vertical status (DF0 / 16), -1 when none.
    pub vs: i32,
    /// Barometric altitude (DF0 / 4 / 16 / 20, TC 9-18), or GNSS height (TC 20-22).
    pub has_alt: bool,
    pub alt_ft: i32,
    pub alt_gnss: bool,
    /// DF5 / 21, TC 28.
    pub has_squawk: bool,
    pub squawk: i32,
    /// Extended squitter type code 1 - 31 (-1 none) and subtype.
    pub tc: i32,
    pub st: i32,
    /// TC 1 - 4: identification; the category set is 'A' to 'D'.
    pub has_ident: bool,
    pub callsign: [u8; 9],
    pub callsign_len: u8,
    pub cat_set: u8,
    pub cat_code: i32,
    /// TC 5-8, 9-18, 20-22.
    pub has_cpr: bool,
    pub cpr_odd: bool,
    pub surface: bool,
    pub cpr_lat: i32,
    pub cpr_lon: i32,
    /// Surface movement and track (TC 5-8).
    pub has_move: bool,
    pub move_kt: f64,
    pub has_track: bool,
    pub track_deg: f64,
    /// TC 19: speed kind 0 ground speed, 1 indicated airspeed, 2 true airspeed.
    pub has_vel: bool,
    pub speed_kt: f64,
    pub speed_kind: i32,
    /// Track for ground speed, magnetic heading for airspeed.
    pub has_heading: bool,
    pub heading_deg: f64,
    pub heading_is_track: bool,
    pub has_vrate: bool,
    pub vrate_fpm: i32,
    pub vrate_baro: bool,
    /// GNSS height minus barometric altitude.
    pub has_gnss_diff: bool,
    pub gnss_diff_ft: i32,
    /// TC 28: emergency state, 0 none, -1 not sent.
    pub emergency: i32,
    // TC 29 target state and status (subtype 1)
    pub has_sel_alt: bool,
    pub sel_alt_ft: i32,
    pub sel_alt_fms: bool,
    pub has_baro: bool,
    pub baro_mb: f64,
    pub has_sel_hdg: bool,
    pub sel_hdg_deg: f64,
    pub ts_nacp: i32,
    pub autopilot: bool,
    pub vnav: bool,
    pub alt_hold: bool,
    pub approach: bool,
    pub lnav: bool,
    pub ts_mode_valid: bool,
    // TC 31 operational status
    pub adsb_version: i32,
    pub nacp: i32,
    pub nic_supp_a: i32,
    pub sil: i32,
    pub gva: i32,
    pub nic_baro: i32,
    /// TC 19 velocity quality and intent change, TC 31 capability and operational mode: -1 unknown
    pub nacv: i32,
    pub cap_acas: i32,
    pub cap_1090in: i32,
    pub cap_uatin: i32,
    pub ra_active: i32,
    pub ident_on: i32,
    pub atc_svc: i32,
    pub length_code: i32,
    /// TC 28 subtype 2, the ACAS RA broadcast, in BDS 3,0 layout
    pub has_ra_bcast: bool,
    pub ra_ara: u32,
    pub ra_rac: u32,
    pub ra_term: bool,
    pub ra_mte: bool,
    pub ra_tti: i32,
    pub ra_threat: u32,
    /// DF20 / 21 Comm-B.
    pub commb: CommB,
}

impl Msg {
    /// An empty message (every "not sent" field at -1, like the C++ defaults).
    pub fn new() -> Msg {
        Msg {
            df: 0,
            nbits: 0,
            icao: 0,
            ca: 0,
            ground: false,
            alert: false,
            spi: false,
            fs: -1,
            vs: -1,
            has_alt: false,
            alt_ft: 0,
            alt_gnss: false,
            has_squawk: false,
            squawk: 0,
            tc: -1,
            st: -1,
            has_ident: false,
            callsign: [0; 9],
            callsign_len: 0,
            cat_set: 0,
            cat_code: 0,
            has_cpr: false,
            cpr_odd: false,
            surface: false,
            cpr_lat: 0,
            cpr_lon: 0,
            has_move: false,
            move_kt: 0.0,
            has_track: false,
            track_deg: 0.0,
            has_vel: false,
            speed_kt: 0.0,
            speed_kind: 0,
            has_heading: false,
            heading_deg: 0.0,
            heading_is_track: false,
            has_vrate: false,
            vrate_fpm: 0,
            vrate_baro: false,
            has_gnss_diff: false,
            gnss_diff_ft: 0,
            emergency: -1,
            has_sel_alt: false,
            sel_alt_ft: 0,
            sel_alt_fms: false,
            has_baro: false,
            baro_mb: 0.0,
            has_sel_hdg: false,
            sel_hdg_deg: 0.0,
            ts_nacp: -1,
            autopilot: false,
            vnav: false,
            alt_hold: false,
            approach: false,
            lnav: false,
            ts_mode_valid: false,
            adsb_version: -1,
            nacp: -1,
            nic_supp_a: -1,
            sil: -1,
            gva: -1,
            nic_baro: -1,
            nacv: -1,
            cap_acas: -1,
            cap_1090in: -1,
            cap_uatin: -1,
            ra_active: -1,
            ident_on: -1,
            atc_svc: -1,
            length_code: -1,
            has_ra_bcast: false,
            ra_ara: 0,
            ra_rac: 0,
            ra_term: false,
            ra_mte: false,
            ra_tti: 0,
            ra_threat: 0,
            commb: CommB::new(),
        }
    }
}

impl Default for Msg {
    fn default() -> Self {
        Msg::new()
    }
}

/// Movement field of a surface position (DO-260B surface position movement encoding; the ranges as printed in the Riddle, chapter Surface Position): the lower edge of the
/// range in kt, `None` for 0 (no information) and the reserved codes above 124.
pub fn movement_to_kt(c: u32) -> Option<f64> {
    if c == 0 || c > 124 {
        return None;
    }
    let c = c as f64;
    Some(if c == 1.0 {
        0.0
    } else if c <= 8.0 {
        0.125 * (c - 1.0)
    } else if c <= 12.0 {
        1.0 + 0.25 * (c - 9.0)
    } else if c <= 38.0 {
        2.0 + 0.5 * (c - 13.0)
    } else if c <= 93.0 {
        15.0 + (c - 39.0)
    } else if c <= 108.0 {
        70.0 + 2.0 * (c - 94.0)
    } else if c <= 123.0 {
        100.0 + 5.0 * (c - 109.0)
    } else {
        175.0
    })
}

/// Field extraction for a message whose length and DF are right (the caller has done the CRC and the address checks): `b` holds the `nbits` bits.
/// Returns false when the length does not fit the DF, or for the formats whose ME field is not decoded (DF18 with CA 4 or 7, DF19 with CA != 0 return
/// true with the header fields only, like the C++ original). The message is filled as far as it got.
pub fn decode(b: &[u8], nbits: i32) -> (bool, Msg) {
    let mut m = Msg::new();
    m.df = get(b, 1, 5) as i32;
    m.nbits = nbits;
    if df_length(m.df) != nbits {
        return (false, m);
    }
    match m.df {
        0 | 16 => {
            m.vs = get(b, 6, 1) as i32;
            m.ground = m.vs == 1;
            if let Some(a) = decode_ac13(get(b, 20, 13)) {
                m.has_alt = true;
                m.alt_ft = a;
            }
            // DF16 carries the ACAS coordination in MV: VDS 0x30 is the resolution advisory
            if m.df == 16 && b.len() >= 11 && b[4] == 0x30 {
                m.commb = commb::acas_ra(&b[4..11]);
            }
        }
        4 | 5 | 20 | 21 => {
            m.fs = get(b, 6, 3) as i32;
            m.ground = m.fs == 1 || m.fs == 3;
            m.alert = (2..=4).contains(&m.fs);
            m.spi = m.fs == 4 || m.fs == 5;
            if m.df == 4 || m.df == 20 {
                if let Some(a) = decode_ac13(get(b, 20, 13)) {
                    m.has_alt = true;
                    m.alt_ft = a;
                }
            } else {
                m.has_squawk = true;
                m.squawk = decode_id13(get(b, 20, 13));
            }
            if m.df >= 20 {
                let alt = if m.df == 20 && m.has_alt { m.alt_ft } else { commb::NO_ALTITUDE };
                m.commb = commb::infer(b.get(4..).unwrap_or(&[]), alt);
            }
        }
        11 => {
            m.ca = get(b, 6, 3) as i32;
            m.icao = get(b, 9, 24);
            m.ground = m.ca == 4;
        }
        17..=19 => {
            m.ca = get(b, 6, 3) as i32;
            m.icao = get(b, 9, 24);
            // DO-260B 2.2.3.2.6.1 / readsb: CF 3 is coarse TIS-B (its own ME layout, not the ADS-B one), CF 4 TIS-B management, CF 7 reserved: no ME decoding
            if m.df == 18 && (m.ca == 3 || m.ca == 4 || m.ca == 7) {
                return (true, m);
            }
            if m.df == 19 && m.ca != 0 {
                return (true, m); // military: only application field 0 has the extended squitter layout
            }
            decode_extended(b, &mut m);
        }
        _ => {}
    }
    (true, m)
}
