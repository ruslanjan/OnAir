// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The record of a decoded Comm-B message: one field for each value of the BDS registers that the decoder reads.

/// "No altitude" marker for the reply altitude (the weather registers are only taken with an altitude).
pub const NO_ALTITUDE: i32 = -100000;

/// What the inference found. `repr(C)`: this is the C ABI struct (core/include/dect2/rs/adsb.h, `OnairAdsbCommB`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct CommB {
    /// 0x10, 0x17, 0x20, 0x30, 0x40, 0x44, 0x45, 0x50, 0x60, or 0 when the field is not one of them (or fits more than one).
    pub bds: i32,
    /// 2,0: the aircraft identification (trailing spaces removed).
    pub callsign: [u8; 9],
    pub callsign_len: u8,
    // 4,0 selected vertical intention
    pub has_sel_alt: bool,
    pub sel_alt_mcp_ft: i32,
    pub has_sel_alt_fms: bool,
    pub sel_alt_fms_ft: i32,
    pub has_baro: bool,
    pub baro_mb: f64,
    // 5,0 track and turn report
    pub has_roll: bool,
    pub roll_deg: f64,
    pub has_track: bool,
    pub track_deg: f64,
    pub has_gs: bool,
    pub gs_kt: i32,
    pub has_track_rate: bool,
    pub track_rate_dps: f64,
    pub has_tas: bool,
    pub tas_kt: i32,
    // 6,0 heading and speed report
    pub has_heading: bool,
    pub heading_deg: f64,
    pub has_ias: bool,
    pub ias_kt: i32,
    pub has_mach: bool,
    pub mach: f64,
    pub has_baro_rate: bool,
    pub baro_rate_fpm: i32,
    pub has_inertial_rate: bool,
    pub inertial_rate_fpm: i32,
    /// 1,0 data link capability: Mode S subnetwork version, ACAS operating, the continuation flag.
    pub subnet_version: i32,
    pub acas_operating: bool,
    pub continuation: bool,
    /// 1,7: 24 bits, bit 23 (first transmitted) = 0,5 ... bit 0 = 6,0 (Annex 10 IV table A-2-23).
    pub gicb_mask: u32,
    // 3,0 ACAS resolution advisory
    pub ara: u32,
    pub rac: u32,
    pub ra_terminated: bool,
    pub multiple_threats: bool,
    pub tti: i32,
    /// Valid when `tti` is 1.
    pub threat_icao: u32,
    // 4,4 meteorological routine report, 4,5 meteorological hazard report
    /// 4,4 figure of merit / source 0 - 4.
    pub fom: i32,
    pub has_wind: bool,
    pub wind_kt: i32,
    pub wind_dir_deg: f64,
    pub has_sat: bool,
    pub sat_c: f64,
    pub has_pressure: bool,
    pub pressure_hpa: i32,
    pub has_humidity: bool,
    pub humidity_pct: f64,
    /// 4,4 and 4,5: 0 nil, 1 light, 2 moderate, 3 severe (-1 not sent).
    pub turbulence: i32,
    /// 4,5 hazard levels 0 - 3 (-1 not sent).
    pub wind_shear: i32,
    pub microburst: i32,
    pub icing: i32,
    pub wake_vortex: i32,
    pub has_radio_height: bool,
    pub radio_height_ft: i32,
}

impl CommB {
    /// Nothing found (bds 0), with the "not sent" markers at -1 like the C++ defaults.
    pub fn new() -> CommB {
        CommB {
            bds: 0,
            callsign: [0; 9],
            callsign_len: 0,
            has_sel_alt: false,
            sel_alt_mcp_ft: 0,
            has_sel_alt_fms: false,
            sel_alt_fms_ft: 0,
            has_baro: false,
            baro_mb: 0.0,
            has_roll: false,
            roll_deg: 0.0,
            has_track: false,
            track_deg: 0.0,
            has_gs: false,
            gs_kt: 0,
            has_track_rate: false,
            track_rate_dps: 0.0,
            has_tas: false,
            tas_kt: 0,
            has_heading: false,
            heading_deg: 0.0,
            has_ias: false,
            ias_kt: 0,
            has_mach: false,
            mach: 0.0,
            has_baro_rate: false,
            baro_rate_fpm: 0,
            has_inertial_rate: false,
            inertial_rate_fpm: 0,
            subnet_version: -1,
            acas_operating: false,
            continuation: false,
            gicb_mask: 0,
            ara: 0,
            rac: 0,
            ra_terminated: false,
            multiple_threats: false,
            tti: 0,
            threat_icao: 0,
            fom: -1,
            has_wind: false,
            wind_kt: 0,
            wind_dir_deg: 0.0,
            has_sat: false,
            sat_c: 0.0,
            has_pressure: false,
            pressure_hpa: 0,
            has_humidity: false,
            humidity_pct: 0.0,
            turbulence: -1,
            wind_shear: -1,
            microburst: -1,
            icing: -1,
            wake_vortex: -1,
            has_radio_height: false,
            radio_height_ft: 0,
        }
    }
}

impl Default for CommB {
    fn default() -> Self {
        CommB::new()
    }
}
