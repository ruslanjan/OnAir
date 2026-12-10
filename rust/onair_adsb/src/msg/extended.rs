// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The extended squitter (DF17 / DF18 ME field): identification, surface and airborne position, velocity, status and operational status.

use super::{movement_to_kt, Msg};
use crate::altitude::{char_from_6bit, decode_alt12, decode_id13};
use crate::bits::get;
use crate::commb::{self};
use crate::math::{atan2, sqrt};

/// Airborne velocity, TC 19 (DO-260B 2.2.3.2.6). ME bits (message bit 32 + n): 9 IC, 10 resv, 11-13 NAC, 14 Sew / SH, 15-24 Vew / heading, 25 Sns /
/// airspeed type, 26-35 Vns / airspeed, 36 vertical source, 37 Svr, 38-46 Vr, 49 Sdif, 50-56 Dif.
fn decode_velocity(b: &[u8], m: &mut Msg) {
    let st = m.st;
    if !(1..=4).contains(&st) {
        return;
    }
    if st <= 2 {
        let vew = get(b, 32 + 15, 10);
        let vns = get(b, 32 + 26, 10);
        if vew == 0 || vns == 0 {
            return;
        }
        let mul = if st == 2 { 4.0 } else { 1.0 };
        let ve = (vew - 1) as f64 * mul * if get(b, 32 + 14, 1) != 0 { -1.0 } else { 1.0 }; // 1 = towards the west
        let vn = (vns - 1) as f64 * mul * if get(b, 32 + 25, 1) != 0 { -1.0 } else { 1.0 }; // 1 = towards the south
        m.has_vel = true;
        m.speed_kt = sqrt(ve * ve + vn * vn);
        m.speed_kind = 0;
        m.has_heading = true;
        m.heading_is_track = true;
        let mut h = atan2(ve, vn) * 180.0 / core::f64::consts::PI;
        if h < 0.0 {
            h += 360.0;
        }
        m.heading_deg = h;
    } else {
        if get(b, 32 + 14, 1) != 0 {
            m.has_heading = true;
            m.heading_is_track = false;
            m.heading_deg = get(b, 32 + 15, 10) as f64 * 360.0 / 1024.0;
        }
        let air = get(b, 32 + 26, 10);
        if air != 0 {
            m.has_vel = true;
            m.speed_kt = (air - 1) as f64 * if st == 4 { 4.0 } else { 1.0 };
            m.speed_kind = if get(b, 32 + 25, 1) != 0 { 2 } else { 1 };
        }
    }
    let vr = get(b, 32 + 38, 9);
    if vr != 0 {
        m.has_vrate = true;
        m.vrate_fpm = (vr as i32 - 1) * 64 * if get(b, 32 + 37, 1) != 0 { -1 } else { 1 };
        m.vrate_baro = get(b, 32 + 36, 1) != 0;
    }
    let dif = get(b, 32 + 50, 7);
    if dif != 0 {
        m.has_gnss_diff = true;
        m.gnss_diff_ft = (dif as i32 - 1) * 25 * if get(b, 32 + 49, 1) != 0 { -1 } else { 1 };
        // 1 = GNSS height below barometric altitude
    }
}

/// The ME field of DF17 / 18 / 19 (message bits 33 - 88).
pub(super) fn decode_extended(b: &[u8], m: &mut Msg) {
    m.tc = get(b, 33, 5) as i32;
    let tc = m.tc;
    if (1..=4).contains(&tc) {
        m.cat_set = b'A' + (4 - tc) as u8;
        m.cat_code = get(b, 38, 3) as i32;
        let mut cs = [b' '; 8];
        for (i, c) in cs.iter_mut().enumerate() {
            let ch = char_from_6bit(get(b, 41 + 6 * i as i32, 6));
            *c = if ch == b'#' { b' ' } else { ch };
        }
        let mut n = 8;
        while n > 0 && cs[n - 1] == b' ' {
            n -= 1;
        }
        m.has_ident = true;
        m.callsign[..n].copy_from_slice(&cs[..n]);
        m.callsign_len = n as u8;
    } else if (5..=8).contains(&tc) {
        m.surface = true;
        m.ground = true;
        if let Some(kt) = movement_to_kt(get(b, 38, 7)) {
            m.has_move = true;
            m.move_kt = kt;
        }
        if get(b, 45, 1) != 0 {
            m.has_track = true;
            m.track_deg = get(b, 46, 7) as f64 * 360.0 / 128.0;
        }
        m.has_cpr = true;
        m.cpr_odd = get(b, 54, 1) != 0;
        m.cpr_lat = get(b, 55, 17) as i32;
        m.cpr_lon = get(b, 72, 17) as i32;
    } else if (9..=18).contains(&tc) || (20..=22).contains(&tc) {
        // The altitude field of TC 20-22 is GNSS height. readsb (and dump1090) decode it like the barometric altitude, 25 ft steps with the Q bit; the
        // Riddle says metres, which cannot be right for a 12 bit field (4095 m = 13435 ft). Not checked against DO-260B: see docs/modes/adsb.md.
        if let Some(a) = decode_alt12(get(b, 41, 12)) {
            m.has_alt = true;
            m.alt_ft = a;
            m.alt_gnss = tc >= 20;
        }
        let ss = get(b, 38, 2);
        if ss == 1 || ss == 2 {
            m.alert = true;
        }
        if ss == 3 {
            m.spi = true;
        }
        m.has_cpr = true;
        m.cpr_odd = get(b, 54, 1) != 0;
        m.cpr_lat = get(b, 55, 17) as i32;
        m.cpr_lon = get(b, 72, 17) as i32;
    } else if tc == 0 {
        // no position information: the altitude field may still be filled
        if let Some(a) = decode_alt12(get(b, 41, 12)) {
            m.has_alt = true;
            m.alt_ft = a;
        }
    } else if tc == 19 {
        m.st = get(b, 38, 3) as i32;
        m.nacv = get(b, 43, 3) as i32; // ME 11-13
        decode_velocity(b, m);
    } else if tc == 28 {
        m.st = get(b, 38, 3) as i32;
        if m.st == 2 {
            // ACAS RA broadcast, DO-260B: ME 9-56 carry the BDS 3,0 fields
            m.has_ra_bcast = true;
            m.ra_ara = get(b, 41, 14);
            m.ra_rac = get(b, 55, 4);
            m.ra_term = get(b, 59, 1) != 0;
            m.ra_mte = get(b, 60, 1) != 0;
            m.ra_tti = get(b, 61, 2) as i32;
            if m.ra_tti == 1 {
                m.ra_threat = get(b, 63, 24);
            }
        }
        if m.st == 1 {
            m.emergency = get(b, 41, 3) as i32;
            let id = get(b, 44, 13);
            if id != 0 {
                m.has_squawk = true;
                m.squawk = decode_id13(id);
            }
        } else if m.st == 2 && b.len() >= 11 {
            m.commb = commb::acas_ra(&b[4..11]); // the extended squitter form of the advisory
        }
    } else if tc == 29 {
        m.st = get(b, 38, 2) as i32;
        if m.st == 1 {
            // DO-260B target state and status; field positions as in readsb mode_s.c (decodeESTargetState), not read from the standard
            m.sel_alt_fms = get(b, 41, 1) != 0;
            let sa = get(b, 42, 11);
            if sa != 0 {
                m.has_sel_alt = true;
                m.sel_alt_ft = (sa as i32 - 1) * 32;
            }
            let bp = get(b, 53, 9);
            if bp != 0 {
                m.has_baro = true;
                m.baro_mb = 800.0 + (bp as i32 - 1) as f64 * 0.8;
            }
            if get(b, 62, 1) != 0 {
                m.has_sel_hdg = true;
                let mut h = get(b, 63, 9) as i32;
                if h >= 256 {
                    h -= 512;
                }
                let mut d = h as f64 * 180.0 / 256.0;
                if d < 0.0 {
                    d += 360.0;
                }
                m.sel_hdg_deg = d;
            }
            m.ts_nacp = get(b, 72, 4) as i32;
            if get(b, 79, 1) != 0 {
                m.ts_mode_valid = true;
                m.autopilot = get(b, 80, 1) != 0;
                m.vnav = get(b, 81, 1) != 0;
                m.alt_hold = get(b, 82, 1) != 0;
                m.approach = get(b, 84, 1) != 0;
                m.lnav = get(b, 86, 1) != 0;
            }
        }
    } else if tc == 31 {
        m.st = get(b, 38, 3) as i32;
        if m.st == 0 || m.st == 1 {
            let ver = get(b, 73, 3) as i32;
            m.adsb_version = ver;
            // capability class needs ME 9-10 = 0 and the operational mode ME 25-26 = 0 (readsb, DO-260B)
            if get(b, 41, 2) == 0 {
                if m.st == 0 {
                    match ver {
                        0 => m.cap_acas = 1 - get(b, 44, 1) as i32, // inverted
                        1 => m.cap_acas = 1 - get(b, 43, 1) as i32, // inverted
                        _ => {
                            m.cap_acas = get(b, 43, 1) as i32;
                            m.cap_1090in = get(b, 44, 1) as i32;
                            m.cap_uatin = get(b, 51, 1) as i32;
                        }
                    }
                } else {
                    if ver >= 2 {
                        m.cap_1090in = get(b, 44, 1) as i32;
                        m.cap_uatin = get(b, 48, 1) as i32;
                        m.nacv = get(b, 49, 3) as i32;
                    }
                    m.length_code = get(b, 53, 4) as i32;
                }
            }
            if get(b, 57, 2) == 0 {
                m.ra_active = get(b, 59, 1) as i32;
                m.ident_on = get(b, 60, 1) as i32;
                m.atc_svc = get(b, 61, 1) as i32;
            }
            if ver >= 1 {
                // NIC supplement-A, NACp, SIL: bits 76, 77-80, 83-84 (version 1 and 2)
                m.nic_supp_a = get(b, 76, 1) as i32;
                m.nacp = get(b, 77, 4) as i32;
                m.sil = get(b, 83, 2) as i32;
                if m.st == 0 {
                    m.nic_baro = get(b, 85, 1) as i32;
                    if ver >= 2 {
                        m.gva = get(b, 81, 2) as i32;
                    }
                }
            }
        }
    }
}
