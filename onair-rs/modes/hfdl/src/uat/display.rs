// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright 2015, Oliver Jowett <oliver@mutability.co.uk>
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors (Rust port)

//! The display functions of dump978's `uat_decode.c` (Part of dump978, a UAT decoder), ported to Rust: the text
//! dump978 prints for a downlink (ADS-B / TIS-B) message and for an uplink frame with its information frames and
//! FIS-B APDUs. The decoding half of that file is `rust/onair_uat`.
//!
//! Licence notice of the original file:
//!
//! This file is free software: you may copy, redistribute and/or modify it
//! under the terms of the GNU General Public License as published by the
//! Free Software Foundation, either version 2 of the License, or (at your
//! option) any later version.
//!
//! This file is distributed in the hope that it will be useful, but
//! WITHOUT ANY WARRANTY; without even the implied warranty of
//! MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
//! General Public License for more details.
//!
//! You should have received a copy of the GNU General Public License
//! along with this program.  If not, see <http://www.gnu.org/licenses/>.

use onair_uat::downlink::*;
use onair_uat::uplink::{Fisb, Info, Uplink};
use std::fmt::Write;

const ADDRESS_QUALIFIER_NAMES: [&str; 8] = [
    "ICAO address via ADS-B",
    "reserved (national use)",
    "ICAO address via TIS-B",
    "TIS-B track file address",
    "Vehicle address",
    "Fixed ADS-B Beacon Address",
    "reserved (6)",
    "reserved (7)",
];

/// The call sign of a decoded message as text.
pub fn callsign(m: &Adsb) -> String {
    let n = m.callsign.iter().position(|&c| c == 0).unwrap_or(8);
    String::from_utf8_lossy(&m.callsign[..n]).into_owned()
}

fn display_hdr(m: &Adsb, to: &mut String) {
    let _ = write!(
        to,
        "HDR:\n MDB Type:          {}\n Address:           {:06X} ({})\n",
        m.mdb_type,
        m.address,
        ADDRESS_QUALIFIER_NAMES[(m.address_qualifier & 7) as usize]
    );
}

fn display_sv(m: &Adsb, to: &mut String) {
    if m.has_sv == 0 {
        return;
    }
    let _ = writeln!(to, "SV:\n NIC:               {}", m.nic);
    if m.position_valid != 0 {
        let _ = write!(
            to,
            " Latitude:          {:+.4}\n Longitude:         {:+.4}\n",
            m.lat, m.lon
        );
    }
    match m.altitude_type {
        ALT_BARO => {
            let _ = writeln!(to, " Altitude:          {} ft (barometric)", m.altitude);
        }
        ALT_GEO => {
            let _ = writeln!(to, " Altitude:          {} ft (geometric)", m.altitude);
        }
        _ => {}
    }
    if m.ns_vel_valid != 0 {
        let _ = writeln!(to, " N/S velocity:      {} kt", m.ns_vel);
    }
    if m.ew_vel_valid != 0 {
        let _ = writeln!(to, " E/W velocity:      {} kt", m.ew_vel);
    }
    match m.track_type {
        TT_TRACK => {
            let _ = writeln!(to, " Track:             {}", m.track);
        }
        TT_MAG_HEADING => {
            let _ = writeln!(to, " Heading:           {} (magnetic)", m.track);
        }
        TT_TRUE_HEADING => {
            let _ = writeln!(to, " Heading:           {} (true)", m.track);
        }
        _ => {}
    }
    if m.speed_valid != 0 {
        let _ = writeln!(to, " Speed:             {} kt", m.speed);
    }
    match m.vert_rate_source {
        ALT_BARO => {
            let _ = writeln!(
                to,
                " Vertical rate:     {} ft/min (from barometric altitude)",
                m.vert_rate
            );
        }
        ALT_GEO => {
            let _ = writeln!(
                to,
                " Vertical rate:     {} ft/min (from geometric altitude)",
                m.vert_rate
            );
        }
        _ => {}
    }
    if m.dimensions_valid != 0 {
        let _ = writeln!(
            to,
            " Dimensions:        {:.1}m L x {:.1}m W{}",
            m.length,
            m.width,
            if m.position_offset != 0 {
                " (position offset applied)"
            } else {
                ""
            }
        );
    }
    let _ = write!(
        to,
        " UTC coupling:      {}\n TIS-B site ID:     {}\n",
        if m.utc_coupled != 0 { "yes" } else { "no" },
        m.tisb_site_id
    );
}

const EMITTER_CATEGORY_NAMES: [&str; 40] = [
    "No information",
    "Light <= 7000kg",
    "Medium Wake 7000-34000kg",
    "Medium Wake 34000-136000kg",
    "Medium Wake High Vortex 34000-136000kg",
    "Heavy >= 136000kg",
    "Highly Maneuverable",
    "Rotorcraft",
    "reserved (8)",
    "Glider/Sailplane",
    "Lighter than air",
    "Parachutist / sky diver",
    "Ultra light / hang glider / paraglider",
    "reserved (13)",
    "UAV",
    "Space / transatmospheric",
    "reserved (16)",
    "Emergency vehicle",
    "Service vehicle",
    "Point obstacle",
    "Cluster obstacle",
    "Line obstacle",
    "reserved (22)",
    "reserved (23)",
    "reserved (24)",
    "reserved (25)",
    "reserved (26)",
    "reserved (27)",
    "reserved (28)",
    "reserved (29)",
    "reserved (30)",
    "reserved (31)",
    "reserved (32)",
    "reserved (33)",
    "reserved (34)",
    "reserved (35)",
    "reserved (36)",
    "reserved (37)",
    "reserved (38)",
    "reserved (39)",
];

const EMERGENCY_STATUS_NAMES: [&str; 8] = [
    "No emergency",
    "General emergency",
    "Lifeguard / Medical emergency",
    "Minimum fuel",
    "No communications",
    "Unlawful interference",
    "Downed aircraft",
    "reserved",
];

/// The emitter category's name.
pub fn emitter_category_name(c: u8) -> &'static str {
    EMITTER_CATEGORY_NAMES[(c as usize) % 40]
}

fn flag(b: u8, s: &'static str) -> &'static str {
    if b != 0 { s } else { "" }
}

fn display_ms(m: &Adsb, to: &mut String) {
    if m.has_ms == 0 {
        return;
    }
    let cs = callsign(m);
    let _ = write!(
        to,
        "MS:\n Emitter category:  {}\n Callsign:          {}{}\n Emergency status:  {}\n UAT version:       {}\n SIL:               {}\n Transmit MSO:      {}\n NACp:              {}\n NACv:              {}\n NICbaro:           {}\n Capabilities:      {}{}\n Active modes:      {}{}{}\n Target track type: {}\n",
        emitter_category_name(m.emitter_category),
        if m.callsign_type == CS_SQUAWK {
            "squawk "
        } else {
            ""
        },
        if m.callsign_type == CS_INVALID {
            "unavailable"
        } else {
            cs.as_str()
        },
        EMERGENCY_STATUS_NAMES[(m.emergency_status & 7) as usize],
        m.uat_version,
        m.sil,
        m.transmit_mso,
        m.nac_p,
        m.nac_v,
        m.nic_baro,
        flag(m.has_cdti, "CDTI "),
        flag(m.has_acas, "ACAS "),
        flag(m.acas_ra_active, "ACASRA "),
        flag(m.ident_active, "IDENT "),
        flag(m.atc_services, "ATC "),
        if m.heading_type == HT_MAGNETIC {
            "magnetic heading"
        } else {
            "true heading"
        }
    );
}

fn display_auxsv(m: &Adsb, to: &mut String) {
    if m.has_auxsv == 0 {
        return;
    }
    to.push_str("AUXSV:\n");
    match m.sec_altitude_type {
        ALT_BARO => {
            let _ = writeln!(to, " Sec. altitude:     {} ft (barometric)", m.sec_altitude);
        }
        ALT_GEO => {
            let _ = writeln!(to, " Sec. altitude:     {} ft (geometric)", m.sec_altitude);
        }
        _ => to.push_str(" Sec. altitude:     unavailable\n"),
    }
}

/// `uat_display_adsb_mdb`: the text of a downlink message.
pub fn display_adsb(m: &Adsb) -> String {
    let mut s = String::new();
    display_hdr(m, &mut s);
    display_sv(m, &mut s);
    display_ms(m, &mut s);
    display_auxsv(m, &mut s);
    s
}

fn display_generic_data(data: &[u8], to: &mut String) {
    to.push_str(" Data:              ");
    let mut i = 0;
    while i < data.len() {
        if i > 0 {
            to.push_str("                    ");
        }
        for j in i..i + 16 {
            if j < data.len() {
                let _ = write!(to, "{:02X} ", data[j]);
            } else {
                to.push_str("   ");
            }
        }
        for &c in &data[i..(i + 16).min(data.len())] {
            to.push(if (32..127).contains(&c) {
                c as char
            } else {
                '.'
            });
        }
        to.push('\n');
        i += 16;
    }
}

const DLAC_ALPHABET: &[u8; 64] =
    b"\x03ABCDEFGHIJKLMNOPQRSTUVWXYZ\x1A\t\x1E\n| !\"#$%&'()*+,-./0123456789:;<=>?";

/// `decode_dlac`: six-bit DLAC text (DO-358B). Code 28 is a tab: the next code is a count of spaces.
pub fn decode_dlac(data: &[u8]) -> String {
    let mut out = String::new();
    let mut step = 0;
    let mut tab = false;
    let mut i = 0;
    while i < data.len() {
        let ch = match step {
            0 => {
                i += 1;
                data[i - 1] >> 2
            }
            1 => {
                i += 1;
                ((data[i - 2] & 0x03) << 4) | (data[i - 1] >> 4)
            }
            2 => ((data[i - 1] & 0x0f) << 2) | (data[i] >> 6),
            _ => {
                i += 1;
                data[i - 1] & 0x3f
            }
        };
        if tab {
            for _ in 0..ch {
                out.push(' ');
            }
            tab = false;
        } else if ch == 28 {
            tab = true;
        } else {
            out.push(DLAC_ALPHABET[ch as usize] as char);
        }
        step = (step + 1) % 4;
    }
    out
}

/// `get_fisb_product_name`.
pub fn fisb_product_name(id: u16) -> &'static str {
    match id {
        0 | 20 => "METAR and SPECI",
        1 | 21 => "TAF and Amended TAF",
        2 | 22 => "SIGMET",
        3 | 23 => "Convective SIGMET",
        4 | 24 => "AIRMET",
        5 | 25 => "PIREP",
        6 | 26 => "AWW",
        7 | 27 => "Winds and Temperatures Aloft",
        8 => "NOTAM (Including TFRs) and Service Status",
        9 => "Aerodrome and Airspace – D-ATIS",
        10 => "Aerodrome and Airspace - TWIP",
        11 => "Aerodrome and Airspace - AIRMET",
        12 => "Aerodrome and Airspace - SIGMET/Convective SIGMET",
        13 => "Aerodrome and Airspace - SUA Status",
        51 => "National NEXRAD, Type 0 - 4 level",
        52 => "National NEXRAD, Type 1 - 8 level (quasi 6-level VIP)",
        53 => "National NEXRAD, Type 2 - 8 level",
        54 => "National NEXRAD, Type 3 - 16 level",
        55 => "Regional NEXRAD, Type 0 - low dynamic range",
        56 => "Regional NEXRAD, Type 1 - 8 level (quasi 6-level VIP)",
        57 => "Regional NEXRAD, Type 2 - 8 level",
        58 => "Regional NEXRAD, Type 3 - 16 level",
        59 => "Individual NEXRAD, Type 0 - low dynamic range",
        60 => "Individual NEXRAD, Type 1 - 8 level (quasi 6-level VIP)",
        61 => "Individual NEXRAD, Type 2 - 8 level",
        62 => "Individual NEXRAD, Type 3 - 16 level",
        63 => "Global Block Representation - Regional NEXRAD, Type 4 – 8 level",
        64 => "Global Block Representation - CONUS NEXRAD, Type 4 - 8 level",
        81 => "Radar echo tops graphic, scheme 1: 16-level",
        82 => "Radar echo tops graphic, scheme 2: 8-level",
        83 => "Storm tops and velocity",
        101 => "Lightning strike type 1 (pixel level)",
        102 => "Lightning strike type 2 (grid element level)",
        151 => "Point phenomena, vector format",
        201 => "Surface conditions/winter precipitation graphic",
        202 => "Surface weather systems",
        254 => "AIRMET, SIGMET: Bitmap encoding",
        351 => "System Time",
        352 => "Operational Status",
        353 => "Ground Station Status",
        401 => "Generic Raster Scan Data Product APDU Payload Format Type 1",
        402 | 411 => "Generic Textual Data Product APDU Payload Format Type 1",
        403 => "Generic Vector Data Product APDU Payload Format Type 1",
        404 | 412 => "Generic Symbolic Product APDU Payload Format Type 1",
        405 | 413 => "Generic Textual Data Product APDU Payload Format Type 2",
        600 => "FISDL Products – Proprietary Encoding",
        2000 => "FAA/FIS-B Product 1 – Developmental",
        2001 => "FAA/FIS-B Product 2 – Developmental",
        2002 => "FAA/FIS-B Product 3 – Developmental",
        2003 => "FAA/FIS-B Product 4 – Developmental",
        2004 => "WSI Products - Proprietary Encoding",
        2005 => "WSI Developmental Products",
        _ => "unknown",
    }
}

/// `get_fisb_product_format`.
pub fn fisb_product_format(id: u16) -> &'static str {
    match id {
        0..=7 | 351..=353 | 402 | 405 => "Text",
        8..=13 => "Text/Graphic",
        20..=27 | 411 | 413 => "Text (DLAC)",
        51..=64 | 81..=83 | 101 | 102 | 151 | 201 | 202 | 254 | 401 | 403 | 404 => "Graphic",
        412 => "Graphic (DLAC)",
        600 | 2004 => "Proprietary",
        2000..=2003 | 2005 => "Developmental",
        _ => "unknown",
    }
}

fn display_fisb(a: &Fisb, app: &[u8], to: &mut String) {
    let _ = write!(
        to,
        "FIS-B:\n Flags:             {}{}{}{}\n Product ID:        {} ({}) - {}\n",
        flag(a.a_flag, "A"),
        flag(a.g_flag, "G"),
        flag(a.p_flag, "P"),
        flag(a.s_flag, "S"),
        a.product_id,
        fisb_product_name(a.product_id),
        fisb_product_format(a.product_id)
    );
    to.push_str(" Product time:      ");
    if a.monthday_valid != 0 {
        let _ = write!(to, "{}/{} ", a.month, a.day);
    }
    let _ = write!(to, "{:02}:{:02}", a.hours, a.minutes);
    if a.seconds_valid != 0 {
        let _ = write!(to, ":{:02}", a.seconds);
    }
    to.push('\n');
    let data = slice(app, a.data_off as usize, a.length as usize);
    if a.product_id == 413 {
        // generic text in DLAC: reports split at RS or ETX, then type, location and time before the text
        let text = decode_dlac(data);
        let mut rest = Some(text.as_str());
        while let Some(report) = rest {
            let cut = report.find('\x1e').or_else(|| report.find('\x03'));
            let this = match cut {
                Some(c) => {
                    rest = Some(&report[c + 1..]);
                    &report[..c]
                }
                None => {
                    rest = None;
                    report
                }
            };
            if this.is_empty() {
                continue;
            }
            let mut r = this;
            for label in [
                " Report type:       ",
                " Report location:   ",
                " Report time:       ",
            ] {
                if let Some(p) = r.find(' ') {
                    let _ = writeln!(to, "{label}{}", &r[..p]);
                    r = &r[p + 1..];
                }
            }
            let _ = writeln!(to, " Text:\n{r}");
        }
    } else {
        display_generic_data(data, to);
    }
}

const INFO_FRAME_TYPE_NAMES: [&str; 16] = [
    "FIS-B APDU",
    "Reserved for Developmental Use",
    "Reserved for Future Use (2)",
    "Reserved for Future Use (3)",
    "Reserved for Future Use (4)",
    "Reserved for Future Use (5)",
    "Reserved for Future Use (6)",
    "Reserved for Future Use (7)",
    "Reserved for Future Use (8)",
    "Reserved for Future Use (9)",
    "Reserved for Future Use (10)",
    "Reserved for Future Use (11)",
    "Reserved for Future Use (12)",
    "Reserved for Future Use (13)",
    "Reserved for Future Use (14)",
    "TIS-B/ADS-R Service Status",
];

/// `len` bytes of `d` from `off`, cut at its end.
pub fn slice(d: &[u8], off: usize, len: usize) -> &[u8] {
    let a = off.min(d.len());
    &d[a..(a + len).min(d.len())]
}

fn display_info_frame(f: &Info, app: &[u8], to: &mut String) {
    let _ = write!(
        to,
        "INFORMATION FRAME:\n Length:            {} bytes\n Type:              {} ({})\n",
        f.length,
        f.kind,
        INFO_FRAME_TYPE_NAMES[(f.kind & 15) as usize]
    );
    if f.length > 0 {
        if f.is_fisb != 0 {
            display_fisb(&f.fisb, app, to);
        } else {
            display_generic_data(slice(app, f.data_off as usize, f.length as usize), to);
        }
    }
}

/// `uat_display_uplink_mdb`: the text of an uplink frame; `app` is the application data (frame bytes 8..432).
pub fn display_uplink(m: &Uplink, app: &[u8]) -> String {
    let mut s = String::from("UPLINK:\n");
    let inv = if m.position_valid != 0 {
        ""
    } else {
        " (possibly invalid)"
    };
    let _ = write!(
        s,
        " Site Latitude:     {:+.4}{inv}\n Site Longitude:    {:+.4}{inv}\n",
        m.lat, m.lon
    );
    let _ = write!(
        s,
        " UTC coupled:       {}\n Slot ID:           {}\n TIS-B Site ID:     {}\n",
        if m.utc_coupled != 0 { "yes" } else { "no" },
        m.slot_id,
        m.tisb_site_id
    );
    if m.app_data_valid != 0 {
        for f in &m.info[..m.num_info_frames as usize] {
            display_info_frame(f, app, &mut s);
        }
    }
    s
}
