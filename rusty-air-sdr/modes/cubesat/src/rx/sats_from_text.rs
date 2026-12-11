// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A frame seen by several demodulators is reported once (the copy with the fewest errors for AX100 Mode 6, the most blocks for Mobitex).
// Frames are named from an editable satellite table (callsign, or the tuned frequency with a matching framing). The single-framing modes
// (AX100 Mode 5 / 6, USP, NGHam, U482C, BEESAT / Mobitex) are this receiver with a framing mask.

use super::*;

/// Starting points only: the user edits the table.
pub fn default_sats() -> Vec<SatDef> {
    vec![
        SatDef {
            name: "ISS (ARISS packet)".into(),
            norad: 25544,
            mhz: 145.825,
            framing: Framing::Ax25Afsk1200,
            baud: 1200,
            call: "RS0ISS".into(),
        },
        SatDef {
            name: "NO-44 (PCSat)".into(),
            norad: 26931,
            mhz: 145.825,
            framing: Framing::Ax25Afsk1200,
            baud: 1200,
            call: String::new(),
        },
    ]
}

/// "name|norad|mhz|framing|baud|call;..."
pub fn sats_to_text(v: &[SatDef]) -> String {
    v.iter()
        .map(|d| {
            format!(
                "{}|{}|{:.4}|{}|{}|{};",
                d.name.replace(['|', ';'], " "),
                d.norad,
                d.mhz,
                d.framing as usize,
                d.baud,
                d.call
            )
        })
        .collect()
}

pub fn sats_from_text(s: &str) -> Vec<SatDef> {
    s.split(';')
        .filter_map(|item| {
            let f: Vec<&str> = item.split('|').collect();
            if f.len() < 5 || f[0].trim().is_empty() {
                return None;
            }
            let fi = f[3]
                .trim()
                .parse::<usize>()
                .unwrap_or(0)
                .min(NUM_FRAMINGS - 1);
            Some(SatDef {
                name: f[0].trim().to_string(),
                norad: f[1].trim().parse().unwrap_or(0),
                mhz: f[2]
                    .trim()
                    .parse()
                    .ok()
                    .filter(|m: &f64| m.is_finite())
                    .unwrap_or(0.0),
                framing: Framing::from_index(fi)?,
                baud: f[4].trim().parse().unwrap_or(0),
                call: f.get(5).map(|c| c.trim().to_string()).unwrap_or_default(),
            })
        })
        .take(1000)
        .collect()
}

pub(super) fn hash(d: &[u8]) -> u64 {
    d.iter().fold(0xcbf2_9ce4_8422_2325u64, |h, &b| {
        (h ^ b as u64).wrapping_mul(0x0100_0000_01b3)
    })
}

pub(super) fn ascii(d: &[u8]) -> String {
    d.iter()
        .map(|&c| {
            if (32..127).contains(&c) {
                c as char
            } else {
                '.'
            }
        })
        .collect()
}

pub(super) fn hex(d: &[u8]) -> String {
    d.iter().map(|b| format!("{b:02x}")).collect()
}

pub(super) fn base_call(s: &str) -> String {
    s.split('-')
        .next()
        .unwrap_or("")
        .trim()
        .to_ascii_uppercase()
}

pub(super) fn addr_text(a: &rusty_air_sdr_ax25::frame::Addr) -> String {
    let c = String::from_utf8_lossy(&a.call[..(a.call_len as usize).min(a.call.len())]).to_string();
    if a.ssid != 0 {
        format!("{c}-{}", a.ssid)
    } else {
        c
    }
}

/// Fills the AX.25 fields of `f` from `d` (bytes without FCS). False when it is not a well-formed frame.
pub(super) fn ax25_fields(d: &[u8], f: &mut CubeFrame) -> bool {
    let Some(a) = parse_frame(d) else {
        return false;
    };
    f.from = addr_text(&a.from);
    f.to = addr_text(&a.to);
    f.path = a.path[..(a.npath as usize).min(a.path.len())]
        .iter()
        .map(|p| format!("{}{}", addr_text(p), if p.h { "*" } else { "" }))
        .collect::<Vec<_>>()
        .join(",");
    f.kind = rusty_air_sdr_ax25::frame::type_name(a.control as u8).to_string();
    f.pid = (a.pid >= 0).then_some(a.pid as u8);
    f.payload = d.get(a.info_off..).unwrap_or(&[]).to_vec();
    true
}
