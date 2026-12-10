// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Meshtastic payloads that describe a node and its place: Position, NodeInfo (User), MapReport and Waypoint.

use super::clean_text;
use super::{clip, enum_name, hex_bytes, hw_model_name, mac_text, Data, Decoded};
use crate::abi::{Node, S64};
use crate::cfn::format_f;
use crate::names::{self, MODEM_PRESETS, REGIONS, ROLES};
use crate::pb::Reader;

/// POSITION_APP (mesh.proto Position): a fix only when latitude and longitude are present and not both zero.
pub(super) fn position(d: &Data, from_id: &S64, out: &mut Decoded) {
    let mut r = Reader::new(d.payload);
    let (mut has_lat, mut has_lon, mut has_alt, mut has_hae) = (false, false, false, false);
    let (mut lat, mut lon, mut alt, mut alt_hae) = (0i32, 0i32, 0i32, 0i32);
    let (mut t, mut ts, mut prec) = (0u32, 0u32, 0u32);
    let mut sats = -1i32;
    let (mut gs, mut track, mut hdop) = (None::<u64>, None::<u64>, None::<u64>);
    while let Some(f) = r.next() {
        match (f.num, f.wire) {
            (1, 5) => {
                lat = f.as_i32();
                has_lat = true;
            }
            (2, 5) => {
                lon = f.as_i32();
                has_lon = true;
            }
            (3, 0) => {
                alt = f.as_i32();
                has_alt = true;
            }
            (4, 5) => t = f.value as u32,
            (7, 5) => ts = f.value as u32,
            (9, 0) => {
                alt_hae = f.as_sint32();
                has_hae = true;
            }
            (15, 0) => gs = Some(f.value),
            (16, 0) => track = Some(f.value),
            (12, 0) => hdop = Some(f.value),
            (19, 0) => sats = f.value as i32,
            (23, 0) => prec = f.value as u32,
            _ => {}
        }
    }
    if has_lat && has_lon && (lat != 0 || lon != 0) {
        let mut u = Node::default();
        u.has_position = 1;
        u.lat = lat as f64 * 1e-7;
        u.lon = lon as f64 * 1e-7;
        u.alt_m = if has_alt {
            alt as f64
        } else if has_hae {
            alt_hae as f64
        } else {
            0.0
        };
        u.position_time = if t != 0 { t } else { ts };
        u.sats = sats;
        let _ = from_id;
        out.detail.write(|w| {
            w.fixed(format_f, 5, u.lat);
            w.str(", ");
            w.fixed(format_f, 5, u.lon);
            w.str(", ");
            w.idec(u.alt_m as i32 as i64);
            w.str(" m");
            if let Some(v) = gs {
                w.str(", ");
                w.udec(v);
                w.str(" m/s");
            }
            if let Some(v) = track {
                w.str(", track ");
                w.fixed(format_f, 1, v as f64 * 1e-5); // mesh.proto: 1e-5 degrees
            }
            if let Some(v) = hdop {
                w.str(", HDOP ");
                w.fixed(format_f, 2, v as f64 / 100.0);
            }
            if prec != 0 && prec < 32 {
                w.str(", ");
                w.udec(prec as u64);
                w.str(" bit precision");
            }
        });
        out.node = Some(u);
    } else {
        out.detail.set(b"no position fix");
    }
}

/// NODEINFO_APP (mesh.proto User): names, hardware model, role and whether a 32 byte public key is attached.
pub(super) fn nodeinfo(d: &Data, _from_id: &S64, out: &mut Decoded) {
    let mut r = Reader::new(d.payload);
    let mut u = Node::default();
    let (mut hw, mut role) = (0i32, 0i32);
    let (mut key, mut mac): (&[u8], &[u8]) = (&[], &[]);
    let mut licensed = false;
    while let Some(f) = r.next() {
        match (f.num, f.wire) {
            (2, 2) => u.long_name.set(f.data),
            (3, 2) => u.short_name.set(f.data),
            (4, 2) => mac = f.data,
            (5, 0) => hw = f.value as i32,
            (7, 0) => role = f.value as i32,
            (6, 0) => licensed = f.value != 0,
            (8, 2) => key = f.data,
            _ => {}
        }
    }
    if key.len() == 32 {
        u.public_key.write(|w| hex_bytes(w, key));
    }
    u.hw_model.write(|w| hw_model_name(w, hw));
    u.role.write(|w| match names::name(&ROLES, role) {
        Some(n) => w.str(n),
        None => {
            w.str("ROLE_");
            w.idec(role as i64);
        }
    });
    out.detail.write(|w| {
        w.bytes(u.long_name.as_bytes());
        w.str(" (");
        w.bytes(u.short_name.as_bytes());
        w.str("), ");
        w.bytes(u.hw_model.as_bytes());
        w.str(", ");
        w.bytes(u.role.as_bytes());
        if key.len() == 32 {
            w.str(", public key ");
            hex_bytes(w, key);
        }
        if mac.len() == 6 {
            w.str(", MAC ");
            mac_text(w, mac);
        }
        if licensed {
            w.str(", licensed");
        }
    });
    out.node = Some(u);
}

/// MAP_REPORT_APP (mqtt.proto `MapReport`): name, firmware, position, nodes online.
pub(super) fn map_report(d: &Data, out: &mut Decoded) {
    let mut r = Reader::new(d.payload);
    let (mut name, mut fw): (&[u8], &[u8]) = (&[], &[]);
    let (mut lat, mut lon, mut nodes) = (None::<i32>, None::<i32>, None::<u64>);
    let (mut role, mut hw, mut region, mut preset) = (None::<u64>, None::<u64>, None::<u64>, None::<u64>);
    let mut alt = None::<i32>;
    while let Some(f) = r.next() {
        match (f.num, f.wire) {
            (1, 2) => name = f.data,
            (3, 0) => role = Some(f.value),
            (4, 0) => hw = Some(f.value),
            (5, 2) => fw = f.data,
            (6, 0) => region = Some(f.value),
            (7, 0) => preset = Some(f.value),
            (9, 5) => lat = Some(f.as_i32()),
            (10, 5) => lon = Some(f.as_i32()),
            (11, 0) => alt = Some(f.value as i32),
            (13, 0) => nodes = Some(f.value),
            _ => {}
        }
    }
    out.detail.write(|w| {
        w.str("map report: ");
        clip(w, name, 40);
        if !fw.is_empty() {
            w.str(", fw ");
            clip(w, fw, 24);
        }
        if let (Some(a), Some(b)) = (lat, lon) {
            w.str(", ");
            w.fixed(format_f, 5, f64::from(a) * 1e-7);
            w.str(" ");
            w.fixed(format_f, 5, f64::from(b) * 1e-7);
        }
        if let Some(n) = nodes {
            w.str(", ");
            w.udec(n);
            w.str(" nodes");
        }
        if let Some(v) = region {
            w.str(", region ");
            enum_name(w, &REGIONS, "REGION_", v);
        }
        if let Some(v) = preset {
            w.str(", preset ");
            enum_name(w, &MODEM_PRESETS, "PRESET_", v);
        }
        if let Some(v) = role {
            w.str(", role ");
            enum_name(w, &ROLES, "ROLE_", v);
        }
        if let Some(v) = hw {
            w.str(", hw ");
            hw_model_name(w, v as i32);
        }
        if let Some(a) = alt {
            w.str(", alt ");
            w.idec(i64::from(a));
            w.str(" m");
        }
    });
}

/// WAYPOINT_APP (mesh.proto `Waypoint`): a named map pin.
pub(super) fn waypoint(d: &Data, out: &mut Decoded) {
    let mut r = Reader::new(d.payload);
    let (mut lat, mut lon, mut id) = (None::<i32>, None::<i32>, 0u64);
    let mut name: &[u8] = &[];
    let mut desc: &[u8] = &[];
    while let Some(f) = r.next() {
        match (f.num, f.wire) {
            (1, 0) => id = f.value,
            (2, 5) => lat = Some(f.as_i32()),
            (3, 5) => lon = Some(f.as_i32()),
            (6, 2) => name = f.data,
            (7, 2) => desc = f.data,
            _ => {}
        }
    }
    out.detail.write(|w| {
        w.str("waypoint ");
        w.udec(id);
        if !name.is_empty() {
            w.str(" ");
            clean_text(w, name);
        }
        if !desc.is_empty() {
            w.str(": ");
            clean_text(w, desc);
        }
        if let (Some(a), Some(b)) = (lat, lon) {
            w.str(" at ");
            w.fixed(format_f, 5, f64::from(a) * 1e-7);
            w.str(" ");
            w.fixed(format_f, 5, f64::from(b) * 1e-7);
        }
    });
}
