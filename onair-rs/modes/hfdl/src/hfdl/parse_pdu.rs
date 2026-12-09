// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn text(b: &[u8]) -> String {
    String::from_utf8_lossy(b).into_owned()
}

/// The messages of a decoded PDU (C++ `hfdlParsePdu` and `hfdlReadAcars`); empty when no check sequence is right.
pub fn parse_pdu(pdu: &[u8]) -> Vec<Message> {
    let mut msgs = vec![Msg::default(); 32];
    let Some(n) = parse::parse_pdu(pdu, &mut msgs) else {
        return Vec::new();
    };
    msgs[..n]
        .iter()
        .map(|m| {
            let mut o = Message {
                squitter: m.squitter != 0,
                uplink: m.uplink != 0,
                gs_id: m.gs_id,
                ac_id: m.ac_id,
                icao: m.icao,
                kind: text(m.kind.as_bytes()),
                hfnpdu: text(m.hfnpdu.as_bytes()),
                summary: text(m.summary.as_bytes()),
                detail: text(m.detail.as_bytes()),
                flight: text(m.flight.as_bytes()).trim().to_owned(),
                pos: (m.has_pos != 0).then_some((m.lat, m.lon)),
                pos_kind: text(m.pos_kind.as_bytes()),
                utc_sync: m.utc_sync != 0,
                frame_index: m.frame_index,
                active_khz: m.active_khz[..(m.active_n.clamp(0, 20) as usize)].to_vec(),
                ..Default::default()
            };
            if m.acars != 0 && m.acars_at >= 0 {
                let a0 = m.acars_at as usize;
                let a1 = (a0 + m.acars_len.max(0) as usize).min(pdu.len());
                let a = acars::read(&pdu[a0.min(a1)..a1]);
                o.hfnpdu = "ACARS".into();
                o.summary = a.summary.clone();
                o.detail.push_str(&a.detail);
                o.reg = a.reg.trim_start_matches('.').to_owned();
                if o.flight.is_empty() {
                    o.flight = a.flight.clone();
                }
                if a.pos.is_some() {
                    o.pos = a.pos;
                    o.alt_ft = a.alt_ft;
                    o.pos_kind = a.pos_kind.clone();
                }
                o.acars = Some(a);
            }
            o
        })
        .collect()
}

/// The HFDL dials (Hz) of the station table whose carriers lie within `half` Hz of `center`.
pub fn channels_near(center: f64, half: f64) -> Vec<f64> {
    let mut o: Vec<f64> = Vec::new();
    for s in stations::STATIONS.iter() {
        for &k in s.khz {
            let f = k as f64 * 1e3;
            if (f + CARRIER_HZ - center).abs() <= half && !o.contains(&f) {
                o.push(f);
            }
        }
    }
    o.sort_by(f64::total_cmp);
    o
}
