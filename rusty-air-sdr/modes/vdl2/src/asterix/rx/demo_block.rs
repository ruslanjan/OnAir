// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ASTERIX receiver: ignores the IQ samples and reads surveillance data from a UDP port, a file (data blocks or a pcap capture) or the
// built-in demo traffic. The samples only drive the clock: track ages and the demo run on it, and each call reads what has arrived.

use super::*;

impl Input {
    pub(super) fn name(self) -> &'static str {
        match self {
            Input::Udp => "udp",
            Input::File => "file",
            Input::Demo => "demo",
            Input::Direct => "direct",
        }
    }
}

/// A data block of the demo: source 0 radar (CAT 048, polar), 1 ADS-B (CAT 021), 2 tracker (CAT 062); `t` seconds into the demo.
pub fn demo_block(source: usize, t: f64, lat0: f64, lon0: f64) -> Vec<u8> {
    let (cat, set): (u8, &[DemoAc]) = match source {
        0 => (48, &RADAR_AC),
        1 => (21, &ADSB_AC),
        _ => (62, &TRACK_AC),
    };
    let tod = (43200.0 + t).rem_euclid(86400.0);
    let recs: Vec<Vec<u8>> = set
        .iter()
        .enumerate()
        .map(|(i, a)| {
            let (radius, ph0, gs, fl, vr, cs, addr, sq, cw) = *a;
            let dir = if cw { 1.0 } else { -1.0 };
            let deg_s = gs / 3600.0 / radius * 180.0 / std::f64::consts::PI;
            let brg = (ph0 + dir * deg_s * t).rem_euclid(360.0);
            let trk = (brg + if cw { 90.0 } else { 270.0 }).rem_euclid(360.0);
            let mut x = Target {
                cat,
                sac: 25,
                sic: source as i32 + 1,
                tod_s: Some(tod),
                flight_level: Some(fl),
                gs_kt: Some(gs),
                track_deg: Some(trk),
                callsign: cs.into(),
                squawk: (sq != 0).then_some(sq),
                address: (addr != 0).then_some(addr),
                ..Target::default()
            };
            if source == 0 {
                x.polar = Some((radius, brg));
                x.track_no = Some(100 + i as u32);
                x.kind = "Mode S roll-call + PSR".into();
            } else {
                x.lat_lon = Some(polar_to_lat_lon(lat0, lon0, radius, brg, 0.0));
                x.alt_ft = (source == 2).then_some(fl * 100.0);
                x.vrate_fpm = Some(vr);
                x.track_no = Some(if source == 2 { 1000 } else { 500 } + i as u32);
            }
            encode_record(&x)
        })
        .collect();
    wrap_block(cat, &recs)
}

impl Default for AsterixRx {
    fn default() -> Self {
        Self::new()
    }
}

pub(super) fn opt<T: std::fmt::Display>(v: Option<T>) -> String {
    v.map(|x| x.to_string()).unwrap_or_default()
}
