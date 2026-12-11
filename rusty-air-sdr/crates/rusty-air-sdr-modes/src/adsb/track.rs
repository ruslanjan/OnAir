// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! A small aircraft table (the part of core/src/adsb/adsb_track.cpp that a decode list needs): the last even
//! and odd CPR frame of each aircraft for global position decoding, then local decoding against the last
//! position; identity, altitude and velocity so that every decode line shows the whole picture.

use rusty_air_sdr_adsb::{bits, cpr, msg};
use rusty_air_sdr_core::Decode;
use std::collections::HashMap;

/// An aircraft is forgotten after this long without a message.
pub const EXPIRE_S: f64 = 60.0;
/// An even and an odd frame further apart than this are not combined.
const PAIR_S: f64 = 10.0;
/// A position older than this is not used as the reference of a local decode.
const LOCAL_REF_S: f64 = 30.0;

#[derive(Debug, Clone, Copy)]
struct CprFrame {
    lat: i32,
    lon: i32,
    t: f64,
}

#[derive(Debug, Clone, Default)]
pub struct Aircraft {
    pub icao: u32,
    pub last_seen: f64,
    pub callsign: Option<String>,
    pub alt_ft: Option<i32>,
    pub squawk: Option<i32>,
    pub speed_kt: Option<f64>,
    pub track_deg: Option<f64>,
    pub vrate_fpm: Option<i32>,
    /// Latitude, longitude, time.
    pub pos: Option<(f64, f64, f64)>,
    even: Option<CprFrame>,
    odd: Option<CprFrame>,
    pub messages: u64,
}

#[derive(Default)]
pub struct Tracker {
    pub aircraft: HashMap<u32, Aircraft>,
}

fn kind_of(m: &msg::Msg) -> &'static str {
    match m.df {
        17 | 18 => match m.tc {
            1..=4 => "identification",
            5..=8 => "surface position",
            9..=18 | 20..=22 => "airborne position",
            19 => "velocity",
            28 => "aircraft status",
            29 => "target state",
            31 => "operational status",
            _ => "extended squitter",
        },
        11 => "all-call reply",
        0 | 16 => "air-air surveillance",
        4 | 20 => "altitude reply",
        5 | 21 => "identity reply",
        _ => "Mode S",
    }
}

impl Tracker {
    /// Remove aircraft not heard for [`EXPIRE_S`].
    pub fn expire(&mut self, now: f64) {
        self.aircraft.retain(|_, a| now - a.last_seen <= EXPIRE_S);
    }

    /// Aircraft heard within [`EXPIRE_S`] of `now`.
    pub fn count_alive(&self, now: f64) -> usize {
        self.aircraft
            .values()
            .filter(|a| now - a.last_seen <= EXPIRE_S)
            .count()
    }

    /// Takes one frame whose parity was checked (DF11 / 17 / 18 by CRC, the address / parity formats by the
    /// demodulator's known-address check) and returns its decode line.
    pub fn accept(
        &mut self,
        bytes: &[u8],
        nbits: i32,
        t: f64,
        fixed: u32,
        snr_db: f32,
    ) -> Option<Decode> {
        self.expire(t);
        let (ok, mut m) = msg::decode(bytes, nbits);
        if !ok {
            return None;
        }
        let icao = match m.df {
            11 | 17 | 18 => bits::get(bytes, 9, 24),
            0 | 4 | 5 | 16 | 20 | 21 => {
                let a = rusty_air_sdr_adsb::crc::crc24(bytes, nbits);
                // only aircraft already in the table (an address / parity reply proves nothing alone)
                if !self.aircraft.contains_key(&a) {
                    return None;
                }
                a
            }
            _ => return None,
        };
        m.icao = icao;
        let a = self.aircraft.entry(icao).or_insert_with(|| Aircraft {
            icao,
            ..Default::default()
        });
        a.last_seen = t;
        a.messages += 1;
        let mut new_pos: Option<(f64, f64)> = None;
        if m.has_ident {
            let cs: String = m.callsign[..(m.callsign_len as usize).min(8)]
                .iter()
                .map(|&c| c as char)
                .collect();
            let cs = cs.trim().to_string();
            if !cs.is_empty() && !cs.contains('#') {
                a.callsign = Some(cs);
            }
        }
        if m.has_alt && !m.alt_gnss {
            a.alt_ft = Some(m.alt_ft);
        }
        if m.has_squawk {
            a.squawk = Some(m.squawk);
        }
        if m.has_vel {
            a.speed_kt = Some(m.speed_kt);
            if m.has_heading {
                a.track_deg = Some(m.heading_deg);
            }
        }
        if m.has_vrate {
            a.vrate_fpm = Some(m.vrate_fpm);
        }
        if m.has_cpr {
            let f = CprFrame {
                lat: m.cpr_lat,
                lon: m.cpr_lon,
                t,
            };
            if m.cpr_odd {
                a.odd = Some(f);
            } else {
                a.even = Some(f);
            }
            let reference = a.pos.filter(|p| t - p.2 <= LOCAL_REF_S);
            let pos = if m.surface {
                match (reference, a.even, a.odd) {
                    (Some(r), Some(e), Some(o)) if (e.t - o.t).abs() <= PAIR_S => {
                        cpr::global_surface(e.lat, e.lon, o.lat, o.lon, m.cpr_odd, r.0, r.1)
                    }
                    (Some(r), _, _) => cpr::local_surface(f.lat, f.lon, m.cpr_odd, r.0, r.1),
                    _ => None,
                }
            } else {
                let global = match (a.even, a.odd) {
                    (Some(e), Some(o)) if (e.t - o.t).abs() <= PAIR_S => {
                        cpr::global_airborne(e.lat, e.lon, o.lat, o.lon, m.cpr_odd)
                    }
                    _ => None,
                };
                match (global, reference) {
                    // a global fix that jumps far from the track is a bad pair (zone change): trust the local one
                    (Some(g), Some(r)) => {
                        if rusty_air_sdr_adsb::geo::distance_nm(g.lat, g.lon, r.0, r.1) < 100.0 {
                            Some(g)
                        } else {
                            cpr::local_airborne(f.lat, f.lon, m.cpr_odd, r.0, r.1)
                        }
                    }
                    (Some(g), None) => Some(g),
                    (None, Some(r)) => cpr::local_airborne(f.lat, f.lon, m.cpr_odd, r.0, r.1),
                    (None, None) => None,
                }
            };
            if let Some(p) = pos
                && p.lat.is_finite()
                && p.lon.is_finite()
                && p.lat.abs() <= 90.0
                && p.lon.abs() <= 180.0
            {
                a.pos = Some((p.lat, p.lon, t));
                new_pos = Some((p.lat, p.lon));
            }
        }
        let a = a.clone();
        Some(make_decode(&a, &m, new_pos, fixed, snr_db).field("hex", hex(bytes)))
    }
}

/// The frame as upper-case hex (the `*...;` of AVR, the payload of Beast),
/// after any bit repair.
fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02X}")).collect()
}

fn make_decode(
    a: &Aircraft,
    m: &msg::Msg,
    new_pos: Option<(f64, f64)>,
    fixed: u32,
    snr_db: f32,
) -> Decode {
    let mut s = format!("{:06X}", a.icao);
    if let Some(cs) = &a.callsign {
        s.push(' ');
        s.push_str(cs);
    }
    if let Some(alt) = a.alt_ft {
        if alt >= 0 {
            s.push_str(&format!(" FL{:03}", (alt + 50) / 100));
        } else {
            s.push_str(&format!(" {alt} ft"));
        }
    }
    if let Some((lat, lon, _)) = a.pos {
        s.push_str(&format!(
            " {:.2}{} {:.2}{}",
            lat.abs(),
            if lat < 0.0 { 'S' } else { 'N' },
            lon.abs(),
            if lon < 0.0 { 'W' } else { 'E' }
        ));
    }
    if let Some(v) = a.speed_kt {
        s.push_str(&format!(" {v:.0} kt"));
    }
    if let Some(sq) = a.squawk {
        s.push_str(&format!(" sq {sq:04}"));
    }
    let mut d = Decode::new(crate::adsb::ID, s)
        .field("icao", format!("{:06X}", a.icao))
        .field("df", m.df)
        .field("message", kind_of(m));
    if m.tc >= 0 {
        d = d.field("tc", m.tc);
    }
    if let Some(cs) = &a.callsign {
        d = d.field("callsign", cs);
    }
    if let Some(alt) = a.alt_ft {
        d = d.field("altitude_ft", alt);
    }
    if let Some((lat, lon, _)) = a.pos {
        d = d
            .field("lat", format!("{lat:.5}"))
            .field("lon", format!("{lon:.5}"));
    }
    if let Some(v) = a.speed_kt {
        d = d.field("speed_kt", format!("{v:.0}"));
    }
    if let Some(h) = a.track_deg {
        d = d.field("track_deg", format!("{h:.0}"));
    }
    if let Some(v) = a.vrate_fpm {
        d = d.field("vrate_fpm", v);
    }
    if let Some(sq) = a.squawk {
        d = d.field("squawk", format!("{sq:04}"));
    }
    if fixed > 0 {
        d = d.field("crc_fixed_bits", fixed);
    }
    d = d.field("snr_db", format!("{snr_db:.1}"));
    if let Some((lat, lon)) = new_pos {
        d = d.at(lat, lon);
    }
    d
}
