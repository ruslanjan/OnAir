// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn angle(v: u32, bits: u32, msb: f64) -> f64 {
    sext(v, bits) as f64 * msb / (1u32 << (bits - 2)) as f64
}

pub(super) fn group_len(tag: u8) -> Option<usize> {
    Some(match tag {
        3 => 1,
        6 => 0,
        7 | 9 | 10 | 18 | 19 | 20 => 10,
        12 => 6,
        13 => 17,
        14 | 15 => 5,
        16 => 4,
        17 => 3,
        22 => 8,
        23 => 9,
        _ => return None,
    })
}

pub(super) fn parse_groups(p: &[u8], out: &mut Adsc) -> bool {
    let mut i = 0;
    while i < p.len() {
        let tag = p[i];
        i += 1;
        let len = if tag == 4 {
            if i + 1 < p.len() && matches!(p[i + 1], 1 | 2 | 7) {
                3
            } else {
                2
            }
        } else {
            match group_len(tag) {
                Some(l) => l,
                None => return false,
            }
        };
        if i + len > p.len() {
            return false;
        }
        out.tags.push(tag);
        let g = &p[i..i + len];
        let mut b = Bits { p: g, pos: 0 };
        match tag {
            3 => out.acks.push(g[0]),
            7 | 9 | 10 | 18 | 19 | 20 => {
                if out.pos.as_ref().is_none_or(|q| q.tag != 7) {
                    let lat = angle(b.get(21), 21, 90.0);
                    let lon = angle(b.get(21), 21, 90.0);
                    let alt_ft = sext(b.get(16), 16) * 4;
                    let time_sec = b.get(15) as f64 * 0.125;
                    let fom = b.get(7);
                    out.pos = Some(AdscPos {
                        tag,
                        lat,
                        lon,
                        alt_ft,
                        time_sec,
                        accuracy: ((fom >> 1) & 7) as u8,
                        redundancy_ok: fom & 1 != 0,
                        tcas_ok: (fom >> 4) & 1 != 0,
                    });
                }
            }
            12 => {
                let id: String = (0..8)
                    .map(|_| {
                        let mut c = b.get(6);
                        if c & 0x20 == 0 {
                            c += 0x40;
                        }
                        c as u8 as char
                    })
                    .collect();
                out.flight_id = id.trim_end().to_string();
            }
            14 | 15 => {
                let invalid = b.get(1) != 0;
                let mut h = angle(b.get(12), 12, 90.0);
                if h < 0.0 {
                    h += 360.0;
                }
                let spd = b.get(13);
                let vs = sext(b.get(12), 12) * 16;
                let r = AdscRef {
                    valid: !invalid,
                    track_deg: h,
                    ground_kt: if tag == 14 {
                        spd as f64 / 2.0
                    } else {
                        spd as f64 / 2000.0
                    },
                    vs_fpm: vs,
                };
                if tag == 14 {
                    out.earth = Some(r);
                } else {
                    out.air = Some(r);
                }
            }
            16 => {
                let wind = b.get(9) as f64 / 2.0;
                let _invalid = b.get(1);
                let mut d = angle(b.get(9), 9, 90.0);
                if d < 0.0 {
                    d += 360.0;
                }
                let t = sext(b.get(12), 12) as f64 * 0.25;
                out.meteo = Some((wind, d, t));
            }
            17 => out.icao = (g[0] as u32) << 16 | (g[1] as u32) << 8 | g[2] as u32,
            _ => {}
        }
        i += len;
    }
    true
}

/// Finds and decodes a FANS-1/A ADS-C message (IMI ADS or DIS) in an ACARS text. Uplink contract requests are recognised, not read.
pub fn decode_adsc(text: &str, uplink: bool) -> Option<Adsc> {
    let s = text.as_bytes();
    let mut found = None;
    'imi: for (k, imi) in [&b".ADS."[..], &b".DIS."[..]].iter().enumerate() {
        let mut f = 0;
        while f + imi.len() <= s.len() {
            if &s[f..f + imi.len()] == *imi {
                for gl in [7usize, 4] {
                    if f < gl || !upper_or_digit(&s[f - gl..f]) {
                        continue;
                    }
                    let st = f - gl;
                    if st == 0 || s[st - 1] == b'/' || s[st - 1] == b' ' {
                        found = Some((f, k, st, gl));
                        break 'imi;
                    }
                }
            }
            f += 1;
        }
    }
    let (at, which, st, gl) = found?;
    let (imi, reg, hexat) = (at + 1, at + 4, at + 11);
    if s.len() < hexat + 4 {
        return None;
    }
    let mut out = Adsc {
        ground: String::from_utf8_lossy(&s[st..st + gl]).into_owned(),
        reg: String::from_utf8_lossy(&s[reg..reg + 7])
            .trim_start_matches('.')
            .to_string(),
        disconnect: which == 1,
        uplink,
        ..Adsc::default()
    };
    let mut buf: Vec<u8> = s[imi..hexat].to_vec();
    let head = buf.len();
    let mut k = hexat;
    while k + 1 < s.len() {
        match (hex_val(s[k]), hex_val(s[k + 1])) {
            (Some(h), Some(l)) => buf.push(h * 16 + l),
            _ => break,
        }
        k += 2;
    }
    if buf.len() < head + 2 {
        return Some(out);
    }
    out.crc_ok = arinc_crc(&buf, 0xFFFF) == 0x1D0F;
    let bin = &buf[head..buf.len() - 2];
    if out.disconnect || uplink {
        out.complete = true;
        return Some(out);
    }
    let mut o = out;
    o.complete = parse_groups(bin, &mut o);
    Some(o)
}

/// The detail lines of an ADS-C message.
pub fn describe_adsc(m: &Adsc) -> String {
    let mut s = format!(
        "ADS-C {} from {}, ground {}, CRC {}{}\n",
        if m.disconnect {
            "disconnect"
        } else if m.uplink {
            "uplink (contract request, not read)"
        } else {
            "report"
        },
        m.reg,
        m.ground,
        if m.crc_ok { "good" } else { "FAILED" },
        if m.complete || m.uplink {
            ""
        } else {
            ", groups cut short or unknown"
        }
    );
    if let Some(p) = &m.pos {
        const ACC: [&str; 8] = [
            "navigation lost",
            "< 30 nm",
            "< 15 nm",
            "< 8 nm",
            "< 4 nm",
            "< 1 nm",
            "< 0.25 nm",
            "< 0.05 nm",
        ];
        let mm = (p.time_sec / 60.0) as i32;
        s += &format!(
            "  {}: {:.5} {:.5}, {} ft, at {:02}:{:06.3} past the hour, accuracy {}{}{}\n",
            adsc_tag_name(p.tag),
            p.lat,
            p.lon,
            p.alt_ft,
            mm,
            p.time_sec - mm as f64 * 60.0,
            ACC[(p.accuracy & 7) as usize],
            if p.redundancy_ok {
                ""
            } else {
                ", navigation redundancy lost"
            },
            if p.tcas_ok {
                ""
            } else {
                ", TCAS not available"
            }
        );
    }
    if !m.flight_id.is_empty() {
        s += &format!("  flight id: {}\n", m.flight_id);
    }
    if m.icao != 0 {
        s += &format!("  airframe: ICAO {:06X}\n", m.icao);
    }
    if let Some(e) = m.earth {
        s += &format!(
            "  earth reference: track {:.1} deg{}, ground speed {:.1} kt, vertical {} ft/min\n",
            e.track_deg,
            if e.valid { "" } else { " (invalid)" },
            e.ground_kt,
            e.vs_fpm
        );
    }
    if let Some(a) = m.air {
        s += &format!(
            "  air reference: heading {:.1} deg{}, Mach {:.3}, vertical {} ft/min\n",
            a.track_deg,
            if a.valid { "" } else { " (invalid)" },
            a.ground_kt,
            a.vs_fpm
        );
    }
    if let Some((w, d, t)) = m.meteo {
        s += &format!("  meteo: wind {d:.0} deg {w:.1} kt, temperature {t:.2} C\n");
    }
    for a in &m.acks {
        s += &format!("  contract {a} acknowledged\n");
    }
    s
}

/// Finds the envelope of a CPDLC message (IMI AT1, CR1, CC1, DR1) and checks its CRC; the ASN.1 body is kept as hex.
pub fn cpdlc_envelope(text: &str) -> Option<Cpdlc> {
    let at = [".AT1", ".CR1", ".CC1", ".DR1"]
        .iter()
        .filter_map(|i| text.find(i))
        .min()?;
    let s = text.as_bytes();
    let gl = if at >= 7 && upper_or_digit(&s[at - 7..at]) {
        7
    } else if at >= 4 && upper_or_digit(&s[at - 4..at]) {
        4
    } else {
        return None;
    };
    let st = at - gl;
    if st > 0 && gl == 7 && upper_or_digit(&s[st - 1..st]) {
        return None;
    }
    let pay = &s[at + 1..];
    if pay.len() < 3 + 7 + 4 {
        return None;
    }
    let mut body = Vec::new();
    let mut i = 10;
    while i + 1 < pay.len() {
        match (hex_val(pay[i]), hex_val(pay[i + 1])) {
            (Some(h), Some(l)) => body.push(h * 16 + l),
            _ => break,
        }
        i += 2;
    }
    let mut crc_ok = false;
    if body.len() >= 2 {
        let mut c: Vec<u8> = pay[..10].to_vec();
        c.extend_from_slice(&body);
        crc_ok = arinc_crc(&c, 0xFFFF) == 0x1D0F;
        body.truncate(body.len() - 2);
    }
    let reg = String::from_utf8_lossy(&pay[3..10]);
    Some(Cpdlc {
        imi: String::from_utf8_lossy(&pay[..3]).into_owned(),
        ground: String::from_utf8_lossy(&s[st..at]).into_owned(),
        reg: reg.trim_matches(|c| c == '.' || c == ' ').to_string(),
        crc_ok,
        body_hex: crate::common::hex(&body),
    })
}

impl BitOut {
    pub(super) fn new(n: usize) -> BitOut {
        BitOut {
            b: vec![0; n],
            pos: 0,
        }
    }
    pub(super) fn put(&mut self, v: u32, k: usize) {
        for i in (0..k).rev() {
            if (v >> i) & 1 != 0 {
                self.b[self.pos >> 3] |= 0x80 >> (self.pos & 7);
            }
            self.pos += 1;
        }
    }
}

pub(super) fn to_field(r: i64, bits: u32) -> u32 {
    let lo = -(1i64 << (bits - 1));
    let hi = (1i64 << (bits - 1)) - 1;
    (r.clamp(lo, hi) as u32) & ((1u32 << bits) - 1)
}

pub(super) fn from_angle(mut deg: f64, bits: u32, msb: f64) -> u32 {
    if deg > 180.0 {
        deg -= 360.0;
    }
    to_field(
        (deg * (1u32 << (bits - 2)) as f64 / msb).round() as i64,
        bits,
    )
}

/// Basic report group (tag 7).
pub fn adsc_basic_group(lat: f64, lon: f64, alt_ft: i32, sec_past_hour: f64) -> Vec<u8> {
    let mut o = BitOut::new(10);
    o.put(from_angle(lat, 21, 90.0), 21);
    o.put(from_angle(lon, 21, 90.0), 21);
    o.put(to_field((alt_ft as f64 / 4.0).round() as i64, 16), 16);
    o.put(((sec_past_hour * 8.0).round() as u32) & 0x7FFF, 15);
    o.put((1 << 4) | (3 << 1) | 1, 7);
    let mut g = vec![7];
    g.extend(o.b);
    g
}

/// Flight id group (tag 12).
pub fn adsc_flight_id_group(id: &str) -> Vec<u8> {
    let mut o = BitOut::new(6);
    let b = id.as_bytes();
    for k in 0..8 {
        let c = b.get(k).map_or(b' ', |c| c.to_ascii_uppercase());
        o.put((c & 0x3F) as u32, 6);
    }
    let mut g = vec![12];
    g.extend(o.b);
    g
}

/// Earth reference group (tag 14).
pub fn adsc_earth_ref_group(track_deg: f64, ground_kt: f64, vs_fpm: i32) -> Vec<u8> {
    let mut o = BitOut::new(5);
    o.put(0, 1);
    o.put(from_angle(track_deg, 12, 90.0), 12);
    o.put(((ground_kt * 2.0).round() as u32) & 0x1FFF, 13);
    o.put(to_field((vs_fpm as f64 / 16.0).round() as i64, 12), 12);
    let mut g = vec![14];
    g.extend(o.b);
    g
}

/// The ACARS text of an ADS-C downlink: "/" ground address "." "ADS" registration, the groups and the CRC in hex.
pub fn adsc_text(ground: &str, reg: &str, groups: &[u8]) -> String {
    let r: String = reg.chars().take(7).collect();
    let head = format!("ADS{}{r}", ".".repeat(7 - r.len()));
    let mut buf = head.clone().into_bytes();
    buf.extend_from_slice(groups);
    let crc = !arinc_crc(&buf, 0xFFFF);
    format!("/{ground}.{head}{}{:04X}", crate::common::hex(groups), crc)
}

impl Reassembler {
    pub(super) fn key(m: &Msg) -> String {
        format!(
            "{}@{:06X}/{}/{}/{}",
            m.reg,
            m.src,
            m.label,
            m.from_air,
            m.msg_num.get(..3).unwrap_or("")
        )
    }

    /// One good ACARS block.
    pub fn feed(&mut self, m: Msg, t: f64) -> Fed {
        let k = Self::key(&m);
        let pos = self.held.iter().position(|h| h.0 == k);
        if m.acars_final {
            let Some(i) = pos else {
                return Fed::Single(Box::new(m));
            };
            let (_, _, mut parts) = self.held.remove(i);
            if parts
                .iter()
                .any(|p| p.block_id == m.block_id && p.acars_text == m.acars_text)
            {
                return Fed::Single(Box::new(m));
            }
            parts.push(m);
            return Fed::Joined(Box::new(join(parts, false)));
        }
        match pos {
            Some(i) => {
                let h = &mut self.held[i];
                if !h
                    .2
                    .iter()
                    .any(|p| p.block_id == m.block_id && p.acars_text == m.acars_text)
                    && h.2.len() < 32
                {
                    h.2.push(m);
                }
                h.1 = t;
            }
            None => {
                if self.held.len() >= 256 {
                    self.held.remove(0);
                }
                self.held.push((k, t, vec![m]));
            }
        }
        Fed::Held
    }

    /// Messages whose next block did not come in time, joined as incomplete.
    pub fn flush(&mut self, now: f64) -> Vec<Msg> {
        let mut out = Vec::new();
        let mut i = 0;
        while i < self.held.len() {
            if now - self.held[i].1 > REASM_TIMEOUT {
                let (_, _, parts) = self.held.remove(i);
                out.push(join(parts, true));
            } else {
                i += 1;
            }
        }
        out
    }

    pub fn clear(&mut self) {
        self.held.clear();
    }
}

pub(super) fn join(mut parts: Vec<Msg>, incomplete: bool) -> Msg {
    let n = parts.len() as u32;
    let text: String = parts.iter().map(|p| p.acars_text.as_str()).collect();
    let mut m = parts.pop().unwrap_or_default();
    m.acars_text = text;
    m.acars_blocks = n;
    m.acars_incomplete = incomplete;
    m.acars_final = true;
    reanalyse_joined(&mut m);
    m
}
