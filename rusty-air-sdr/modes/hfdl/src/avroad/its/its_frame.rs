// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// `p` at the ItsPduHeader: SPATEM, MAPEM, IVIM, CPM or VAM; `None` for any other message id.
pub fn its_message_parse(p: &[u8]) -> Option<ItsMsg> {
    if p.len() < 6 {
        return None;
    }
    let mut u = Uper::new(p);
    let proto = u.get(8);
    let msg = u.get(8);
    let station = u.get(32) as u32;
    if !(1..=3).contains(&proto) {
        return None;
    }
    let kind = match msg {
        4 => "SPATEM",
        5 => "MAPEM",
        6 => "IVIM",
        14 => "CPM",
        16 => "VAM",
        _ => return None,
    };
    let mut o = ItsMsg {
        kind,
        station,
        ..ItsMsg::default()
    };
    let s = match msg {
        4 => spat(&mut u),
        5 => map_data(&mut u, &mut o),
        6 => ivi(&mut u),
        _ => cpm_vam(&mut u, msg, &mut o),
    };
    if s.is_empty() || u.bad {
        o.header_only = true;
        o.has_pos = false;
        o.text = "header only (payload not readable)".into();
    } else {
        o.text = s;
    }
    Some(o)
}

/// `p` at the start of the MessageFrame (messageId 20, UPER).
pub fn bsm_parse(p: &[u8]) -> Option<Bsm> {
    let n = p.len();
    if n < 40 || p[0] != 0x00 || p[1] != 0x14 {
        return None;
    }
    let mut len = p[2] as usize;
    let mut at = 3;
    if len & 0x80 != 0 {
        if len & 0x40 == 0 {
            len = ((len & 0x3F) << 8) | p[3] as usize;
            at = 4;
        } else {
            return None;
        }
    }
    if len < 30 || at + len > n {
        return None;
    }
    let mut b = Uper::new(&p[at..at + len]);
    b.get(3);
    if !b.have(7 + 32 + 16 + 31 + 32 + 16 + 32 + 3 + 13 + 16) {
        return None;
    }
    let msg_cnt = b.get(7) as u32;
    let id = b.get(32) as u32;
    b.get(16);
    let lat = (b.get(31) as i64 - 900000000) as i32;
    let lon = (b.get(32) as i64 - 1799999999) as i32;
    let elev = b.get(16) as i32 - 4096;
    b.get(32);
    b.get(3);
    let speed = b.get(13) as u32;
    let heading = b.get(15) as u32; // the published example fixes this at 15 bits
    Some(Bsm {
        msg_cnt,
        id,
        lat,
        lon,
        elev,
        speed,
        heading,
    })
}

/// `p` at the ItsPduHeader.
pub fn cam_parse(p: &[u8]) -> Option<Cam> {
    if p.len() < 28 {
        return None;
    }
    let mut b = Uper::new(p);
    let protocol = b.get(8) as u32;
    let msg = b.get(8);
    let station = b.get(32) as u32;
    if msg != 2 || !(1..=3).contains(&protocol) {
        return None;
    }
    b.get(16);
    b.get(3);
    b.get(1);
    let station_type = b.get(8) as i32;
    let lat = (b.get(31) as i64 - 900000000) as i32;
    let lon = (b.get(32) as i64 - 1800000000) as i32;
    Some(Cam {
        station,
        protocol,
        station_type,
        lat,
        lon,
    })
}

/// An 802.11 data frame (MPDU without FCS); `None` when it is not WSMP or GeoNetworking.
pub fn its_frame(m: &[u8]) -> Option<ItsFrame> {
    let n = m.len();
    if n < 28 || (m[0] & 0x0C) != 0x08 {
        return None;
    }
    let h = 24 + if m[0] & 0x80 != 0 { 2 } else { 0 };
    if n < h + 8 || m[h] != 0xAA || m[h + 1] != 0xAA {
        return None;
    }
    let eth = ((m[h + 6] as u16) << 8) | m[h + 7] as u16;
    let q = &m[h + 8..];
    let l = q.len();
    let mut f = ItsFrame::default();
    if eth == 0x88DC {
        for i in 0..(l + 1).saturating_sub(40) {
            if q[i] == 0x00
                && q[i + 1] == 0x14
                && let Some(b) = bsm_parse(&q[i..])
            {
                f.kind = "BSM".into();
                f.id = format!("{:08X}", b.id);
                f.motion.speed_ms = if b.speed >= 8191 {
                    None
                } else {
                    Some(b.speed as f32 * 0.02)
                };
                f.motion.heading_deg = if b.heading >= 28801 {
                    None
                } else {
                    Some(b.heading as f32 * 0.0125)
                };
                if b.lat != 900000001 && b.lon != 1800000001 {
                    f.pos = Some((b.lat as f64 * 1e-7, b.lon as f64 * 1e-7));
                }
                f.text = format!(
                    "message {}, elevation {:.1} m, speed {:.1} m/s, heading {:.1}",
                    b.msg_cnt,
                    b.elev as f64 * 0.1,
                    b.speed as f64 * 0.02,
                    b.heading as f64 * 0.0125
                );
                return Some(f);
            }
        }
        f.kind = "WSMP".into();
        f.id = "-".into();
        f.text = format!("{l} bytes, no BSM found");
        return Some(f);
    }
    if eth == 0x8947 {
        for i in 0..(l + 1).saturating_sub(14) {
            if q[i] != 0x07 {
                continue;
            }
            if i + 34 <= l
                && q[i + 1] == 0xD1
                && let Some(c) = cam_parse(&q[i + 4..])
            {
                f.kind = "CAM".into();
                f.id = c.station.to_string();
                f.motion.station_type = Some(c.station_type);
                if c.lat != 900000001 {
                    f.pos = Some((c.lat as f64 * 1e-7, c.lon as f64 * 1e-7));
                }
                f.text = format!("station type {}", station_type_name(c.station_type));
                return Some(f);
            }
            if (0xD3..=0xE4).contains(&q[i + 1])
                && let Some(im) = its_message_parse(&q[i + 4..])
            {
                f.kind = im.kind.into();
                f.id = im.station.to_string();
                if im.has_pos {
                    f.pos = Some((im.lat, im.lon));
                }
                f.text = im.text;
                return Some(f);
            }
            if q[i + 1] == 0xD2 {
                f.kind = "DENM".into();
                f.id = "-".into();
                f.text = "hazard warning (counted, not decoded)".into();
                return Some(f);
            }
        }
        f.kind = "GeoNetworking".into();
        f.id = "-".into();
        f.text = format!("{l} bytes, no CAM found");
        return Some(f);
    }
    None
}

impl Its {
    pub fn new(fs: f64) -> Its {
        let mut rx = OfdmRx::new(fs);
        rx.allow_qpsk = true;
        Its {
            rx,
            frames: 0,
            msgs: 0,
        }
    }
}

impl Dec for Its {
    fn feed(&mut self, x: &[Complex32], s: &mut Sink) {
        for (m, info) in self.rx.feed(x) {
            self.frames += 1;
            let Some(f) = its_frame(&m) else {
                s.energy();
                continue;
            };
            self.msgs += 1;
            s.good(info.snr_db, info.cfo_hz);
            s.row_motion(&f.kind, &f.id, &f.text, info.rssi_db, f.pos, f.motion);
        }
    }
    fn reset(&mut self) {
        self.rx.reset();
    }
    fn fill(&self, t: &mut Facts) {
        t.headline = if self.frames > 0 {
            format!("{} safety messages", self.msgs)
        } else {
            "listening on the 10 MHz ITS channel".into()
        };
        let s = &self.rx.st;
        t.fact(
            "frames",
            format!("{} with a good checksum, {} bad", s.frames_ok, s.frames_bad),
        );
        t.fact(
            "note",
            "J2735 layout checked against a published example; CAM against the public ETSI ASN.1",
        );
    }
}

/// An 802.11 QoS data frame with LLC / SNAP and `eth`.
pub fn data_frame(eth: u16, body: &[u8]) -> Vec<u8> {
    let mut f = vec![0u8; 26];
    f[0] = 0x88;
    for i in 0..6 {
        f[4 + i] = 0xFF;
        f[10 + i] = 0x10 + i as u8;
        f[16 + i] = 0xFF;
    }
    f.extend([0xAA, 0xAA, 0x03, 0, 0, 0, (eth >> 8) as u8, eth as u8]);
    f.extend_from_slice(body);
    f
}

/// A CAM with its BTP header.
pub fn cam_bytes(station: u32, lat: f64, lon: f64) -> Vec<u8> {
    let mut v = vec![0x07, 0xD1, 0, 0, 2, 2];
    v.extend(station.to_be_bytes());
    v.extend([0x12, 0x34]);
    let la = (lat * 1e7 + 900000000.0).round() as u64;
    let lo = (lon * 1e7 + 1800000000.0).round() as u64;
    let mut bits = Vec::new();
    // bits past the 64 of a u64 are zero (a plain `>>` of 64 or more panics in debug)
    let mut put = |x: u64, n: u32| {
        (0..n)
            .rev()
            .for_each(|i| bits.push((x.checked_shr(i).unwrap_or(0) & 1) as u8))
    };
    put(0, 3);
    put(0, 1);
    put(5, 8);
    put(la, 31);
    put(lo, 32);
    put(0, 200);
    v.extend(
        bits.chunks_exact(8)
            .map(|c| c.iter().fold(0u8, |a, &b| (a << 1) | b)),
    );
    v
}

/// The BSM and CAM test frames (MPDUs without FCS).
pub fn test_frames() -> Vec<Vec<u8>> {
    let real = unhex(BSM_EXAMPLE);
    let mut wsm = vec![0x03, 0x00, 0x20, 0x00, real.len() as u8];
    wsm.extend(&real);
    let mut g = vec![0x11u8; 40];
    g.extend(cam_bytes(0xCAFE01, 54.68, 25.28));
    vec![data_frame(0x88DC, &wsm), data_frame(0x8947, &g)]
}

/// The frames as 802.11p PPDUs at 10 Msps, with gaps.
pub fn its_scene(fs: f64, mpdus: &[Vec<u8>], qpsk: bool) -> Vec<Complex32> {
    use super::super::ofdm80211::{crc32, tx_ppdu};
    let mut x = vec![Complex32::default(); (fs * 0.001) as usize];
    for m in mpdus {
        let mut f = m.clone();
        f.extend(crc32(m).to_le_bytes());
        x.extend(tx_ppdu(&f, 0x5D, qpsk));
        x.resize(x.len() + (fs * 0.0008) as usize, Complex32::default());
    }
    x
}
