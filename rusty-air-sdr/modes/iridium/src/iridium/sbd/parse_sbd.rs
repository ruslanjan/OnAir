// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Format knowledge about IDA reassembly and SBD headers as documented by iridium-toolkit (no code copied); not checked against a
// real recording. SafetyCast: the message layer (C codes, text, NNNN) is from the published manual; that it travels in the
// payload of SBD packets is INFERRED and unverified on air, as in the C++.

use super::*;

impl IdaAssembler {
    pub fn reset(&mut self) {
        self.open.clear();
    }
    pub fn feed(&mut self, f: &Frame, downlink: bool, freq_hz: f64, t: f64) -> Vec<IdaPacket> {
        let mut out = Vec::new();
        let mut i = 0;
        while i < self.open.len() {
            if t > self.open[i].last_t + 1.0 {
                let mut o = self.open.remove(i);
                o.p.complete = false;
                out.push(o.p);
            } else {
                i += 1;
            }
        }
        if f.ftype != FrameType::Ida || !f.ok || f.ida_ctr < 0 {
            return out;
        }
        let bytes = unhex(&f.hex);
        for i in 0..self.open.len() {
            let o = &mut self.open[i];
            if (freq_hz - o.last_f).abs() < 260.0
                && t >= o.last_t
                && t <= o.last_t + 0.28
                && (o.ctr + 1) % 8 == f.ida_ctr
                && o.p.downlink == downlink
            {
                if o.p.data.len() < 4096 {
                    o.p.data.extend_from_slice(&bytes);
                }
                o.p.fragments += 1;
                o.ctr = f.ida_ctr;
                o.last_t = t;
                o.last_f = freq_hz;
                if !f.ida_cont {
                    out.push(self.open.remove(i).p);
                }
                return out;
            }
        }
        if f.ida_ctr != 0 {
            return out; // a middle part whose start was missed
        }
        let p = IdaPacket {
            data: bytes,
            downlink,
            time_sec: t,
            freq_hz,
            fragments: 1,
            complete: true,
        };
        if !f.ida_cont {
            out.push(p);
        } else if self.open.len() < 64 {
            self.open.push(Open {
                p,
                ctr: 0,
                last_t: t,
                last_f: freq_hz,
            });
        }
        out
    }
}

pub(super) fn acars_crc(d: &[u8]) -> u16 {
    rusty_air_sdr_acars::crc::crc(d, 0)
}

/// sbd.py: the type bytes, the header that follows (29 bytes after 0x0600; 7 or 5 after 0x76xx depending on its first byte
/// 0x26 / 0x20), then an optional message header 0x10 len count; ACARS when the rest starts with 0x01.
pub fn parse_sbd(pk: &[u8], downlink: bool) -> Option<Sbd> {
    if pk.len() < 3 || !(pk[0] == 0x76 || (pk[0] == 0x06 && pk[1] == 0x00)) {
        return None;
    }
    let t = ((pk[0] as i32) << 8) | pk[1] as i32;
    if ![0x0600, 0x760c, 0x760d, 0x760e, 0x7608, 0x7609, 0x760a].contains(&t) {
        return None;
    }
    let mut p = 2;
    if t == 0x0600 {
        if pk.len() < p + 29 {
            return None;
        }
        p += 29;
    } else if p < pk.len() && pk[p] == 0x26 {
        p += 7;
    } else if p < pk.len() && pk[p] == 0x20 {
        p += 5;
    }
    if pk.len() > p + 3 && pk[p] == 0x10 {
        p += 3;
    }
    if p >= pk.len() {
        return None;
    }
    let mut r = Sbd {
        sbd_type: t,
        header: pk[..p].to_vec(),
        payload: pk[p..].to_vec(),
        acars: None,
    };
    let d = &r.payload;
    if d.len() >= 13 && d[0] == 0x01 {
        let mut a = SbdAcars {
            mode: (d[1] & 0x7f) as char,
            reg: printable7(&d[2..9]),
            ack: (d[9] & 0x7f) as char,
            label: printable7(&d[10..12]),
            block_id: (d[12] & 0x7f) as char,
            ..Default::default()
        };
        let b0 = 13;
        let mut e = d.len();
        let is_suf = |i: usize| {
            let c = d[i] & 0x7f;
            c == 0x03 || c == 0x17
        };
        let crc_good = |suf: usize| {
            if suf + 3 > d.len() {
                return false;
            }
            let mut v = d[1..suf + 3].to_vec();
            if acars_crc(&v) == 0 {
                return true;
            }
            for c in v.iter_mut() {
                *c &= 0x7f;
            }
            let n = v.len();
            v[n - 1] = d[suf + 2];
            v[n - 2] = d[suf + 1];
            acars_crc(&v) == 0
        };
        let mut suf = None;
        for back in [3usize, 4] {
            if d.len() >= b0 + back && is_suf(d.len() - back) && crc_good(d.len() - back) {
                suf = Some(d.len() - back);
                a.crc = 1;
                break;
            }
        }
        if suf.is_none() {
            if e > b0 && is_suf(e - 1) {
                suf = Some(e - 1);
            } else if e >= b0 + 3 && is_suf(e - 3) {
                suf = Some(e - 3);
                a.crc = 2;
            } else if e >= b0 + 4 && is_suf(e - 4) && (d[e - 1] & 0x7f) == 0x7f {
                suf = Some(e - 4);
                a.crc = 2;
            }
        }
        if let Some(s) = suf {
            if (d[s] & 0x7f) == 0x17 {
                a.more = true;
            }
            e = s;
            let any = d[1..=s].iter().any(|&c| c & 0x80 != 0);
            let bad = d[1..=s].iter().any(|&c| c.count_ones() & 1 == 0);
            a.parity = if !any {
                0
            } else if bad {
                2
            } else {
                1
            };
        }
        let mut b = b0;
        if e > b && (d[b] & 0x7f) == 0x02 {
            b += 1;
            if !downlink && e >= b + 10 {
                a.seq = printable7(&d[b..b + 4]);
                a.flight = printable7(&d[b + 4..b + 10]);
                b += 10;
            }
            a.text = printable7(&d[b..e]);
        }
        r.acars = Some(a);
    }
    Some(r)
}

/// Test signal builder: an ACARS block as an SBD packet (type 0x7608 to the aircraft, 0x7609 from it).
pub fn build_sbd_acars(
    reg: &str,
    label: &str,
    block_id: u8,
    text: &str,
    from_aircraft: bool,
    flight: &str,
    crc: bool,
) -> Vec<u8> {
    let par = |c: u8| {
        let c = c & 0x7f;
        if c.count_ones() & 1 == 1 { c } else { c | 0x80 }
    };
    let mut a = vec![0x01u8];
    a.push(par(b'2'));
    let mut r = reg.as_bytes().to_vec();
    r.truncate(7);
    while r.len() < 7 {
        r.insert(0, b'.');
    }
    a.extend(r.iter().map(|&c| par(c)));
    a.push(par(0x15));
    let l = label.as_bytes();
    a.push(par(*l.first().unwrap_or(&b'_')));
    a.push(par(*l.get(1).unwrap_or(&b'_')));
    a.push(par(block_id));
    a.push(par(0x02));
    if from_aircraft {
        let mut s = b"M01A".to_vec();
        let mut f = flight.as_bytes().to_vec();
        f.resize(6, b' ');
        s.extend(f);
        a.extend(s.iter().map(|&c| par(c)));
    }
    a.extend(text.bytes().map(par));
    a.push(par(0x03));
    if crc {
        let c = acars_crc(&a[1..]);
        a.push((c & 0xff) as u8);
        a.push((c >> 8) as u8);
        a.push(0x7f);
    }
    let ty = if from_aircraft { 0x09 } else { 0x08 };
    let mut p = vec![
        0x76,
        ty,
        0x20,
        0,
        0,
        0,
        0,
        0x10,
        a.len().min(255) as u8,
        0x01,
    ];
    p.extend(a);
    p
}

/// The packet cut into IDA payloads of at most 20 bytes.
pub fn split_ida(packet: &[u8]) -> Vec<Vec<u8>> {
    packet.chunks(20).map(|c| c.to_vec()).collect()
}

/// Registration kinds: 0 none, 1 tail number, 2 24-bit ICAO address in hex, 3 other.
pub fn acars_reg(raw: &str) -> (i32, String, u32) {
    let s: String = raw
        .trim_start_matches('.')
        .chars()
        .filter(|c| *c != ' ' && *c != '?' && c.is_ascii_graphic())
        .map(|c| c.to_ascii_uppercase())
        .collect();
    let s = s.trim_end_matches('.').to_string();
    if s.is_empty() {
        return (0, s, 0);
    }
    if s.len() == 6 && s.chars().all(|c| c.is_ascii_hexdigit()) {
        let icao = u32::from_str_radix(&s, 16).unwrap_or(0);
        return (2, s, icao);
    }
    let ok = (2..=7).contains(&s.len()) && s.chars().all(|c| c.is_ascii_alphanumeric() || c == '-');
    (if ok { 1 } else { 3 }, s, 0)
}
