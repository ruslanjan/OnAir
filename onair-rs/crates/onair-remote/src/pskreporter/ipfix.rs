// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn p16(o: &mut Vec<u8>, v: u16) {
    o.extend_from_slice(&v.to_be_bytes());
}

fn p32(o: &mut Vec<u8>, v: u32) {
    o.extend_from_slice(&v.to_be_bytes());
}

fn pstr(o: &mut Vec<u8>, s: &str) {
    let b = &s.as_bytes()[..s.len().min(254)];
    o.push(b.len() as u8);
    o.extend_from_slice(b);
}

fn pad4(o: &mut Vec<u8>, start: usize) {
    while !(o.len() - start).is_multiple_of(4) {
        o.push(0);
    }
}

fn set_len(o: &mut [u8], start: usize) {
    let n = (o.len() - start) as u16;
    o[start + 2..start + 4].copy_from_slice(&n.to_be_bytes());
}

/// An enterprise field specifier: 0x8000 | id, length, enterprise 30351.
fn field(o: &mut Vec<u8>, id: u16, len: u16) {
    p16(o, 0x8000 | id);
    p16(o, len);
    p32(o, 30351);
}

fn templates(o: &mut Vec<u8>) {
    let a = o.len();
    p16(o, 3);
    p16(o, 0);
    p16(o, RECEIVER_TEMPLATE_ID);
    p16(o, 4);
    p16(o, 1);
    for id in [2, 4, 8, 9] {
        field(o, id, 0xFFFF);
    }
    p16(o, 0);
    set_len(o, a);
    let b = o.len();
    p16(o, 2);
    p16(o, 0);
    p16(o, SENDER_TEMPLATE_ID);
    p16(o, 7);
    field(o, 1, 0xFFFF);
    field(o, 5, 4);
    field(o, 6, 1);
    field(o, 10, 0xFFFF);
    field(o, 11, 1);
    field(o, 3, 0xFFFF);
    p16(o, 0x96); // flowStartSeconds
    p16(o, 4);
    set_len(o, b);
}

fn sender_record(s: &Spot) -> Vec<u8> {
    let mut r = Vec::new();
    pstr(&mut r, &s.call);
    p32(&mut r, s.freq_hz);
    r.push(s.snr.clamp(-128, 127) as i8 as u8);
    pstr(&mut r, &s.mode);
    r.push(1);
    pstr(&mut r, &s.locator);
    p32(&mut r, s.time as u32);
    r
}

/// One datagram: header, the two templates (`with_templates`), the receiver
/// record and as many spots from `first` as fit in [`MAX_PACKET`]. Gives how
/// many spots went in (0: a receiver update only).
#[allow(clippy::too_many_arguments)]
pub fn encode_packet(
    o: &mut Vec<u8>,
    rx: &Receiver,
    spots: &[Spot],
    first: usize,
    now: i64,
    seq: u32,
    stream_id: u32,
    with_templates: bool,
) -> usize {
    o.clear();
    p16(o, 0x000A);
    p16(o, 0);
    p32(o, now as u32);
    p32(o, seq);
    p32(o, stream_id);
    if with_templates {
        templates(o);
    }
    let r0 = o.len();
    p16(o, RECEIVER_TEMPLATE_ID);
    p16(o, 0);
    pstr(o, &rx.call);
    pstr(o, &rx.locator);
    pstr(o, &rx.software);
    pstr(o, &rx.antenna);
    pad4(o, r0);
    set_len(o, r0);
    let mut used = 0;
    if first < spots.len() {
        let s0 = o.len();
        p16(o, SENDER_TEMPLATE_ID);
        p16(o, 0);
        for s in &spots[first..] {
            let r = sender_record(s);
            if o.len() + r.len() + 3 > MAX_PACKET {
                break;
            }
            o.extend_from_slice(&r);
            used += 1;
        }
        if used == 0 {
            o.truncate(s0);
        } else {
            pad4(o, s0);
            set_len(o, s0);
        }
    }
    let n = o.len() as u16;
    o[2..4].copy_from_slice(&n.to_be_bytes());
    used
}

/// Read a datagram that [`encode_packet`] wrote (for the tests).
pub fn decode_packet(d: &[u8]) -> Option<Decoded> {
    let g16 = |p: usize| u16::from_be_bytes([d[p], d[p + 1]]) as usize;
    let g32 = |p: usize| u32::from_be_bytes([d[p], d[p + 1], d[p + 2], d[p + 3]]);
    let n = d.len();
    if n < 16 || g16(0) != 10 || g16(2) != n {
        return None;
    }
    let mut out = Decoded {
        time: i64::from(g32(4)),
        seq: g32(8),
        stream_id: g32(12),
        ..Decoded::default()
    };
    let str_at = |q: &mut usize, end: usize| -> Option<String> {
        if *q >= end {
            return None;
        }
        let l = d[*q] as usize;
        *q += 1;
        if *q + l > end {
            return None;
        }
        let s = String::from_utf8_lossy(&d[*q..*q + l]).into_owned();
        *q += l;
        Some(s)
    };
    let mut p = 16;
    while p + 4 <= n {
        let (id, len) = (g16(p), g16(p + 2));
        if len < 4 || p + len > n {
            return None;
        }
        let end = p + len;
        if id == 2 || id == 3 {
            out.has_templates = true;
        } else if id == RECEIVER_TEMPLATE_ID as usize {
            let mut q = p + 4;
            out.rx.call = str_at(&mut q, end)?;
            out.rx.locator = str_at(&mut q, end)?;
            out.rx.software = str_at(&mut q, end)?;
            out.rx.antenna = str_at(&mut q, end)?;
        } else if id == SENDER_TEMPLATE_ID as usize {
            let mut q = p + 4;
            // A record has 13 bytes or more; the rest is padding.
            while end - q >= 12 {
                let call = str_at(&mut q, end)?;
                if q + 5 > end {
                    return None;
                }
                let freq_hz = g32(q);
                q += 4;
                let snr = i32::from(d[q] as i8);
                q += 1;
                let mode = str_at(&mut q, end)?;
                if q >= end {
                    return None;
                }
                q += 1; // informationSource
                let locator = str_at(&mut q, end)?;
                if q + 4 > end {
                    return None;
                }
                let time = i64::from(g32(q));
                q += 4;
                out.spots.push(Spot {
                    call,
                    locator,
                    mode,
                    freq_hz,
                    snr,
                    time,
                });
            }
        } else {
            return None;
        }
        p = end;
    }
    (p == n).then_some(out)
}

/// 3..=12 characters of A-Z, 0-9 and '/', with a digit and a letter.
pub fn valid_callsign(c: &str) -> bool {
    (3..=12).contains(&c.len())
        && c.bytes()
            .all(|b| b.is_ascii_digit() || b.is_ascii_uppercase() || b == b'/')
        && c.bytes().any(|b| b.is_ascii_digit())
        && c.bytes().any(|b| b.is_ascii_uppercase())
}

/// A Maidenhead locator of 4, 6 or 8 characters.
pub fn valid_locator(l: &str) -> bool {
    let b = l.as_bytes();
    matches!(b.len(), 4 | 6 | 8)
        && b.iter().enumerate().all(|(i, &c)| match i {
            0 | 1 => (b'A'..=b'R').contains(&c),
            4 | 5 => c.is_ascii_alphabetic() && (b'a'..=b'x').contains(&c.to_ascii_lowercase()),
            _ => c.is_ascii_digit(),
        })
}

/// CW or PSK text: the call follows "DE " (the sender, not a station that
/// the text only names).
pub fn sends_in_text(text: &str, call: &str) -> bool {
    let k = format!("DE {call}");
    let t = text.as_bytes();
    let mut from = 0;
    while let Some(i) = text[from..].find(&k) {
        let p = from + i;
        let e = p + k.len();
        let before = p == 0 || t[p - 1] == b' ' || t[p - 1] == b'\n';
        let after = e == t.len() || matches!(t[e], b' ' | b'\n' | b'\r');
        if before && after {
            return true;
        }
        from = p + 1;
    }
    false
}

impl Default for Batcher {
    fn default() -> Self {
        Batcher::new(300, 60, 600)
    }
}

impl Batcher {
    pub fn new(interval_s: i64, max_spots: usize, dedupe_s: i64) -> Batcher {
        Batcher {
            interval: interval_s,
            max: max_spots.max(1),
            dedupe: dedupe_s,
            v: Vec::new(),
            seen: Vec::new(),
            last: 0,
        }
    }

    /// False when it is a duplicate, empty, or too many wait.
    pub fn add(&mut self, s: &Spot, now: i64) -> bool {
        if s.call.is_empty() || s.freq_hz == 0 || self.v.len() >= MAX_PENDING {
            return false;
        }
        let key = format!("{}|{}|{}", s.call, s.mode, s.freq_hz / 100_000);
        let d = self.dedupe;
        self.seen.retain(|(_, t)| now - t < d);
        if self.seen.iter().any(|(k, _)| *k == key) {
            return false;
        }
        self.seen.push((key, now));
        if self.v.is_empty() {
            self.last = now;
        }
        self.v.push(s.clone());
        true
    }

    pub fn due(&self, now: i64) -> bool {
        !self.v.is_empty() && (self.v.len() >= self.max || now - self.last >= self.interval)
    }

    /// The waiting spots; the interval starts again.
    pub fn take(&mut self, now: i64) -> Vec<Spot> {
        self.last = now;
        std::mem::take(&mut self.v)
    }

    pub fn pending(&self) -> usize {
        self.v.len()
    }
}
