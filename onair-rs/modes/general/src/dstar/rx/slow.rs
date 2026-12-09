// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Slow data, GPS lines, the header repair and the end of a transmission.

use super::*;

impl DstarRx {
    pub(super) fn slow_block(&mut self, b: &[u8; 6]) {
        let typ = b[0] >> 4;
        match typ {
            0x4 => {
                let i = (b[0] & 0x0F) as usize;
                if i > 3 {
                    return;
                }
                // the slow data has no error coding, but the message is sent round and round: each character by a vote over the copies
                let v = &mut self.text_votes[i];
                if v.len() >= 9 {
                    v.remove(0);
                }
                let mut blk = [0u8; 5];
                blk.copy_from_slice(&b[1..6]);
                v.push(blk);
                for k in 0..5 {
                    let mut best = (0usize, b[1 + k]);
                    for c in v.iter() {
                        let n = v.iter().filter(|x| x[k] == c[k]).count();
                        if n > best.0 {
                            best = (n, c[k]);
                        }
                    }
                    self.text[5 * i + k] = best.1;
                }
                self.call.text_mask |= 1 << i;
                let mut s = String::new();
                for k in 0..4 {
                    for &c in &self.text[5 * k..5 * k + 5] {
                        s.push(
                            if self.call.text_mask & (1 << k) != 0 && (32..127).contains(&c) {
                                c as char
                            } else {
                                ' '
                            },
                        );
                    }
                }
                self.call.text = s.trim_end().to_owned();
            }
            0x3 => {
                let len = (b[0] & 0x0F).min(5) as usize;
                for &c in &b[1..1 + len] {
                    if c == b'$' && !self.gps_buf.is_empty() && self.gps_buf != b"$" {
                        // a new sentence: the last one lost its end in a missing block
                        let l = std::mem::take(&mut self.gps_buf);
                        self.gps_line(&l);
                    }
                    if c == b'\r' || c == b'\n' {
                        if !self.gps_buf.is_empty() {
                            let l = std::mem::take(&mut self.gps_buf);
                            self.gps_line(&l);
                        }
                    } else if self.gps_buf.len() < 200 {
                        self.gps_buf.push(c);
                    } else {
                        self.gps_buf.clear();
                    }
                }
            }
            0x5 => {
                let len = (b[0] & 0x0F).min(5) as usize;
                self.hdr_buf.extend_from_slice(&b[1..1 + len]);
                if self.hdr_buf.len() > 2 * HEADER_BYTES {
                    let cut = self.hdr_buf.len() - HEADER_BYTES;
                    self.hdr_buf.drain(..cut);
                }
                if self.hdr_buf.len() >= HEADER_BYTES {
                    let mut h = [0u8; HEADER_BYTES];
                    h.copy_from_slice(&self.hdr_buf[self.hdr_buf.len() - HEADER_BYTES..]);
                    if let Some(hd) = header_unpack(&h) {
                        self.hdr_buf.clear();
                        if self.call.header.is_none() {
                            self.apply_header(hd, true);
                        }
                    }
                }
            }
            0xC => self.call.squelch = Some(b[1]),
            _ => {
                if b[0] != 0x66 && self.call.other.len() < 8 {
                    let hex: Vec<String> = b.iter().map(|x| format!("{x:02X}")).collect();
                    let h = hex.join(" ");
                    if !self.call.other.contains(&h) {
                        self.call.other.push(h);
                    }
                }
            }
        }
    }

    pub(super) fn gps_line(&mut self, line: &[u8]) {
        let mut f = Fix::default();
        let mut call = vec![0u8; line.len()];
        let mut comment = vec![0u8; line.len()];
        let ok = if line.starts_with(b"$$") {
            let (o, t) = gps::parse_dprs(line, &mut f, &mut call, &mut comment);
            if o == Outcome::Parsed {
                self.call.dprs_call = String::from_utf8_lossy(&call[..t.call_len]).into_owned();
                self.call.dprs_comment =
                    String::from_utf8_lossy(&comment[..t.comment_len]).into_owned();
            }
            o == Outcome::Parsed
        } else {
            gps::parse_nmea(line, &mut f) == Outcome::Parsed
        };
        self.call.gps = line
            .iter()
            .filter(|c| (32..127).contains(*c))
            .map(|&c| c as char)
            .collect();
        if !ok {
            return;
        }
        // GGA and RMC of one fix come together: merge them
        match &mut self.call.fix {
            Some(q) if (q.lat - f.lat).abs() < 1e-5 && (q.lon - f.lon).abs() < 1e-5 => {
                if f.alt_valid {
                    q.alt_m = f.alt_m;
                    q.alt_valid = true;
                }
                if f.vel_valid {
                    q.speed_kmh = f.speed_kmh;
                    q.course = f.course;
                    q.vel_valid = true;
                }
                q.aprs |= f.aprs;
            }
            _ => self.call.fix = Some(f),
        }
    }

    pub(super) fn begin_tx(&mut self) {
        self.tx_on = true;
        self.call = Call::default();
        self.hdr_err = 0;
        self.hdr_bits = 0;
        self.sync_err = 0;
        self.sync_bits = 0;
        self.call_pwr = 0.0;
        self.half1 = None;
        self.text = [b' '; 20];
        self.text_votes = Default::default();
        self.gps_buf.clear();
        self.hdr_buf.clear();
    }

    pub(super) fn apply_header(&mut self, h: Header, from_slow: bool) {
        for f in [&h.rpt2, &h.rpt1, &h.ur, &h.my] {
            let p = format!("{f:8}");
            if !p.trim().is_empty() && !self.heard.contains(&p) {
                self.heard.push(p);
                if self.heard.len() > 64 {
                    self.heard.remove(0);
                }
            }
        }
        self.call.header = Some(h);
        self.call.header_from_slow = from_slow;
    }

    /// A header whose CRC failed, with callsign fields replaced by heard ones within two characters: the unique best that passes.
    pub(in super::super) fn repair(&self, raw: &[u8; HEADER_BYTES]) -> Option<Header> {
        if self.heard.is_empty() {
            return None;
        }
        const FIELDS: [usize; 4] = [3, 11, 19, 27];
        let mut opts: Vec<Vec<(Vec<u8>, usize)>> = Vec::new();
        for &pos in &FIELDS {
            let f = &raw[pos..pos + 8];
            let mut o = vec![(f.to_vec(), 0)];
            let mut near: Vec<(Vec<u8>, usize)> = self
                .heard
                .iter()
                .map(|h| {
                    let d = h.bytes().zip(f).filter(|(a, b)| a != *b).count();
                    (h.as_bytes().to_vec(), d)
                })
                .filter(|(_, d)| (1..=2).contains(d))
                .collect();
            near.sort_by_key(|x| x.1);
            near.truncate(3);
            o.extend(near);
            opts.push(o);
        }
        let mut best: Option<(usize, Header)> = None;
        let mut ties = 0;
        let mut idx = [0usize; 4];
        loop {
            let mut buf = *raw;
            let mut total = 0;
            for k in 0..4 {
                let (t, s) = &opts[k][idx[k]];
                buf[FIELDS[k]..FIELDS[k] + 8].copy_from_slice(t);
                total += s;
            }
            if (1..=6).contains(&total)
                && let Some(h) = header_unpack(&buf)
            {
                match &best {
                    Some((b, _)) if total > *b => {}
                    Some((b, _)) if total == *b => ties += 1,
                    _ => {
                        best = Some((total, h));
                        ties = 0;
                    }
                }
            }
            let mut k = 0;
            while k < 4 {
                idx[k] += 1;
                if idx[k] < opts[k].len() {
                    break;
                }
                idx[k] = 0;
                k += 1;
            }
            if k == 4 {
                break;
            }
        }
        if ties > 0 { None } else { best.map(|b| b.1) }
    }

    pub(super) fn end_tx(&mut self, end_seen: bool) {
        self.voice.end_call();
        self.vpend.clear();
        self.mode = Mode::Search;
        self.hc = None;
        self.dc_ = None;
        self.syncs.clear();
        if !self.tx_on {
            return;
        }
        self.tx_on = false;
        let mut c = std::mem::take(&mut self.call);
        c.end_seen = end_seen;
        if c.header.is_none() && c.sync_ok == 0 {
            return; // nothing that checked: not a call
        }
        let mut sum = match &c.header {
            Some(h) => {
                let mut s = h.my.clone();
                if !h.sfx.trim().is_empty() {
                    s += &format!("/{}", h.sfx);
                }
                s += &format!(" -> {}", h.ur);
                if !h.rpt1.trim().is_empty() || !h.rpt2.trim().is_empty() {
                    s += &format!(" via {} / {}", h.rpt1, h.rpt2);
                }
                s
            }
            None if c.late => "? (late entry, no header)".to_owned(),
            None => "? (header not decoded)".to_owned(),
        };
        if !c.text.is_empty() {
            sum += &format!(": {}", c.text);
        }
        let mut d = Decode::new(ID, sum)
            .field("voice_frames", c.voice_frames)
            .field(
                "duration_s",
                format!("{:.2}", f64::from(c.voice_frames) * 0.02),
            )
            .field("ber_pct", format!("{:.2}", c.ber_pct))
            .field(
                "end",
                if c.end_seen {
                    "end pattern"
                } else {
                    "signal lost"
                },
            );
        if let Some(h) = &c.header {
            d = d
                .field("my", &h.my)
                .field("suffix", &h.sfx)
                .field("ur", &h.ur)
                .field("rpt1", &h.rpt1)
                .field("rpt2", &h.rpt2)
                .field("flags", flag_text(&h.flag));
            if c.header_from_slow {
                d = d.field("header", "from the slow data");
            }
            if c.header_repaired {
                d = d.field("header", "repaired from heard callsigns");
            }
        }
        if c.late {
            d = d.field("late_entry", "true");
        }
        if !c.text.is_empty() {
            d = d.field("text", &c.text);
        }
        if let Some(s) = c.squelch {
            d = d.field("squelch_code", s);
        }
        if !c.gps.is_empty() {
            d = d.field("gps", &c.gps);
        }
        for o in &c.other {
            d = d.field("slow_data", o);
        }
        if let Some(f) = c.fix {
            if !c.dprs_call.is_empty() {
                d = d
                    .field("dprs_call", &c.dprs_call)
                    .field("dprs_comment", &c.dprs_comment);
            }
            if f.alt_valid {
                d = d.field("altitude_m", format!("{:.1}", f.alt_m));
            }
            if f.vel_valid {
                d = d
                    .field("speed_kmh", format!("{:.1}", f.speed_kmh))
                    .field("course", f.course);
            }
            d = d.at(f.lat, f.lon);
        }
        self.pending.push(d);
        self.decodes += 1;
    }
}
