// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl AeroCore {
    pub(super) fn logon(&mut self, l: Logon, ci: usize, out: &mut RxOutput) {
        let now = self.now();
        if self
            .logons
            .iter()
            .rev()
            .take_while(|e| now - e.0 <= 30.0)
            .any(|e| e.1 == l)
        {
            self.repeats += 1;
            return;
        }
        self.logons.push_back((now, l, ci));
        while self.logons.len() > MAX_LOGONS {
            self.logons.pop_front();
        }
        self.logons_total += 1;
        let a = self.plane(l.aes_id, "");
        a.logged_on = Some(l.logon);
        a.last_heard = now;
        let reg = a.reg.clone();
        let what = if l.logon { "logon" } else { "logoff" };
        let d = Decode::new(
            self.id,
            format!(
                "Aero {what}: AES {:06X}{} GES {}",
                l.aes_id,
                if reg.is_empty() {
                    String::new()
                } else {
                    format!(" ({reg})")
                },
                l.ges_id
            ),
        )
        .field("type", what)
        .field("aes", format!("{:06X}", l.aes_id))
        .field("ges", l.ges_id);
        self.push(out, d);
    }

    pub(super) fn note_system(&mut self, s: &su::Su, out: &mut RxOutput) {
        let si = parse_system_su(s);
        if si.kind != 2 && si.kind != 3 {
            return;
        }
        if let Some(e) = self.sys.iter_mut().find(|e| {
            e.kind == si.kind
                && e.sat_id == si.sat_id
                && e.ges == si.ges_id
                && (e.p_mhz - si.freq_mhz[0]).abs() < 1e-6
        }) {
            e.count += 1;
            return;
        }
        if self.sys.len() >= 24 {
            return;
        }
        self.sys.push(SysEntry {
            kind: si.kind,
            sat_id: si.sat_id,
            lon: si.lon_deg,
            ges: si.ges_id,
            bit_rate: si.bit_rate,
            p_mhz: si.freq_mhz[0],
            spot: si.spot_beam,
            count: 1,
        });
        let summary = if si.kind == 2 {
            format!(
                "Aero system table: satellite {} at {:.1}{}, P channel {:.4} MHz",
                si.sat_id,
                si.lon_deg.abs(),
                if si.lon_deg < 0.0 { 'W' } else { 'E' },
                si.freq_mhz[0]
            )
        } else {
            format!(
                "Aero system table: GES {} P channel {:.4} MHz at {} bit/s",
                si.ges_id, si.freq_mhz[0], si.bit_rate
            )
        };
        let d = Decode::new(self.id, summary)
            .field(
                "type",
                if si.kind == 2 {
                    "satellite"
                } else {
                    "P/R channel control"
                },
            )
            .field("p_mhz", format!("{:.4}", si.freq_mhz[0]));
        self.push(out, d);
    }

    pub(super) fn message(&mut self, m: Acars, offset: f64, bit_rate: u32, out: &mut RxOutput) {
        let now = self.now();
        if self
            .messages
            .iter()
            .rev()
            .take_while(|e| now - e.time <= 120.0)
            .any(|e| {
                e.msg.aes_id == m.aes_id
                    && e.msg.uplink == m.uplink
                    && e.msg.label == m.label
                    && e.msg.text == m.text
            })
        {
            self.repeats += 1;
            return;
        }
        let pos = if m.crc_ok && !m.non_acars {
            parse_text_position(&m.label, &m.text)
        } else {
            None
        };
        let lt = if m.non_acars {
            "Non-ACARS user data".to_string()
        } else {
            label_text(&m.label)
        };
        let dec = if m.crc_ok && !m.non_acars {
            decode_text(&m.label, &m.text)
        } else {
            String::new()
        };
        self.messages_total += 1;
        let a = self.plane(m.aes_id, &m.registration);
        if !m.registration.is_empty() {
            a.reg = m.registration.clone();
        }
        if !m.flight.is_empty() {
            a.flight = m.flight.clone();
        }
        a.last_label = m.label.clone();
        a.messages += 1;
        a.last_heard = now;
        a.bit_rate = bit_rate;
        if let Some(p) = &pos {
            if let Some((la, lo)) = a.pos
                && ((p.lat - la).powi(2) + ((p.lon - lo) * p.lat.to_radians().cos()).powi(2)).sqrt()
                    > 0.01
            {
                let (p1, p2, dl) = (
                    la.to_radians(),
                    p.lat.to_radians(),
                    (p.lon - lo).to_radians(),
                );
                let y = dl.sin() * p2.cos();
                let x = p1.cos() * p2.sin() - p1.sin() * p2.cos() * dl.cos();
                a.track = Some((y.atan2(x).to_degrees() + 360.0) % 360.0);
            }
            a.pos = Some((p.lat, p.lon));
            a.alt_ft = p.alt_ft;
            a.positions += 1;
        }
        if pos.is_some() {
            self.positions_total += 1;
        }
        let who = if m.registration.is_empty() {
            format!("AES {:06X}", m.aes_id)
        } else {
            m.registration.clone()
        };
        let dir = if m.uplink { "to" } else { "from" };
        let mut summary = format!("Aero ACARS {dir} {who} {}", m.label);
        if !m.flight.is_empty() {
            summary += &format!(" {}", m.flight);
        }
        if !m.text.is_empty() {
            summary += &format!(": {}", cut(&m.text, 100));
        }
        if !m.crc_ok {
            summary += " (CRC failed)";
        }
        let mut d = Decode::new(self.id, summary)
            .field("type", "ACARS")
            .field("dir", if m.uplink { "uplink" } else { "downlink" })
            .field("aes", format!("{:06X}", m.aes_id))
            .field("ges", m.ges_id)
            .field("registration", &m.registration)
            .field("flight", &m.flight)
            .field("label", &m.label)
            .field("label_text", &lt)
            .field("block", &m.block_id)
            .field("bit_rate", bit_rate)
            .field("crc_ok", m.crc_ok)
            .field("text", &m.text);
        if !m.msg_no.is_empty() {
            d = d.field("msg_no", &m.msg_no);
        }
        if !dec.is_empty() {
            d = d.field("decoded", &dec);
        }
        if let Some(p) = &pos {
            d = d.field("position", &p.kind).at(p.lat, p.lon);
            if let Some(alt) = p.alt_ft {
                d = d.field("alt_ft", alt);
            }
        }
        self.push(out, d);
        self.messages.push_back(MsgEntry {
            time: now,
            offset_hz: offset,
            msg: m,
            bit_rate,
            pos: pos.map(|p| (p.lat, p.lon)),
        });
        while self.messages.len() > MAX_MESSAGES {
            self.messages.pop_front();
        }
    }

    pub fn locked(&self) -> bool {
        self.chans
            .iter()
            .any(|c| c.best().is_some_and(|d| d.data_lock()))
    }

    pub fn best_ebn0(&self) -> Option<f32> {
        self.chans
            .iter()
            .filter_map(|c| c.best().filter(|d| d.data_lock()).map(|d| d.ebn0_db()))
            .reduce(f32::max)
    }

    /// (offset Hz, rate, state 0..3, Eb/N0, frames) of each channel
    pub fn channel_list(&self) -> Vec<(f64, u32, u8, f32, u64)> {
        self.chans
            .iter()
            .map(|c| {
                let d = c.best();
                let state = match d {
                    Some(d) if d.data_lock() => 3,
                    Some(d) if d.synced() => 2,
                    Some(d) if d.acquired() => 1,
                    _ => 0,
                };
                let rate = c.active.map(|k| RATES[k]).unwrap_or(if state >= 2 {
                    d.map(|d| d.bit_rate()).unwrap_or(0)
                } else {
                    0
                });
                (
                    c.freq_now(),
                    rate,
                    state,
                    d.map(|d| d.ebn0_db()).unwrap_or(0.0),
                    c.frames,
                )
            })
            .collect()
    }

    pub fn status_text(&self) -> String {
        let synced = self.chans.iter().filter(|c| c.synced()).count();
        format!(
            "{} channels ({} in sync), {} frames, {} ACARS, {} logons, {} aircraft",
            self.chans.len(),
            synced,
            self.frames_total,
            self.messages_total,
            self.logons_total,
            self.aircraft.len()
        )
    }
}
