// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Calls, channels, TSBKs, the table and the status.

use super::*;

impl P25Receiver {
    pub(super) fn call_text(c: &Call) -> String {
        let dst = if c.group {
            format!("TG {}", c.dst)
        } else {
            c.dst.to_string()
        };
        let mut s = format!(
            "{} call {} -> {dst}",
            if c.group { "group" } else { "unit to unit" },
            c.src
        );
        if c.emergency {
            s.push_str(", emergency");
        }
        if c.alg != 0x80 {
            s.push_str(", encrypted");
        }
        s
    }

    pub(super) fn call_decode(&self, c: &Call, summary: String) -> Decode {
        let mut d = Decode::new(super::super::ID, summary)
            .field("nac", format!("{:03X}", c.nac))
            .field("kind", if c.group { "group" } else { "unit to unit" })
            .field("source", c.src)
            .field("destination", c.dst)
            .field("emergency", if c.emergency { "yes" } else { "no" })
            .field("encrypted", if c.alg != 0x80 { "yes" } else { "no" });
        if c.alg >= 0 && c.alg != 0x80 {
            d = d
                .field(
                    "algorithm",
                    format!("{} (0x{:02X})", cstr(alg_name(c.alg)), c.alg),
                )
                .field("key_id", format!("0x{:04X}", c.key));
        }
        d
    }

    pub(super) fn end_call(&mut self, terminated: bool) {
        self.voice.end_call();
        let Some(c) = self.call.take() else { return };
        self.hdr = None;
        if !c.announced && c.frames == 0 {
            return;
        }
        let dur = (c.last.max(c.start) - c.start) as f64 / RATE48 + 0.18;
        let what = if c.announced {
            Self::call_text(&c)
        } else {
            "voice (link control not received)".into()
        };
        let alg = if c.alg != 0x80 && c.alg >= 0 {
            format!(", {}", cstr(alg_name(c.alg)))
        } else {
            String::new()
        };
        let d = self
            .call_decode(
                &c,
                format!(
                    "end of {what}{alg}, {dur:.1} s, {} voice frames{}",
                    c.frames,
                    if terminated { "" } else { " (no terminator)" }
                ),
            )
            .field("voice_frames", c.frames)
            .field("errors_pct", format!("{:.1}", 100.0 * c.errs as f64 / c.bits.max(1) as f64))
            .field("duration_s", format!("{dur:.2}"))
            .field("terminated", terminated);
        self.emit(d);
        self.stats.calls += 1;
        self.dirty = true;
    }

    pub(super) fn freq_of(&self, ch: i64) -> Option<f64> {
        let id = ((ch >> 12) & 15) as usize;
        let (base, spacing) = self.idens[id]?;
        // a TDMA channel number counts the slots: the carrier is the number over the slots per carrier
        Some(base + ((ch & 0xFFF) / i64::from(self.iden_slots[id].max(1))) as f64 * spacing)
    }

    pub(super) fn chan(&self, ch: i64) -> String {
        let mut b = [0u8; 16];
        let n = channel_text(ch as i32, &mut b);
        let t = String::from_utf8_lossy(&b[..n]).into_owned();
        match self.freq_of(ch) {
            Some(f) => format!("{t} ({:.5} MHz)", f / 1e6),
            None => t,
        }
    }

    pub(super) fn tsbk(&mut self, t: &Tsbk, nac: i32) {
        let now = self.ring.n;
        let key = (u64::from(t.opcode as u8) << 56) ^ t.args ^ (u64::from(t.mfid as u8) << 48);
        let standard = t.mfid == 0 || t.mfid == 1;
        let grants = if standard { grant::grants(t.opcode, t.args) } else { Vec::new() };
        // a grant comes again sooner: the follower retries a call it could not take on its repeat
        let window = if grants.is_empty() { 10 * 48_000 } else { grant::GRANT_REPEAT };
        self.recent_tsbk.retain(|&(_, at)| now - at < 10 * 48_000);
        if self.recent_tsbk.iter().any(|&(k, at)| k == key && now - at < window) {
            return;
        }
        self.recent_tsbk.retain(|&(k, _)| k != key);
        self.recent_tsbk.push((key, now));
        if self.recent_tsbk.len() > 256 {
            self.recent_tsbk.remove(0);
        }
        let a = t.args;
        let name = cstr(opcode_name(t.opcode));
        let base = |s: String| {
            Decode::new(super::super::ID, s)
                .field("nac", format!("{nac:03X}"))
                .field("opcode", format!("0x{:02X}", t.opcode))
                .field("mfid", t.mfid)
        };
        if t.mfid != 0 && t.mfid != 1 {
            let d = base(format!(
                "TSBK manufacturer 0x{:02X} opcode 0x{:02X}: {:016X}",
                t.mfid, t.opcode, a
            ));
            self.emit(d);
            return;
        }
        let d = match t.opcode {
            0x00 => {
                let (ch, tg, src) = ((a >> 40) & 0xFFFF, (a >> 24) & 0xFFFF, a & 0xFF_FFFF);
                let opts = a >> 56;
                base(format!(
                    "{name} {src} -> TG {tg} on channel {}{}",
                    self.chan(ch as i64),
                    if opts & 0x40 != 0 { ", encrypted" } else { "" }
                ))
                .field("source", src)
                .field("talkgroup", tg)
                .field("channel", self.chan(ch as i64))
            }
            0x04 => {
                let (ch, dst, src) = ((a >> 48) & 0xFFFF, (a >> 24) & 0xFF_FFFF, a & 0xFF_FFFF);
                base(format!(
                    "{name} {src} -> {dst} on channel {}",
                    self.chan(ch as i64)
                ))
                .field("source", src)
                .field("destination", dst)
            }
            0x02 => {
                let (c1, g1, c2, g2) = (
                    (a >> 48) & 0xFFFF,
                    (a >> 32) & 0xFFFF,
                    (a >> 16) & 0xFFFF,
                    a & 0xFFFF,
                );
                base(format!(
                    "{name} TG {g1} on {}, TG {g2} on {}",
                    self.chan(c1 as i64),
                    self.chan(c2 as i64)
                ))
            }
            0x34 | 0x3D | 0x33 => {
                let id = ((a >> 60) & 15) as usize;
                let base_hz = (a & 0xFFFF_FFFF) as f64 * 5.0;
                let spacing = ((a >> 32) & 0x3FF) as f64 * 125.0;
                let off = if t.opcode == 0x3D {
                    let toff = (a >> 42) & 0x1FF;
                    (if (toff >> 8) & 1 != 0 { 1.0 } else { -1.0 })
                        * (toff & 0xFF) as f64
                        * 250_000.0
                } else {
                    let toff = (a >> 42) & 0x3FFF;
                    (if (toff >> 13) & 1 != 0 { 1.0 } else { -1.0 })
                        * (toff & 0x1FFF) as f64
                        * spacing
                };
                self.idens[id] = Some((base_hz, spacing));
                // IDEN_UP_TDMA: the channel type gives the slots per carrier (TIA-102.AABC, as OP25)
                self.iden_slots[id] = if t.opcode == 0x33 {
                    [1, 1, 1, 2, 4, 2].get(((a >> 56) & 15) as usize).copied().unwrap_or(1)
                } else {
                    1
                };
                self.dirty = true;
                base(format!(
                    "{name} {id}: base {:.5} MHz, spacing {:.2} kHz, transmit offset {:+.3} MHz",
                    base_hz / 1e6,
                    spacing / 1e3,
                    off / 1e6
                ))
                .field("identifier", id)
            }
            0x3B => {
                let (wacn, sys, ch) = ((a >> 36) & 0xF_FFFF, (a >> 24) & 0xFFF, (a >> 8) & 0xFFFF);
                self.site.wacn = wacn as i64;
                self.site.sys = sys as i64;
                self.site.ch = ch as i64;
                self.dirty = true;
                base(format!(
                    "{name} WACN {wacn:05X} system {sys:03X}, control channel {}",
                    self.chan(ch as i64)
                ))
                .field("wacn", format!("{wacn:05X}"))
                .field("system", format!("{sys:03X}"))
            }
            0x3A => {
                let (sys, rf, st, ch) = (
                    (a >> 40) & 0xFFF,
                    (a >> 32) & 0xFF,
                    (a >> 24) & 0xFF,
                    (a >> 8) & 0xFFFF,
                );
                self.site.sys = sys as i64;
                self.site.rfss = rf as i64;
                self.site.site = st as i64;
                self.site.ch = ch as i64;
                self.dirty = true;
                base(format!(
                    "{name} system {sys:03X}, RFSS {rf}, site {st}, channel {}",
                    self.chan(ch as i64)
                ))
                .field("rfss", rf)
                .field("site", st)
            }
            0x3C => {
                let (sys, rf, st, ch) = (
                    (a >> 40) & 0xFFF,
                    (a >> 32) & 0xFF,
                    (a >> 24) & 0xFF,
                    (a >> 8) & 0xFFFF,
                );
                let e = (sys as i64, rf as i64, st as i64, ch as i64);
                if !self.adjacent.contains(&e) {
                    self.adjacent.push(e);
                    self.adjacent.truncate(64);
                    self.dirty = true;
                }
                base(format!(
                    "{name} system {sys:03X}, RFSS {rf}, site {st} on channel {}",
                    self.chan(ch as i64)
                ))
                .field("rfss", rf)
                .field("site", st)
            }
            0x03 | 0x06 if !grants.is_empty() => {
                let g = grants[0];
                base(format!(
                    "{} {}{} on channel {}{}",
                    if t.opcode == 0x03 { "GRP_V_CH_GRANT_UPDT_EXP" } else { "UU_V_CH_GRANT_UPDT" },
                    if g.group { "TG " } else { "" },
                    g.tg,
                    self.chan(g.ch),
                    if g.opts & 0x40 != 0 { ", encrypted" } else { "" }
                ))
            }
            _ => base(format!("TSBK opcode 0x{:02X}: {:016X}", t.opcode, a)),
        };
        let d = if grants.is_empty() { d } else { self.grant_fields(d, &grants) };
        self.emit(d);
    }

    pub(super) fn table(&self) -> TableOut {
        let s = &self.site;
        let mut rows = vec![vec![
            "this site".to_string(),
            self.nac.map_or("?".into(), |n| format!("{n:03X}")),
            if s.wacn > 0 {
                format!("{:05X}", s.wacn)
            } else {
                "?".into()
            },
            if s.sys > 0 {
                format!("{:03X}", s.sys)
            } else {
                "?".into()
            },
            s.rfss.to_string(),
            s.site.to_string(),
            if s.ch > 0 {
                self.chan(s.ch)
            } else {
                "?".into()
            },
        ]];
        for &(sys, rf, st, ch) in &self.adjacent {
            rows.push(vec![
                "adjacent".into(),
                String::new(),
                String::new(),
                format!("{sys:03X}"),
                rf.to_string(),
                st.to_string(),
                self.chan(ch),
            ]);
        }
        TableOut {
            key: "p25_sites".into(),
            title: "P25 sites".into(),
            columns: [
                "Site",
                "NAC",
                "WACN",
                "System",
                "RFSS",
                "Site id",
                "Control channel",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        }
    }

    pub fn status(&self) -> RxStatus {
        let locked = self.last_good > 0 && self.ring.n.saturating_sub(self.last_good) < 48_000;
        let text = if locked {
            let mut t = format!(
                "NAC {}",
                self.nac.map_or("?".into(), |n| format!("{n:03X}"))
            );
            match &self.call {
                Some(c) if c.announced => t.push_str(&format!(" | {}", Self::call_text(c))),
                _ => t.push_str(&format!(" | {}", self.last_unit)),
            }
            if let Some(m) = self.voice.status() {
                t.push_str(&format!(" | {m}"));
            }
            t
        } else {
            "searching".into()
        };
        RxStatus {
            locked,
            level_db: self.level_db,
            snr_db: if locked { self.snr_db } else { None },
            text,
            decodes: self.decodes,
        }
    }

    /// IMBE frames given to the codec plug-in.
    pub fn voice_frames_decoded(&self) -> u64 {
        self.voice.frames()
    }

    pub fn counts(&self) -> (u64, u64) {
        (self.frames_ok, self.frames_bad)
    }
}
