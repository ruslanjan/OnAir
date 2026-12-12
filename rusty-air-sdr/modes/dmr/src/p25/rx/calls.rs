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

    /// The frequency of a channel number and, on a TDMA (phase 2) carrier, its slot. A TDMA identifier counts
    /// slots, not carriers: channel 2654 of a two-slot identifier is slot 0 of carrier 1327 (TIA-102.AABC).
    pub(super) fn freq_of(&self, ch: i64) -> Option<(f64, Option<u32>)> {
        let (base, spacing, slots) = self.idens[((ch >> 12) & 15) as usize]?;
        let n = (ch & 0xFFF) as u32;
        let s = slots.max(1);
        Some((base + f64::from(n / s) * spacing, (s > 1).then_some(n % s)))
    }

    pub(super) fn chan(&self, ch: i64) -> String {
        let mut b = [0u8; 16];
        let n = channel_text(ch as i32, &mut b);
        let t = String::from_utf8_lossy(&b[..n]).into_owned();
        match self.freq_of(ch) {
            Some((f, None)) => format!("{t} ({:.5} MHz)", f / 1e6),
            Some((f, Some(slot))) => format!("{t} ({:.5} MHz TDMA slot {slot}, phase 2)", f / 1e6),
            None => t,
        }
    }

    /// A group voice grant (0x00, and Motorola's patched group grant): source, talkgroup, channel.
    fn group_grant(&self, a: u64, name: &str) -> (String, u64, u64, String) {
        let (ch, tg, src) = ((a >> 40) & 0xFFFF, (a >> 24) & 0xFFFF, a & 0xFF_FFFF);
        let chan = self.chan(ch as i64);
        let enc = if (a >> 56) & 0x40 != 0 { ", encrypted" } else { "" };
        (format!("{name} {src} -> TG {tg} on channel {chan}{enc}"), src, tg, chan)
    }

    /// A grant update (0x02, and Motorola's patched one): two talkgroups and their channels.
    fn grant_update(&self, a: u64, name: &str) -> String {
        let (c1, g1, c2, g2) = ((a >> 48) & 0xFFFF, (a >> 32) & 0xFFFF, (a >> 16) & 0xFFFF, a & 0xFFFF);
        format!("{name} TG {g1} on {}, TG {g2} on {}", self.chan(c1 as i64), self.chan(c2 as i64))
    }

    pub(super) fn tsbk(&mut self, t: &Tsbk, nac: i32) {
        let now = self.ring.n;
        // the synchronisation broadcast (phase 2 slot timing) changes every time: one line per 10 s is enough
        let args = if t.opcode == 0x30 && t.mfid <= 1 { 0 } else { t.args };
        let key = (u64::from(t.opcode as u8) << 56) ^ args ^ (u64::from(t.mfid as u8) << 48);
        let standard = t.mfid == 0 || t.mfid == 1;
        let grants = if standard { grant::grants(t.opcode, t.args) } else { grant::vendor_grants(t.mfid, t.opcode, t.args) };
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
        if !grants.is_empty() {
            self.stats.grants += 1;
        }
        let a = t.args;
        let name = match cstr(opcode_name(t.opcode)) {
            "TSBK" => other_name(t.opcode),
            n => n,
        };
        let base = |s: String| {
            Decode::new(super::super::ID, s)
                .field("nac", format!("{nac:03X}"))
                .field("opcode", format!("0x{:02X}", t.opcode))
                .field("mfid", t.mfid)
        };
        if t.mfid == 0x90 && matches!(t.opcode, 0x02 | 0x03) {
            // Motorola: a voice grant to a patched group (supergroup), laid out as the standard grant (update)
            let d = if t.opcode == 0x02 {
                let (text, src, tg, chan) = self.group_grant(a, "MOT_GRG_CN_GRANT");
                base(text).field("source", src).field("talkgroup", tg).field("channel", chan)
            } else {
                base(self.grant_update(a, "MOT_GRG_CN_GRANT_UPDT"))
            };
            let d = self.grant_fields(d, &grants);
            self.emit(d);
            return;
        }
        if t.mfid == 0x90 {
            // Motorola's own messages: named, and in words where the layout is known (the payload stays in `raw`)
            let chan = |c: i64| self.chan(c);
            let d = base(tsbk_text::motorola_text(t.opcode, a, &chan)).field("raw", format!("{a:016X}"));
            self.emit(d);
            return;
        }
        if t.mfid != 0 && t.mfid != 1 {
            let d = base(format!("TSBK of manufacturer 0x{:02X}, opcode 0x{:02X}", t.mfid, t.opcode)).field("raw", format!("{a:016X}"));
            self.emit(d);
            return;
        }
        let d = match t.opcode {
            0x00 => {
                let (text, src, tg, chan) = self.group_grant(a, name);
                base(text).field("source", src).field("talkgroup", tg).field("channel", chan)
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
            0x02 => base(self.grant_update(a, name)),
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
                // IDEN_UP_TDMA: the channel type gives the slots per carrier (as OP25's table)
                const SLOTS: [u32; 6] = [1, 1, 1, 2, 4, 2];
                let slots = if t.opcode == 0x33 { SLOTS.get(((a >> 56) & 15) as usize).copied().unwrap_or(1) } else { 1 };
                self.idens[id] = Some((base_hz, spacing, slots));
                self.dirty = true;
                let tdma = if slots > 1 { format!(", TDMA {slots} slots (phase 2)") } else { String::new() };
                base(format!(
                    "{name} {id}: base {:.5} MHz, spacing {:.2} kHz, transmit offset {:+.3} MHz{tdma}",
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
            0x39 => {
                // secondary control channels: RFSS, site, two channels, each followed by its service class
                let (c1, c2) = ((a >> 32) & 0xFFFF, (a >> 8) & 0xFFFF);
                let mut s = format!("{name} {}", self.chan(c1 as i64));
                if c2 != 0 && c2 != c1 {
                    s.push_str(&format!(", {}", self.chan(c2 as i64)));
                }
                base(s)
            }
            0x30 => base(format!("{name}: {}", tsbk_text::sync_text(a))),
            0x16 => {
                let chan = |c: i64| self.chan(c);
                base(format!("{name}: {}", tsbk_text::sndcp_text(a, &chan)))
            }
            _ if name != "TSBK" => base(format!("{name}: {a:016X}")),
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

/// Names of the outbound TSBKs that `opcode_name` does not know (TIA-102.AABC), "TSBK" for the rest.
fn other_name(op: i32) -> &'static str {
    match op {
        0x03 => "GRP_V_CH_GRANT_UPDT_EXP",
        0x05 => "UU_ANS_REQ",
        0x06 => "UU_V_CH_GRANT_UPDT",
        0x08 => "TELE_INT_CH_GRANT",
        0x14 => "SN_DATA_CHN_GNT",
        0x16 => "SNDCP_DATA_CH_ANN_EXP",
        0x20 => "ACK_RSP_FNE",
        0x27 => "DENY_RSP",
        0x28 => "GRP_AFF_RSP",
        0x29 => "SCCB_EXP",
        0x2C => "U_REG_RSP",
        0x2F => "U_DE_REG_ACK",
        0x30 => "SYNC_BCST",
        0x33 => "IDEN_UP_TDMA",
        0x35 => "TIME_DATE_ANN",
        0x38 => "SYS_SRV_BCST",
        0x39 => "SCCB",
        _ => "TSBK",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tsbk(rx: &mut P25Receiver, mfid: i32, opcode: i32, args: u64) -> String {
        let t = Tsbk { last: true, prot: false, opcode, mfid, args };
        rx.tsbk(&t, 0x123);
        rx.out.pop().map(|d| d.summary).unwrap_or_default()
    }

    #[test]
    fn tdma_channels_count_slots() {
        let mut rx = P25Receiver::new();
        // IDEN_UP_TDMA 6: channel type 3 (two slots), spacing 50 kHz (400 x 125 Hz), base 380.0125 MHz
        let iden = (6u64 << 60) | (3 << 56) | (400 << 32) | (380_012_500 / 5);
        let s = tsbk(&mut rx, 0, 0x33, iden);
        assert!(s.starts_with("IDEN_UP_TDMA 6: base 380.01250 MHz, spacing 50.00 kHz"), "{s}");
        assert!(s.ends_with("TDMA 2 slots (phase 2)"), "{s}");
        // channel 6-2655: carrier 1327, slot 1
        let (f, slot) = rx.freq_of(0x6000 | 2655).unwrap();
        assert!((f - (380.0125e6 + 1327.0 * 50e3)).abs() < 1.0);
        assert_eq!(slot, Some(1));
        // a grant on it says so
        let g = tsbk(&mut rx, 0, 0x00, (0x6A5Fu64 << 40) | (77 << 24) | 1234);
        assert!(g.contains("6-2655 (446.36250 MHz TDMA slot 1, phase 2)"), "{g}");
    }

    #[test]
    fn motorola_patch_grant_is_a_call() {
        let mut rx = P25Receiver::new();
        let t = Tsbk { last: true, prot: false, opcode: 0x02, mfid: 0x90, args: (0x1072u64 << 40) | (500 << 24) | 4321 };
        rx.tsbk(&t, 0x123);
        let d = rx.out.pop().unwrap();
        assert_eq!(d.summary, "MOT_GRG_CN_GRANT 4321 -> TG 500 on channel 1-114");
        assert!(d.fields.iter().any(|(k, v)| k == "talkgroup" && v == "500"), "{:?}", d.fields);
    }

    #[test]
    fn motorola_status_is_named_not_dumped() {
        let mut rx = P25Receiver::new();
        let t = Tsbk { last: true, prot: false, opcode: 0x09, mfid: 0x90, args: 0x1180_0000_0000_0000 };
        rx.tsbk(&t, 0x123);
        let d = rx.out.pop().unwrap();
        assert!(d.summary.starts_with("MOT_SYS_LOADING"), "{}", d.summary);
        assert!(d.fields.iter().any(|(k, v)| k == "raw" && v == "1180000000000000"), "{:?}", d.fields);
        assert_eq!(rx.stats.grants, 0);
        // a grant counts
        tsbk(&mut rx, 0, 0x00, (0x1072u64 << 40) | (500 << 24) | 4321);
        assert_eq!(rx.stats.grants, 1);
    }

    #[test]
    fn sync_broadcast_once_per_ten_seconds() {
        let mut rx = P25Receiver::new();
        assert!(tsbk(&mut rx, 0, 0x30, 1).starts_with("SYNC_BCST"));
        assert_eq!(tsbk(&mut rx, 0, 0x30, 2), "");
    }
}
