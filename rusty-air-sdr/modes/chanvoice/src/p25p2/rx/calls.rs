// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Calls and channel grants.

use super::*;

impl P25p2Rx {
    pub(super) fn freq_of(&self, ch: u32) -> f64 {
        let i = self.idens[((ch >> 12) & 15) as usize];
        if i.valid {
            i.base_hz + f64::from(ch & 0xFFF) * i.spacing_hz
        } else {
            0.0
        }
    }

    pub(super) fn touch_tg(&mut self, tg: i64, src: i64, enc: bool) {
        if tg <= 0 || self.talkgroups.len() >= 512 {
            return;
        }
        let t = self.talkgroups.entry(tg as u32).or_insert((0, -1, false));
        t.0 += 1;
        if src >= 0 {
            t.1 = src;
        }
        t.2 |= enc;
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn start_call(
        &mut self,
        ci: usize,
        src: i64,
        dst: i64,
        group: bool,
        alg: Option<i32>,
        svc: i32,
        late: bool,
    ) {
        if self.calls[ci].active {
            let c = &self.calls[ci];
            if (src < 0 || c.src == src) && (dst < 0 || c.dst == dst) {
                return;
            }
            if late {
                return;
            }
            self.end_call(ci, "replaced");
        }
        let mut c = Call {
            active: true,
            late,
            src,
            dst,
            group,
            crypto_known: alg.is_some(),
            alg: alg.unwrap_or(ALG_CLEAR),
            key: 0,
            start_s: self.now(),
            ..Call::default()
        };
        c.encrypted = c.crypto_known && c.alg != ALG_CLEAR && c.alg != 0;
        if svc >= 0 {
            c.emergency = svc & 0x80 != 0;
            if svc & 0x40 != 0 {
                c.encrypted = true;
                c.crypto_known = true;
            }
        }
        self.calls[ci] = c;
        self.last_act[ci] = self.now();
    }

    pub(super) fn end_call(&mut self, ci: usize, why: &str) {
        if !self.calls[ci].active {
            return;
        }
        let c = std::mem::take(&mut self.calls[ci]);
        self.ess[ci].nb = 0;
        self.voice[ci].end_call();
        if self.audio_slot == Some(ci) {
            self.audio_slot = None;
        }
        let dur = (self.now() - c.start_s).max(0.0);
        if c.group {
            self.touch_tg(c.dst, c.src, c.encrypted);
        }
        let enc = if !c.crypto_known {
            "encryption unknown".to_string()
        } else if c.encrypted {
            format!(
                "encrypted (algorithm 0x{:02X}, key {}), not decoded",
                c.alg, c.key
            )
        } else {
            "clear".to_string()
        };
        let who = |v: i64| if v >= 0 { v.to_string() } else { "?".into() };
        let d = Decode::new(
            ID,
            format!(
                "P25 Phase 2 slot {}: {} {} -> {}{}{}, {}, {} voice frames, {:.1} s ({})",
                ci + 1,
                if c.late { "call (joined late)" } else { "call" },
                who(c.src),
                if c.group { "TG " } else { "" },
                who(c.dst),
                if c.emergency { ", EMERGENCY" } else { "" },
                enc,
                c.voice,
                dur,
                why
            ),
        )
        .field("type", "call")
        .field("slot", ci + 1)
        .field("src", c.src)
        .field("dst", c.dst)
        .field("group", c.group)
        .field("encrypted", c.encrypted)
        .field("crypto_known", c.crypto_known)
        .field("alg", format!("0x{:02X}", c.alg))
        .field("key", c.key)
        .field("emergency", c.emergency)
        .field("voice_frames", c.voice)
        .field("duration_s", format!("{dur:.2}"))
        .field("ended_by", why);
        self.emit(d);
    }

    pub(super) fn keyed(&mut self, ci: usize, alg: i32, key: i32) {
        let c = &mut self.calls[ci];
        if !c.active {
            return;
        }
        c.alg = if alg != 0 { alg } else { ALG_CLEAR };
        c.key = key;
        c.crypto_known = true;
        c.encrypted = c.alg != ALG_CLEAR;
    }

    pub(super) fn voice_frame(&mut self, ci: usize, v: &[u8; 72]) {
        self.last_act[ci] = self.now();
        if !self.calls[ci].active {
            self.start_call(ci, -1, -1, true, None, -1, true);
        }
        self.calls[ci].voice += 1;
        self.voice_frames += 1;
        let c = &self.calls[ci];
        if !c.crypto_known || c.encrypted {
            return;
        }
        if *self.audio_slot.get_or_insert(ci) != ci {
            return;
        }
        let fr = ambe_frame(v);
        self.voice[ci].frame(&rusty_air_sdr_core::codec::pack_code_words(&fr));
    }

    pub(super) fn user_msg(&mut self, ci: usize, svc: i32, dst: i64, src: i64, group: bool) {
        self.last_act[ci] = self.now();
        if !self.calls[ci].active {
            self.start_call(ci, src, dst, group, None, svc, true);
            return;
        }
        let c = &mut self.calls[ci];
        if c.src < 0 {
            c.src = src;
        }
        if c.dst < 0 || (!group && c.group) {
            c.dst = dst;
            c.group = group;
        }
        c.emergency |= svc & 0x80 != 0;
        if svc & 0x40 != 0 {
            c.encrypted = true;
            c.crypto_known = true;
        }
    }

    pub(super) fn grant(&mut self, tg: u32, src: u32, ch: u32, group: bool, opts: u32) {
        let now = self.now();
        if let Some(g) = self
            .grants
            .iter_mut()
            .find(|g| g.0 == tg && g.1 == src && g.2 == ch && g.3 == group && now - g.4 < 4.0)
        {
            g.4 = now;
            return;
        }
        self.grants.retain(|g| now - g.4 <= 10.0);
        if self.grants.len() < 128 {
            self.grants.push((tg, src, ch, group, now));
        }
        if group {
            self.touch_tg(i64::from(tg), i64::from(src), opts & 0x40 != 0);
        }
        let f = self.freq_of(ch);
        let d = Decode::new(
            ID,
            format!(
                "P25 Phase 2 {} {} -> {}{} on channel {}-{}{}{}{}",
                if group {
                    "GRP_V_CH_GRANT"
                } else {
                    "UU_V_CH_GRANT"
                },
                src,
                if group { "TG " } else { "" },
                tg,
                (ch >> 12) & 15,
                ch & 0xFFF,
                if f > 0.0 {
                    format!(" ({:.5} MHz)", f / 1e6)
                } else {
                    String::new()
                },
                if opts & 0x80 != 0 { ", EMERGENCY" } else { "" },
                if opts & 0x40 != 0 { ", encrypted" } else { "" }
            ),
        )
        .field("type", "grant")
        .field("group", group)
        .field("tg", tg)
        .field("src", src)
        .field("channel", format!("{}-{}", (ch >> 12) & 15, ch & 0xFFF))
        .field("freq_hz", format!("{f:.0}"));
        self.emit(d);
    }
}
