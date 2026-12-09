// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Signalling messages, data blocks, calls and voice frames.

use super::*;

impl TetrapolRx {
    /// A message heard on a channel: one decode the first time its text is seen.
    pub(super) fn add_msg(&mut self, ch: Chan, text: String) {
        if text.is_empty() {
            return;
        }
        let cn = chan_name(ch, self.traffic);
        let key = format!("{cn}|{text}");
        if self.seen.contains(&key) {
            return;
        }
        if self.seen.len() >= 512 {
            self.seen.clear();
        }
        self.seen.insert(key);
        let d = Decode::new(ID, format!("TETRAPOL {cn}: {text}"))
            .field("type", "message")
            .field("channel", cn);
        self.emit(d);
    }

    pub(super) fn on_sysinfo(&mut self, s: SysInfo) {
        let fresh = self.cell.is_none_or(|c| {
            c.country != s.country
                || c.system_id != s.system_id
                || c.bs_id != s.bs_id
                || c.loc_area != s.loc_area
                || c.disconnected != s.disconnected
        });
        if !s.disconnected {
            self.mux_type = s.mux_type();
        }
        self.cell = Some(s);
        if !fresh {
            return;
        }
        let d = if s.disconnected {
            Decode::new(
                ID,
                format!(
                    "TETRAPOL D_SYSTEM_INFO (cell disconnected) BN {} channel {} scramble {}",
                    s.bn_id, s.channel_id, self.scr
                ),
            )
            .field("type", "system_info")
            .field("disconnected", true)
            .field("bn", s.bn_id)
            .field("channel", s.channel_id)
        } else {
            Decode::new(
                ID,
                format!(
                    "TETRAPOL D_SYSTEM_INFO country {} system {} BN {} cell {} (RSW {}) LA {} scramble {}",
                    s.country, s.system_id, s.bn_id, s.bs_id, s.rsw_id, s.loc_area, self.scr
                ),
            )
            .field("type", "system_info")
            .field("disconnected", false)
            .field("country", s.country)
            .field("system", s.system_id)
            .field("bn", s.bn_id)
            .field("cell", s.bs_id)
            .field("rsw", s.rsw_id)
            .field("la", s.loc_area)
        };
        let d = d
            .field("scramble", self.scr)
            .field("band", if self.band == UHF { "UHF" } else { "VHF" });
        self.emit(d);
    }

    pub(super) fn on_activation(&mut self, s: &CallSignal) {
        let now = self.now();
        if let Some(a) = self.activations.iter_mut().find(|a| {
            a.group == s.group_id && a.channel == s.channel_id && a.d_scramble == s.d_scramble
        }) {
            a.key_ref = s.key_ref;
            a.last_s = now;
            return;
        }
        if self.activations.len() >= 64 {
            self.activations.remove(0);
        }
        self.activations.push(Activation {
            group: s.group_id,
            channel: s.channel_id,
            d_scramble: s.d_scramble,
            key_ref: s.key_ref,
            last_s: now,
        });
        let clear = key_ref_clear(s.key_ref);
        let d = Decode::new(
            ID,
            format!(
                "TETRAPOL group {} call on channel {} (D scramble {}): {}",
                s.group_id,
                s.channel_id,
                s.d_scramble,
                if clear {
                    "clear"
                } else {
                    "encrypted, never decoded"
                }
            ),
        )
        .field("type", "group_activation")
        .field("group", s.group_id)
        .field("channel", s.channel_id)
        .field("d_scramble", s.d_scramble)
        .field("key_ref", format!("0x{:02x}", s.key_ref))
        .field("encrypted", !clear);
        self.emit(d);
    }

    pub(super) fn on_tsdu(&mut self, t: &[u8], ch: Chan) {
        if let Some(si) = parse_sys_info(t) {
            self.on_sysinfo(si);
            return;
        }
        if let Some(cs) = parse_call_signal(t)
            && cs.kind == CallKind::GroupActivation
        {
            self.on_activation(&cs);
            return;
        }
        let (text, _) = describe_tsdu(t);
        self.add_msg(ch, text);
        if let Some(cs) = parse_call_signal(t) {
            let now = self.now();
            self.gate.on_signal(&cs, now);
            if cs.kind != CallKind::CallEnd
                && self.gate.active
                && let Some(c) = self.call.as_mut()
            {
                c.verdict = self.gate.verdict;
            }
        }
    }

    pub(super) fn on_block(&mut self, bytes: &[u8], ch: Chan) {
        match ch {
            Chan::Pch => {
                let t = describe_pch(bytes);
                self.add_msg(ch, t);
                return;
            }
            Chan::Rch => {
                if let Some(t) = describe_rch(bytes) {
                    self.add_msg(ch, t);
                }
                return;
            }
            _ => {}
        }
        let Some(h) = parse_hdlc(bytes) else { return };
        if h.cmd == CMD_UI_VCH {
            self.add_msg(Chan::Vch, describe_vch(&h.info));
            return;
        }
        if h.cmd == CMD_UI_CD {
            let (text, who) = describe_cd(&h.info);
            self.add_msg(Chan::Vch, text);
            if let Some(w) = who {
                self.talker = w.clone();
                self.talker_s = self.now();
                if let Some(c) = self.call.as_mut() {
                    c.talker = w;
                }
            }
            return;
        }
        let Some(t) = tsdu_of(&h) else { return };
        if (ch == Chan::Bch || self.sfn < 0)
            && bytes.len() == 24
            && let Some(si) = parse_sys_info(&t)
            && !si.disconnected
        {
            self.sfn = 100 * si.bch + 3;
            self.on_tsdu(&t, Chan::Bch);
            return;
        }
        self.on_tsdu(&t, ch);
    }

    pub(super) fn end_call(&mut self) {
        let Some(c) = self.call.take() else { return };
        let dur = (c.last_s - c.start_s).max(0.0) + 0.02;
        let mut s = format!(
            "TETRAPOL call on scramble {}: {}, {} voice frames, {:.1} s",
            self.scr,
            verdict_text(c.verdict),
            c.voice,
            dur
        );
        if c.group >= 0 {
            s += &format!(", group {}", c.group);
        }
        if !c.talker.is_empty() {
            s += &format!(", talking party {}", c.talker);
        }
        let d = Decode::new(ID, s)
            .field("type", "call")
            .field("verdict", verdict_text(c.verdict))
            .field("encrypted", c.verdict == Verdict::Encrypted)
            .field("voice_frames", c.voice)
            .field("damaged_frames", c.damaged)
            .field("group", c.group)
            .field("talker", c.talker)
            .field("scramble", self.scr)
            .field("duration_s", format!("{dur:.2}"));
        self.emit(d);
    }

    pub(super) fn on_voice(&mut self, damaged: bool) {
        self.voice_frames += 1;
        let now = self.now();
        let scr = self.scr;
        let ann = self
            .activations
            .iter()
            .rev()
            .find(|a| a.d_scramble == scr && scr > 0);
        let usable =
            ann.filter(|a| a.key_ref >= 0 && (!key_ref_clear(a.key_ref) || now - a.last_s <= 30.0));
        self.gate.chan_key = usable.map_or(-1, |a| a.key_ref);
        let group = ann.map_or(-1, |a| a.group);
        let (verdict, started) = self.gate.on_voice(now);
        if started || self.call.is_none() {
            self.end_call();
            let talker = if now - self.talker_s <= 2.0 {
                self.talker.clone()
            } else {
                String::new()
            };
            self.call = Some(Call {
                start_s: now,
                last_s: now,
                group,
                talker,
                verdict,
                voice: 0,
                damaged: 0,
            });
        }
        if let Some(c) = self.call.as_mut() {
            c.verdict = verdict;
            c.last_s = now;
            c.voice += 1;
            c.damaged += u32::from(damaged);
        }
    }
}
