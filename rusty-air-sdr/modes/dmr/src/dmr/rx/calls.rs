// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Calls: text, start, end, voice and the embedded LC.

use super::*;

impl DmrReceiver {
    pub(super) fn slot_name(slot: usize) -> String {
        format!("Slot {}", slot + 1)
    }

    pub(super) fn call_text(c: &Call) -> String {
        let kind = match c.kind {
            1 => "unit to unit call",
            2 => "all call",
            _ => "group call",
        };
        let dst = if c.kind == 1 {
            id_text(c.dst)
        } else {
            format!("TG {}", id_text(c.dst))
        };
        let mut s = format!("{kind} {} -> {dst}", c.src);
        if c.svc & 0x80 != 0 {
            s.push_str(", emergency");
        }
        if c.svc & 0x40 != 0 {
            s.push_str(", encrypted");
        }
        s
    }

    pub(super) fn call_decode(&self, slot: usize, c: &Call, summary: String) -> Decode {
        let mut d = Decode::new(super::super::ID, summary)
            .field("slot", slot + 1)
            .field("cc", self.cc.map_or("?".into(), |c| c.to_string()))
            .field(
                "kind",
                match c.kind {
                    1 => "unit to unit",
                    2 => "all call",
                    _ => "group",
                },
            )
            .field("source", c.src)
            .field("destination", id_text(c.dst))
            .field("encrypted", if c.svc & 0x40 != 0 { "yes" } else { "no" })
            .field("emergency", if c.svc & 0x80 != 0 { "yes" } else { "no" });
        if !c.alias.is_empty() {
            d = d.field("alias", &c.alias);
        }
        d
    }

    pub(super) fn start_call(&mut self, slot: usize, lc: &FullLc, late: bool) {
        let kind = if lc.flco == FLCO_UNIT_VOICE {
            1
        } else if lc.dst >= 0xFF_FFF0 {
            2
        } else {
            0
        };
        let now = self.ring.n;
        let st = &mut self.slots[slot];
        if let Some(c) = &mut st.call {
            if c.ids && c.src == lc.src && c.dst == lc.dst {
                return;
            }
            if !c.ids {
                c.ids = true;
                c.src = lc.src;
                c.dst = lc.dst;
                c.kind = kind;
                c.svc = lc.svc;
                c.late = late;
                let c = c.clone();
                let t = format!(
                    "{}: {}{}",
                    Self::slot_name(slot),
                    Self::call_text(&c),
                    if late { " (late entry)" } else { "" }
                );
                let d = self.call_decode(slot, &c, t);
                self.emit(d);
                self.note_group(&c);
                return;
            }
            self.end_call(slot, false);
        }
        let c = Call {
            kind,
            src: lc.src,
            dst: lc.dst,
            ids: true,
            svc: lc.svc,
            start: now,
            last_voice: now,
            late,
            ..Call::default()
        };
        self.slots[slot].ta = TalkerAlias::default();
        let t = format!(
            "{}: {}{}",
            Self::slot_name(slot),
            Self::call_text(&c),
            if late { " (late entry)" } else { "" }
        );
        let d = self.call_decode(slot, &c, t);
        self.emit(d);
        self.note_group(&c);
        self.slots[slot].call = Some(c);
        self.dirty = true;
    }

    pub(super) fn end_call(&mut self, slot: usize, terminated: bool) {
        self.voice[slot].end_call();
        if self.audio_slot == Some(slot) {
            self.audio_slot = None;
        }
        let Some(c) = self.slots[slot].call.take() else {
            return;
        };
        // a call whose IDs never came is only believed with a whole superframe of good embedded signalling (random
        // 4FSK, e.g. another system, can match one voice sync and an EMB now and then)
        if !c.ids && c.emb_ok < 4 {
            return;
        }
        let dur = (c.last_voice.max(c.start) - c.start) as f64 / RATE48 + 0.03;
        let frames = c.voice_bursts * 3;
        let row = CallRow {
            slot,
            what: match c.kind {
                1 => "unit to unit".into(),
                2 => "all call".into(),
                _ => "group".into(),
            },
            src: if c.ids { c.src.to_string() } else { "?".into() },
            dst: if c.ids { id_text(c.dst) } else { "?".into() },
            alias: c.alias.clone(),
            enc: c.svc & 0x40 != 0,
            start: c.start as f64 / RATE48,
            dur,
            frames,
        };
        self.rows.push_front(row);
        self.rows.truncate(50);
        self.calls_ended += 1;
        if c.ids {
            self.end_group(&c, dur);
        }
        self.dirty = true;
        let what = if c.ids {
            Self::call_text(&c)
        } else {
            "voice call (IDs not received)".to_string()
        };
        let t = format!(
            "{}: end of {what}, {dur:.1} s, {frames} voice frames{}",
            Self::slot_name(slot),
            if terminated { "" } else { " (no terminator)" }
        );
        let d = self
            .call_decode(slot, &c, t)
            .field("duration_s", format!("{dur:.2}"))
            .field("voice_frames", frames)
            .field("terminated", terminated);
        self.emit(d);
    }

    pub(super) fn check_timeouts(&mut self) {
        // no burst for a while: the receiver goes back to the centre of the channel for the next carrier
        if self.ring.n.saturating_sub(self.last_good) > AFC_HOLD {
            self.front.shift_offset(-0.2 * self.front.offset());
        }
        for s in 0..2 {
            if let Some(c) = &self.slots[s].call
                && self.ring.n.saturating_sub(c.last_voice) > 30_000
            {
                self.end_call(s, false);
            }
        }
    }

    pub(super) fn note_voice(
        &mut self,
        slot: usize,
        vpos: u8,
        emb: Option<(Option<i32>, [u8; 32], [f32; 32])>,
        _start: f64,
    ) {
        let now = self.ring.n;
        {
            let st = &mut self.slots[slot];
            if st.call.is_none() {
                st.call = Some(Call {
                    start: now,
                    ..Call::default()
                });
                st.ta = TalkerAlias::default();
            }
            if let Some(c) = &mut st.call {
                c.voice_bursts += 1;
                c.last_voice = now;
            }
            st.last_burst = format!("Voice {}", (b'A' + vpos.min(5)) as char);
            st.bursts += 1;
            st.seen = now;
            st.state = telemetry::STATE_VOICE;
        }
        let Some((lcss, e, es)) = emb else { return };
        if !(1..=4).contains(&vpos) {
            return;
        }
        let idx = (vpos - 1) as usize;
        let want = [1, 3, 3, 2][idx];
        let st = &mut self.slots[slot];
        match lcss {
            Some(l) if l != want => {
                st.frag_have = 0;
                return;
            }
            Some(_) => {
                // three embedded signalling fields of a superframe with the right LCSS: the reading is confirmed
                if let Some(c) = &mut st.call {
                    c.emb_ok += 1;
                    if c.emb_ok >= 3 {
                        self.unchecked = 0;
                        self.pol_sure = true;
                    }
                }
            }
            // the EMB did not decode: the burst is where bursts B..E of the superframe are, its fragment is kept
            None => {}
        }
        if idx == 0 {
            st.frag_have = 0;
        }
        st.frag[idx] = e;
        st.frag_soft[idx] = es;
        st.frag_have |= 1 << idx;
        if idx == 3 && st.frag_have == 15 {
            st.frag_have = 0;
            let mut lc = [0u8; 9];
            let hard = emb_lc_decode(&st.frag, &mut lc);
            let mut ok = hard >= 0;
            if !ok {
                // the soft decoder finds a word in noise too and the checksum is short: its LC is taken with few
                // bits changed, or when the same LC came before (the embedded LC of a call repeats). The same
                // holds for a word whose checksum is not the standard's (a network with restricted access).
                let mut soft = [0u8; 9];
                let r = emb_lc_decode_soft(&st.frag_soft, &mut soft);
                if r != -1 {
                    lc = soft;
                }
                ok = if (0..=SOFT_LC_SURE).contains(&r) {
                    true
                } else {
                    (r != -1 || hard == -2) && vendor::again(&mut st.lc_seen, lc)
                };
            }
            if ok {
                self.confirm_polarity();
                let f = parse_full_lc(&lc);
                self.embedded_lc(slot, &f);
            }
        }
    }

    pub(super) fn embedded_lc(&mut self, slot: usize, f: &FullLc) {
        if f.fid != 0 && f.fid != 0x10 {
            return;
        }
        if let Some(call) = vendor::call_lc(f) {
            return self.start_call(slot, &call, true);
        }
        match f.flco {
            FLCO_TA_HEADER..=FLCO_TA_BLOCK3 => {
                let st = &mut self.slots[slot];
                st.ta.add(f);
                if st.ta.complete() {
                    let mut b = [0u8; 128];
                    let mut buf = Buf::new(&mut b);
                    st.ta.text(&mut buf);
                    let n = buf.n;
                    let text = buf_text(&b[..n]);
                    let Some(c) = &mut self.slots[slot].call else {
                        return;
                    };
                    if c.alias_reported && c.alias == text {
                        return;
                    }
                    c.alias = text.clone();
                    c.alias_reported = true;
                    let c = c.clone();
                    let src = if c.ids { c.src.to_string() } else { "?".into() };
                    let d = self.call_decode(
                        slot,
                        &c,
                        format!("{}: talker alias {src}: {text}", Self::slot_name(slot)),
                    );
                    self.emit(d);
                }
            }
            FLCO_GPS_INFO => {
                // GPS info LC (TS 102 361-2): position error 3 bits, longitude 25 bits, latitude 24 bits, two's complement
                let r = &f.raw;
                let v = (u64::from(r[2]) << 48)
                    | (u64::from(r[3]) << 40)
                    | (u64::from(r[4]) << 32)
                    | (u64::from(r[5]) << 24)
                    | (u64::from(r[6]) << 16)
                    | (u64::from(r[7]) << 8)
                    | u64::from(r[8]);
                let lon_raw = ((v >> 24) & 0x1FF_FFFF) as i32;
                let lat_raw = (v & 0xFF_FFFF) as i32;
                let lon = f64::from((lon_raw << 7) >> 7) * 360.0 / 33_554_432.0;
                let lat = f64::from((lat_raw << 8) >> 8) * 180.0 / 16_777_216.0;
                let src = self.slots[slot]
                    .call
                    .as_ref()
                    .map_or("?".to_string(), |c| c.src.to_string());
                let d = Decode::new(
                    super::super::ID,
                    format!("{}: GPS {src}: {lat:.5}, {lon:.5}", Self::slot_name(slot)),
                )
                .field("slot", slot + 1)
                .field("source", src)
                .field("latitude", format!("{lat:.5}"))
                .field("longitude", format!("{lon:.5}"))
                .at(lat, lon);
                self.emit(d);
            }
            _ => {}
        }
    }
}
