// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl TrunkPool {
    // -------------------------------------------------------------------------------------------- call end, device loss

    fn free_device(&mut self, dev: Option<usize>, slice: Option<usize>) {
        let Some(i) = dev else { return };
        let ctl = self.ctl;
        let Some(d) = self.dev.get_mut(i) else { return };
        let Some(rx) = d.rx.as_mut() else { return };
        match slice {
            Some(s) => {
                if let Some(c) = d.slice_calls.get_mut(s) {
                    *c = 0;
                }
                rx.close_slice(s);
            }
            None => {
                d.call = 0;
                rx.release();
                if ctl != Some(i) && d.role == Role::Voice {
                    d.role = Role::Idle;
                }
            }
        }
    }
    pub(super) fn end_call(&mut self, id: u64, why: &str, now: f64, cooldown: bool) {
        let Some(li) = self.live.iter().position(|l| l.id == id) else {
            return;
        };
        let l = self.live.remove(li);
        let mut ended = None;
        if let Some(k) = self.row(id) {
            let r = &mut self.log[k];
            r.state = CallState::Ended;
            r.end_s = now;
            r.end_reason = why.into();
            if cooldown {
                self.ended.push((r.tg, r.freq_hz, now));
                if self.ended.len() > 64 {
                    self.ended.remove(0);
                }
            }
            ended = Some(r.clone());
        }
        self.free_device(l.dev, l.slice);
        if l.dev.is_some() && l.dev == self.ctl && l.slice.is_none() {
            // Back on the control channel: it has its time to be heard again.
            self.last_cc = now;
        }
        if let Some(r) = ended {
            self.emit(PoolEvent::CallEnd(r));
        }
    }
    pub(super) fn device_lost(&mut self, di: usize, now: f64) {
        let ids: Vec<u64> = self
            .live
            .iter()
            .filter(|l| l.dev == Some(di))
            .map(|l| l.id)
            .collect();
        let name = self.dev[di].rx.as_ref().map_or("?".into(), |r| r.name());
        for id in ids {
            self.st.device_lost += 1;
            self.note(format!("Radio {name} lost: call ended"));
            // The radio is gone: nothing to release.
            if let Some(l) = self.live.iter_mut().find(|l| l.id == id) {
                l.dev = None;
            }
            self.end_call(id, "device lost", now, false);
        }
        let d = &mut self.dev[di];
        d.call = 0;
        d.slice_calls.iter_mut().for_each(|c| *c = 0);
        d.role = Role::Lost;
    }
    pub(super) fn promote(&mut self, now: f64) {
        if !self.cfg.promote_control || self.ctl.is_some() {
            if self.ctl.is_none() {
                self.why = "No control radio".into();
            }
            return;
        }
        let tr = TuneRequest {
            freq_hz: self.cc_hz,
            control: true,
            slot: -1,
            tg: -1,
            src: -1,
            ..Default::default()
        };
        for i in 0..self.dev.len() {
            let cc = self.cc_hz;
            let d = &mut self.dev[i];
            if !Self::usable(d) || d.call != 0 || d.slice_calls.iter().any(|c| *c != 0) {
                continue;
            }
            let rx = d.rx.as_mut().expect("usable");
            if !rx.can_control() || (cc > 0.0 && !rx.tune(&tr)) {
                continue;
            }
            let name = rx.name();
            d.role = Role::Control;
            self.ctl = Some(i);
            self.cc_seen = true;
            self.last_cc = now;
            self.why.clear();
            self.note(format!(
                "Control radio lost: {name} now on the control channel"
            ));
            return;
        }
        self.why = "No control radio: every other radio is busy or gone".into();
    }
    // -------------------------------------------------------------------------------------------- time

    /// Polls the radios and moves the calls on.
    pub fn tick(&mut self, now: f64) {
        self.last_now = self.last_now.max(now);
        // Radios that go and come back.
        for i in 0..self.dev.len() {
            let Some(p) = self.dev[i].rx.as_ref().map(|r| r.present()) else {
                continue;
            };
            if self.dev[i].was_present && !p {
                self.dev[i].was_present = false;
                self.device_lost(i, now);
                if self.ctl == Some(i) {
                    self.ctl = None;
                    self.promote(now);
                }
            } else if !self.dev[i].was_present && p {
                self.dev[i].was_present = true;
                if self.dev[i].enabled {
                    self.dev[i].role = Role::Idle;
                    let name = self.dev[i]
                        .rx
                        .as_ref()
                        .map(|r| r.name())
                        .unwrap_or_default();
                    self.note(format!("Radio {name} is back"));
                }
                if self.ctl.is_none() {
                    self.promote(now);
                }
            }
        }
        if self.ctl.is_none() && self.cc_seen {
            self.promote(now);
        }
        // A radio with a new number of slices.
        for i in 0..self.dev.len() {
            let Some(want) = self.dev[i].rx.as_ref().map(|r| r.max_slices()) else {
                continue;
            };
            if self.dev[i].slice_calls.len() == want {
                continue;
            }
            let gone: Vec<u64> = self.dev[i]
                .slice_calls
                .iter()
                .skip(want)
                .copied()
                .filter(|c| *c != 0)
                .collect();
            for id in gone {
                self.end_call(id, "voice slots reduced", now, false);
            }
            self.dev[i].slice_calls.resize(want, 0);
        }
        let ids: Vec<u64> = self.live.iter().map(|l| l.id).collect();
        for id in ids {
            let Some(l) = self.live.iter().find(|l| l.id == id) else {
                continue;
            };
            let (dev, slice, tune_at) = (l.dev, l.slice, l.tune_at);
            let k = self.row(id);
            let rx = dev.and_then(|d| self.dev[d].rx.as_mut());
            let (Some(k), Some(rx)) = (k, rx) else {
                self.end_call(id, "device lost", now, false);
                continue;
            };
            let hearing = match slice {
                Some(s) => rx.slice_hearing(s),
                None => rx.hearing_voice(),
            };
            let encrypted = rx.encrypted_heard();
            let state = if slice.is_some() {
                RxState::Locked
            } else {
                rx.state()
            };
            let terminated = slice.is_none() && rx.terminated();
            if encrypted {
                self.log[k].encrypted = true;
                self.st.encrypted += 1;
                self.end_call(
                    id,
                    "encrypted (heard on the voice channel): left",
                    now,
                    true,
                );
                continue;
            }
            let r = &mut self.log[k];
            if r.state == CallState::Tuning {
                if hearing || state == RxState::Locked {
                    r.state = if hearing {
                        CallState::Active
                    } else {
                        CallState::Hold
                    };
                    r.setup_s = now - tune_at;
                    if hearing {
                        r.last_voice_s = now;
                    }
                    if slice.is_none() {
                        let s = r.setup_s;
                        self.st.retunes += 1;
                        self.retune_sum += s;
                        self.st.retune_avg_s = self.retune_sum / self.st.retunes as f64;
                        self.st.retune_max_s = self.st.retune_max_s.max(s);
                    }
                } else if state == RxState::Failed || now - tune_at > self.cfg.max_setup_s {
                    self.st.missed_no_signal += 1;
                    self.block.push((r.tg, now + self.cfg.setup_backoff_s));
                    self.end_call(id, "no signal", now, false);
                    let r = &mut self.log[k];
                    r.missed = true;
                    r.followed = false;
                    r.note = "no signal on the voice channel: the radio never heard it".into();
                    continue;
                }
            } else if hearing {
                r.last_voice_s = now;
                r.state = CallState::Active;
            } else if r.state == CallState::Active {
                r.state = CallState::Hold;
            }
            let r = &self.log[k];
            if terminated {
                self.end_call(id, "terminator", now, true);
            } else if r.state != CallState::Tuning
                && now - r.last_voice_s.max(r.last_grant_s) > self.cfg.hang_s
            {
                self.end_call(id, "hang time over", now, true);
            } else if now - r.start_s > self.cfg.max_call_s {
                self.end_call(id, "too long", now, true);
            }
        }
        // Calls that no radio follows end by silence on the control channel.
        let hang2 = self.cfg.hang_s * 2.0;
        for r in &mut self.log {
            if r.missed
                && r.state == CallState::Ended
                && now - r.last_grant_s > hang2
                && r.end_reason == "not followed"
            {
                r.end_reason = "ended".into();
            }
        }
        let cool4 = self.cfg.ended_cooldown_s * 4.0;
        self.ended.retain(|e| now - e.2 <= cool4);
        self.block.retain(|b| now <= b.1);
        if self.voice_radios() > 0 && self.ctl.is_some() {
            self.why.clear();
        }
    }
    // -------------------------------------------------------------------------------------------- reporting

    pub fn now_talking(&self) -> Vec<&CallRecord> {
        self.log.iter().filter(|r| r.active()).collect()
    }
    /// One line for the UI: what the pool does now, or why it cannot follow calls.
    pub fn status_line(&self, now: f64) -> String {
        if self.ctl.is_none() {
            return if self.why.is_empty() {
                "No control radio".into()
            } else {
                self.why.clone()
            };
        }
        if self.control_lost(now) {
            return format!(
                "Control channel lost: no messages for {} s",
                (now - self.last_cc) as i64
            );
        }
        let talking = self.now_talking();
        let calls = talking.len();
        if !self.why.is_empty() {
            return if calls > 0 {
                format!("{} (following {calls})", self.why)
            } else {
                self.why.clone()
            };
        }
        if let Some(first) = talking.first() {
            return format!(
                "Following {calls} call{}: TG {} on {}{}{}",
                if calls == 1 { "" } else { "s" },
                first.tg,
                mhz(first.freq_hz),
                if calls > 1 { " and more" } else { "" },
                if self.control_away() {
                    " (left the control channel, back when the call ends)"
                } else {
                    ""
                }
            );
        }
        let voice = self.voice_radios();
        format!(
            "Listening on the control channel, {voice} voice radio{} ready",
            if voice == 1 { "" } else { "s" }
        )
    }
    pub fn call_log_csv(&self) -> String {
        let mut o = String::from(
            "id,start_unix,protocol,talkgroup,source,frequency_mhz,slot,duration_s,state,followed,device,setup_s,note\n",
        );
        for r in &self.log {
            let note = if r.note.is_empty() {
                &r.end_reason
            } else {
                &r.note
            };
            o += &format!(
                "{},{},{},{},{},{:.5},{},{:.1},{},{},{},{:.3},{}\n",
                r.id,
                r.wall_start,
                r.proto.name(),
                r.tg,
                r.src,
                r.freq_hz / 1e6,
                r.slot,
                r.duration_s(),
                r.state.name(),
                u8::from(r.followed),
                crate::util::csv_field_safe(&r.device_name),
                r.setup_s,
                crate::util::csv_field_safe(note)
            );
        }
        o
    }
    /// Ends all calls and clears the log, the counters and the messages.
    pub fn clear(&mut self) {
        let ids: Vec<u64> = self.live.iter().map(|l| l.id).collect();
        for id in ids {
            self.end_call(id, "cleared", self.last_now, false);
        }
        self.log.clear();
        self.ended.clear();
        self.block.clear();
        self.noted.clear();
        self.messages.clear();
        self.events.clear();
        self.st = PoolStats::default();
        self.retune_sum = 0.0;
        self.why.clear();
    }
}
