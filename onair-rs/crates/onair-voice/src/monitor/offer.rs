// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Monitor {
    /// The receiver: may this frame's voice be played?
    pub fn offer(&self, c0: &CallInfo) -> Verdict {
        let mut c = c0.clone();
        c.src_text = c.src_text.trim().into();
        c.dst_text = c.dst_text.trim().into();
        c.alias = c.alias.trim().into();
        let t = self.now();
        let wall = self.wall();
        let mut g = self.lock();
        self.housekeep_locked(&mut g, t, wall);
        let tgt = if c.dst != 0 || !c.dst_text.is_empty() {
            c.target_text().to_uppercase()
        } else {
            "?".into()
        };
        let mut key = stream_key(&c, &tgt);
        if !g.live.contains_key(&key) {
            // the same stream with its target found only now, or a frame without the target
            let cs = carrier_slot(&key).to_owned();
            let found = g
                .live
                .keys()
                .find(|k| carrier_slot(k) == cs && (tgt == "?" || **k == format!("{cs}?")))
                .cloned();
            if let Some(j) = found {
                if j.ends_with('?') && j.len() == cs.len() + 1 && tgt != "?" {
                    // rekey to the target now known
                    if let Some(mut moved) = g.live.remove(&j) {
                        if g.cur == j {
                            g.cur = key.clone();
                        }
                        moved.e.key = key.clone();
                        g.live.insert(key.clone(), moved);
                    }
                } else {
                    key = j;
                }
            }
        }
        if let Some(l) = g.live.get(&key) {
            // another talker on the same talkgroup: a new call
            let o = &l.e.info;
            let new_talker = (c.src != 0 && o.src != 0 && c.src != o.src)
                || (!c.src_text.is_empty()
                    && !o.src_text.is_empty()
                    && !c.src_text.eq_ignore_ascii_case(o.src_text.trim()));
            if new_talker && let Some(mut l) = g.live.remove(&key) {
                self.finish_locked(&mut g, &mut l, wall);
            }
        }
        if !g.live.contains_key(&key) {
            let id = g.next_id;
            g.next_id += 1;
            let e = CallEntry {
                id,
                key: key.clone(),
                first_sec: t,
                wall_start: wall,
                info: c.clone(),
                active: true,
                error_rate: -1.0,
                ..Default::default()
            };
            g.live.insert(key.clone(), Live { e, rec: None });
        }
        let mut info;
        {
            let l = g.live.get_mut(&key).expect("present");
            let e = &mut l.e;
            // what is known stays known
            let mut m = c.clone();
            if m.src == 0 {
                m.src = e.info.src;
            }
            if m.dst == 0 && e.info.dst != 0 {
                m.dst = e.info.dst;
                m.group = e.info.group;
            }
            for (a, b) in [
                (&mut m.src_text, &e.info.src_text),
                (&mut m.dst_text, &e.info.dst_text),
                (&mut m.alias, &e.info.alias),
                (&mut m.access, &e.info.access),
            ] {
                if a.is_empty() {
                    a.clone_from(b);
                }
            }
            m.emergency |= e.info.emergency;
            m.encrypted |= e.info.encrypted;
            e.info = m;
            e.last_sec = t;
            e.frames += 1;
            if c.error_rate >= 0.0 {
                e.error_rate = if e.error_rate < 0.0 {
                    c.error_rate
                } else {
                    e.error_rate * 0.8 + c.error_rate * 0.2
                };
            }
            info = e.info.clone();
        }
        let label = label_of(&g, &info);
        let src_label = src_label_of(&g, &info);
        let prio = g.prio.matches(&info);
        if !g.hold.is_empty() {
            if g.hold.match_target(&info) {
                g.hold_last = t;
            } else if g.set.hold_sec > 0.0 && t - g.hold_last > g.set.hold_sec {
                g.set.hold.clear();
                apply(&mut g);
                g.generation += 1;
            }
        }
        info = info.clone();
        let v = if info.encrypted {
            Verdict::Encrypted
        } else if c.codec_missing {
            Verdict::NoCodec
        } else if g.mute.matches(&info) {
            Verdict::Muted
        } else if g.set.allow_only && !g.allow.matches(&info) {
            Verdict::Filtered
        } else if !g.hold.is_empty() && !g.hold.match_target(&info) {
            Verdict::NotHeld
        } else if g.set.squelch_pct > 0.0
            && c.error_rate >= 0.0
            && c.error_rate * 100.0 > g.set.squelch_pct
        {
            Verdict::Squelched
        } else {
            let cur_alive = !g.cur.is_empty()
                && t - g.cur_last <= g.set.hang_sec
                && g.live.contains_key(&g.cur);
            if !cur_alive || g.cur == key || (prio && !g.cur_prio) {
                Verdict::Play
            } else if g.cur_prio {
                Verdict::LowerPriority
            } else {
                Verdict::Busy
            }
        };
        g.last_verdict.insert(v, t);
        if v == Verdict::Play {
            g.cur = key.clone();
            g.cur_last = t;
            g.cur_prio = prio;
        }
        let l = g.live.get_mut(&key).expect("present");
        l.e.label = label;
        l.e.src_label = src_label;
        l.e.priority = prio;
        l.e.verdict = v;
        if v == Verdict::Play {
            l.e.played += 1;
        }
        v
    }
    /// The sound played for a call that was given Play (interleaved,
    /// `channels` per frame): written to its recording when recording is on.
    pub fn audio(&self, c: &CallInfo, pcm: &[f32], channels: usize, rate: u32) {
        if pcm.is_empty() || channels == 0 || rate == 0 || c.encrypted {
            return;
        }
        let mut g = self.lock();
        if !g.set.record {
            return;
        }
        let cur = g.cur.clone();
        let dir = if g.set.record_dir.is_empty() {
            self.default_dir.join(safe(&self.mode))
        } else {
            PathBuf::from(&g.set.record_dir)
        };
        let Some(l) = g.live.get_mut(&cur) else {
            return;
        };
        if l.e.verdict != Verdict::Play || l.e.info.encrypted {
            return;
        }
        if l.rec.is_none() {
            let when = Utc::from_unix(l.e.wall_start);
            let day = dir.join(when.date_iso());
            let stem = format!(
                "{}_{}_{}_from_{}",
                when.time_compact(),
                safe(&self.mode),
                safe(&l.e.info.target_text()),
                safe(&l.e.info.source_text())
            );
            let mut p = day.join(format!("{stem}.wav"));
            let mut k = 2;
            while p.exists() && k < 1000 {
                p = day.join(format!("{stem}_{k}.wav"));
                k += 1;
            }
            let w = WavWriter::create(&p, rate, 1).ok();
            if w.is_some() {
                l.e.file = p.clone();
            } else {
                log::warn!("voice recording {} cannot be opened", p.display());
            }
            l.rec = Some(Rec { w, path: p, rate });
        }
        let Some(r) = &mut l.rec else { return };
        if r.rate != rate {
            return;
        }
        if let Some(w) = &mut r.w {
            let mono: Vec<f32> = pcm.chunks_exact(channels).map(|f| f[0]).collect();
            let _ = w.write_f32(&mono);
        }
    }
    /// The receiver saw the end of the call (terminator).
    pub fn end_call(&self, c: &CallInfo) {
        let wall = self.wall();
        let mut g = self.lock();
        let tgt = if c.dst != 0 || !c.dst_text.is_empty() {
            c.target_text().to_uppercase()
        } else {
            "?".into()
        };
        let key = stream_key(c, &tgt);
        let cs = carrier_slot(&key).to_owned();
        let keys: Vec<String> = g
            .live
            .keys()
            .filter(|k| **k == key || (tgt == "?" && carrier_slot(k) == cs))
            .cloned()
            .collect();
        for k in keys {
            if g.cur == k {
                g.cur.clear();
                g.cur_prio = false;
            }
            if let Some(mut l) = g.live.remove(&k) {
                self.finish_locked(&mut g, &mut l, wall);
            }
        }
    }
    /// Ends idle calls (call now and then).
    pub fn housekeep(&self) {
        let (t, w) = (self.now(), self.wall());
        let mut g = self.lock();
        self.housekeep_locked(&mut g, t, w);
    }
    fn housekeep_locked(&self, g: &mut Inner, t: f64, wall: i64) {
        let hang = g.set.hang_sec;
        let old: Vec<String> = g
            .live
            .iter()
            .filter(|(_, l)| t - l.e.last_sec > hang)
            .map(|(k, _)| k.clone())
            .collect();
        for k in old {
            if let Some(mut l) = g.live.remove(&k) {
                self.finish_locked(g, &mut l, wall);
            }
        }
        if !g.cur.is_empty() && (t - g.cur_last > hang || !g.live.contains_key(&g.cur)) {
            g.cur.clear();
            g.cur_prio = false;
        }
        if !g.hold.is_empty() && g.set.hold_sec > 0.0 && t - g.hold_last > g.set.hold_sec {
            g.set.hold.clear();
            apply(g);
            g.generation += 1;
        }
    }
    pub(super) fn finish_locked(&self, g: &mut Inner, l: &mut Live, wall: i64) {
        l.e.active = false;
        l.e.wall_end = wall;
        if let Some(r) = &mut l.rec {
            let secs = r.w.as_ref().map_or(0.0, |w| w.seconds());
            if let Some(w) = r.w.take() {
                let _ = w.finish();
            }
            if !r.path.as_os_str().is_empty() && r.path.exists() {
                let c = &l.e.info;
                let js = serde_json::json!({
                    "mode": self.mode,
                    "target": c.target_text(),
                    "source": c.source_text(),
                    "target_id": c.dst,
                    "source_id": c.src,
                    "group": c.group,
                    "slot": c.slot,
                    "carrier_hz": c.carrier_hz.round(),
                    "access": c.access,
                    "alias": c.alias,
                    "label": l.e.label,
                    "srcLabel": l.e.src_label,
                    "emergency": c.emergency,
                    "start_utc": Utc::from_unix(l.e.wall_start).iso(),
                    "end_utc": Utc::from_unix(l.e.wall_end).iso(),
                    "audio_seconds": (secs * 100.0).round() / 100.0,
                    "frames": l.e.frames,
                    "error_rate": l.e.error_rate.max(0.0),
                    "file": r.path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default(),
                });
                let jp = r.path.with_extension("json");
                let _ = std::fs::write(jp, serde_json::to_string_pretty(&js).unwrap_or_default());
            }
        }
        g.hist.push_front(l.e.clone());
        g.hist.truncate(1000);
    }
    /// Active calls, the playing one first, then the newest.
    pub fn calls(&self) -> Vec<CallEntry> {
        let t = self.now();
        let g = self.lock();
        let mut v: Vec<CallEntry> = g
            .live
            .values()
            .filter(|l| t - l.e.last_sec <= g.set.hang_sec)
            .map(|l| l.e.clone())
            .collect();
        v.sort_by(|a, b| {
            (b.key == g.cur)
                .cmp(&(a.key == g.cur))
                .then(b.last_sec.total_cmp(&a.last_sec))
        });
        v
    }
    /// The call being played.
    pub fn now_talking(&self) -> Option<CallEntry> {
        let t = self.now();
        let g = self.lock();
        if g.cur.is_empty() || t - g.cur_last > g.set.hang_sec {
            return None;
        }
        g.live.get(&g.cur).map(|l| l.e.clone())
    }
    /// Newest first; `query`: any part of the IDs, names, label, verdict.
    pub fn history(&self, query: &str, max: usize) -> Vec<CallEntry> {
        let q = query.trim().to_uppercase();
        let g = self.lock();
        let mut live: Vec<CallEntry> = g.live.values().map(|l| l.e.clone()).collect();
        live.sort_by(|a, b| b.first_sec.total_cmp(&a.first_sec));
        live.into_iter()
            .chain(g.hist.iter().cloned())
            .filter(|e| {
                q.is_empty() || {
                    let i = &e.info;
                    let hay = format!(
                        "{} {} {} {} {} {} {}{}{}",
                        i.target_text(),
                        i.source_text(),
                        e.label,
                        e.src_label,
                        i.alias,
                        i.access,
                        e.verdict.text(),
                        if i.emergency { " EMERGENCY" } else { "" },
                        if i.encrypted { " ENCRYPTED" } else { "" }
                    )
                    .to_uppercase();
                    hay.contains(&q)
                }
            })
            .take(max)
            .collect()
    }
    pub fn clear_history(&self) {
        self.lock().hist.clear();
    }
    pub fn hold_target(&self, token: &str) {
        let mut s = self.settings();
        s.hold = token.to_owned();
        self.set_settings(s);
    }
}
