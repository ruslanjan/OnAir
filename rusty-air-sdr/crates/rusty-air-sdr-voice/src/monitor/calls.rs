// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Verdict {
    pub fn text(self) -> &'static str {
        match self {
            Verdict::Play => "playing",
            Verdict::Busy => "another call is playing",
            Verdict::LowerPriority => "a priority call is playing",
            Verdict::Muted => "muted",
            Verdict::Filtered => "not on the allow list",
            Verdict::NotHeld => "held on another talkgroup",
            Verdict::Squelched => "squelched (too many errors)",
            Verdict::Encrypted => "encrypted, not decoded",
            Verdict::NoCodec => "no voice codec",
        }
    }
}

impl Default for CallInfo {
    fn default() -> Self {
        CallInfo {
            src: 0,
            dst: 0,
            group: true,
            slot: 0,
            carrier_hz: 0.0,
            encrypted: false,
            codec_missing: false,
            emergency: false,
            error_rate: -1.0,
            src_text: String::new(),
            dst_text: String::new(),
            alias: String::new(),
            access: String::new(),
        }
    }
}

impl CallInfo {
    /// "TG 91", "1234", "CQCQCQ", "all", "-".
    pub fn target_text(&self) -> String {
        if !self.dst_text.is_empty() {
            self.dst_text.clone()
        } else if self.dst == 0 {
            "-".into()
        } else if self.group && self.dst == 0xFF_FFFF {
            "all".into()
        } else if self.group {
            format!("TG {}", self.dst)
        } else {
            self.dst.to_string()
        }
    }

    pub fn source_text(&self) -> String {
        if !self.src_text.is_empty() {
            self.src_text.clone()
        } else if self.src != 0 {
            self.src.to_string()
        } else {
            "-".into()
        }
    }

    /// What hold / mute put in the list for this call.
    pub fn target_token(&self) -> String {
        if !self.dst_text.trim().is_empty() {
            self.dst_text.trim().to_owned()
        } else if self.dst != 0 {
            self.dst.to_string()
        } else if !self.src_text.trim().is_empty() {
            self.src_text.trim().to_owned()
        } else if self.src != 0 {
            self.src.to_string()
        } else {
            String::new()
        }
    }
}

pub(super) fn all_digits(s: &str) -> bool {
    !s.is_empty() && s.bytes().all(|c| c.is_ascii_digit())
}

pub(super) fn parse_u32(s: &str) -> u32 {
    s.parse::<u64>()
        .map(|v| v.min(u64::from(u32::MAX)) as u32)
        .unwrap_or(0)
}

impl IdList {
    pub fn parse(text: &str) -> IdList {
        let toks: Vec<&str> = text
            .split([',', ';', '\n', '\r', ' ', '\t'])
            .filter(|t| !t.is_empty())
            .collect();
        let mut l = IdList::default();
        for (i, t) in toks.iter().enumerate() {
            let mut t = t.to_uppercase();
            if t == "TG" && i + 1 < toks.len() {
                continue; // "TG 91": the number follows
            }
            if t.len() > 2 && t.starts_with("TG") && all_digits(&t[2..]) {
                t = t[2..].to_owned();
            }
            if let Some((a, b)) = t.split_once('-')
                && all_digits(a)
                && all_digits(b)
            {
                let (a, b) = (parse_u32(a), parse_u32(b));
                l.ranges.push((a.min(b), a.max(b)));
            } else if all_digits(&t) {
                let v = parse_u32(&t);
                l.ranges.push((v, v));
            } else {
                l.texts.push(t);
            }
        }
        l
    }

    pub fn is_empty(&self) -> bool {
        self.ranges.is_empty() && self.texts.is_empty()
    }

    pub fn match_id(&self, id: u32) -> bool {
        id != 0 && self.ranges.iter().any(|&(a, b)| id >= a && id <= b)
    }

    pub fn match_text(&self, s: &str) -> bool {
        let s = s.trim().to_uppercase();
        if s.is_empty() {
            return false;
        }
        self.texts.iter().any(|t| {
            t == "*"
                || match t.strip_suffix('*') {
                    Some(p) => s.starts_with(p),
                    None => s == *t,
                }
        })
    }

    pub fn match_target(&self, c: &CallInfo) -> bool {
        self.match_id(c.dst)
            || (!c.dst_text.is_empty() && self.match_text(&c.dst_text))
            || (self.texts.iter().any(|t| t == "*") && (c.dst != 0 || !c.dst_text.is_empty()))
    }

    pub fn match_source(&self, c: &CallInfo) -> bool {
        self.match_id(c.src) || (!c.src_text.is_empty() && self.match_text(&c.src_text))
    }

    pub fn matches(&self, c: &CallInfo) -> bool {
        self.match_target(c) || self.match_source(c)
    }
}

impl Default for MonitorSettings {
    fn default() -> Self {
        MonitorSettings {
            volume: 1.0,
            squelch_pct: 0.0,
            device: String::new(),
            record: false,
            record_dir: String::new(),
            allow_only: false,
            allow: String::new(),
            mute: String::new(),
            priority: String::new(),
            hold: String::new(),
            labels: String::new(),
            hold_sec: 0.0,
            hang_sec: 2.0,
        }
    }
}

impl CallEntry {
    pub fn seconds(&self) -> f64 {
        (self.last_sec - self.first_sec).max(0.0)
    }
}

pub(super) fn stream_key(c: &CallInfo, target: &str) -> String {
    format!(
        "{}|{}|{}",
        (c.carrier_hz / 100.0).round() as i64,
        c.slot,
        target
    )
}

pub(super) fn carrier_slot(key: &str) -> &str {
    let mut it = key.match_indices('|');
    let _ = it.next();
    match it.next() {
        Some((p, _)) => &key[..=p],
        None => key,
    }
}

/// A file name part: letters, digits, '-' and '_' only.
pub(super) fn safe(s: &str) -> String {
    let o: String = s
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' {
                c
            } else {
                '_'
            }
        })
        .collect();
    let o = o.trim_end_matches('_');
    if o.is_empty() {
        "unknown".into()
    } else {
        o.chars().take(40).collect()
    }
}

impl Monitor {
    /// A monitor for `mode`; recordings go to `<default_dir>/<mode>/<day>/`
    /// unless the settings name a folder.
    pub fn new(mode: &str, default_dir: &Path) -> Monitor {
        Monitor {
            mode: mode.to_owned(),
            default_dir: default_dir.to_path_buf(),
            inner: Mutex::new(Inner {
                set: MonitorSettings::default(),
                allow: IdList::default(),
                mute: IdList::default(),
                prio: IdList::default(),
                hold: IdList::default(),
                hold_last: 0.0,
                label_num: HashMap::new(),
                label_src: HashMap::new(),
                label_text: HashMap::new(),
                generation: 1,
                next_id: 1,
                live: BTreeMap::new(),
                hist: VecDeque::new(),
                cur: String::new(),
                cur_last: -1e9,
                cur_prio: false,
                last_verdict: HashMap::new(),
            }),
            clock: Mutex::new((None, None)),
            t0: Instant::now(),
        }
    }
    pub fn mode(&self) -> &str {
        &self.mode
    }
    pub(super) fn lock(&self) -> std::sync::MutexGuard<'_, Inner> {
        self.inner.lock().unwrap_or_else(|e| e.into_inner())
    }
    pub(super) fn now(&self) -> f64 {
        let c = self.clock.lock().unwrap_or_else(|e| e.into_inner());
        match &c.0 {
            Some(f) => f(),
            None => self.t0.elapsed().as_secs_f64(),
        }
    }
    pub(super) fn wall(&self) -> i64 {
        let c = self.clock.lock().unwrap_or_else(|e| e.into_inner());
        match &c.1 {
            Some(f) => f(),
            None => unix_now(),
        }
    }
    /// Tests: the clocks (monotonic seconds, Unix seconds).
    pub fn set_clock(&self, mono: Clock, wall: Option<Wall>) {
        *self.clock.lock().unwrap_or_else(|e| e.into_inner()) = (Some(mono), wall);
    }
    pub fn settings(&self) -> MonitorSettings {
        self.lock().set.clone()
    }
    /// Changes with every `set_settings` (a receiver reopens its output when
    /// the device changed).
    pub fn settings_gen(&self) -> u64 {
        self.lock().generation
    }
    pub fn volume(&self) -> f32 {
        self.lock().set.volume
    }
    pub fn set_settings(&self, s: MonitorSettings) {
        let t = self.now();
        let mut g = self.lock();
        let stop_rec = g.set.record && !s.record;
        g.set = s;
        let st = &mut g.set;
        st.volume = if st.volume.is_finite() {
            st.volume.clamp(0.0, 1.0)
        } else {
            1.0
        };
        st.squelch_pct = if st.squelch_pct.is_finite() {
            st.squelch_pct.clamp(0.0, 100.0)
        } else {
            0.0
        };
        st.hang_sec = if st.hang_sec.is_finite() {
            st.hang_sec.clamp(0.2, 30.0)
        } else {
            2.0
        };
        st.hold_sec = if st.hold_sec.is_finite() {
            st.hold_sec.max(0.0)
        } else {
            0.0
        };
        apply(&mut g);
        g.hold_last = t;
        g.generation += 1;
        if stop_rec {
            for l in g.live.values_mut() {
                if let Some(r) = &mut l.rec
                    && let Some(w) = r.w.take()
                {
                    let _ = w.finish();
                }
            }
        }
    }
    /// The label of the call's target (or source).
    pub fn label(&self, c: &CallInfo) -> String {
        label_of(&self.lock(), c)
    }
    pub fn source_label(&self, c: &CallInfo) -> String {
        src_label_of(&self.lock(), c)
    }
}
