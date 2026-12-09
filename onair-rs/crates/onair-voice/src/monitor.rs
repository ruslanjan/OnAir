// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The voice monitor of the digital voice modes (port of the C++
//! `voice/voice_monitor`): DMR, P25, NXDN, dPMR, D-STAR, Yaesu System
//! Fusion, TETRA, M17. One per mode. For each voice frame the caller asks
//! [`Monitor::offer`] whether the call may be played, then hands the played
//! sound to [`Monitor::audio`] for the recording. The monitor keeps the calls
//! heard (active and history), plays one call at a time per mode, and
//! applies the user's rules: allow list, mute list, priority list, hold on
//! one talkgroup, a squelch on the frame error rate, and the recording of
//! each played call to a WAV file with a JSON file of its details.
//!
//! Encrypted calls are never played or recorded: they are listed, nothing
//! more. Every method may be called from any thread (one mutex). The file
//! work happens under that mutex, so call the monitor from a worker thread,
//! never from the engine thread (see [`crate::tap::VoiceMonitorTap`]).

use onair_audio::timefmt::{Utc, unix_now};
use onair_audio::wav::WavWriter;
use std::collections::{BTreeMap, HashMap, VecDeque};
use std::path::{Path, PathBuf};
use std::sync::Mutex;
use std::time::Instant;

/// What the monitor answered for a voice frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Verdict {
    /// Played (and recorded when recording is on).
    Play,
    /// Another call of this mode is being played.
    #[default]
    Busy,
    /// A priority call is being played.
    LowerPriority,
    Muted,
    /// Not on the allow list.
    Filtered,
    /// The monitor holds another talkgroup.
    NotHeld,
    /// The frame error rate is above the squelch.
    Squelched,
    Encrypted,
    /// The voice codec plug-in is not installed.
    NoCodec,
}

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

/// One voice frame's call, as the receiver knows it.
#[derive(Debug, Clone, PartialEq)]
pub struct CallInfo {
    /// Radio IDs (0: not known).
    pub src: u32,
    pub dst: u32,
    /// `dst` is a talkgroup.
    pub group: bool,
    /// Timeslot or channel on the carrier (0: none).
    pub slot: i32,
    /// The carrier (0: the tuned one).
    pub carrier_hz: f64,
    pub encrypted: bool,
    pub codec_missing: bool,
    pub emergency: bool,
    /// Bit error rate of the frame 0..1 (-1: not known).
    pub error_rate: f32,
    /// Callsigns or names when the mode has no numeric IDs.
    pub src_text: String,
    pub dst_text: String,
    /// Talker alias.
    pub alias: String,
    /// The channel's access code as shown: "CC 1", "NAC 293".
    pub access: String,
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

fn all_digits(s: &str) -> bool {
    !s.is_empty() && s.bytes().all(|c| c.is_ascii_digit())
}

fn parse_u32(s: &str) -> u32 {
    s.parse::<u64>()
        .map(|v| v.min(u64::from(u32::MAX)) as u32)
        .unwrap_or(0)
}

/// A list of IDs as the user types it: numbers, ranges "100-199",
/// callsigns, "LY*" prefixes, separated by commas, spaces or new lines.
/// "TG" before a number is ignored.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct IdList {
    ranges: Vec<(u32, u32)>,
    /// Upper case; a trailing '*' is a prefix.
    texts: Vec<String>,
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

/// The user's settings of one mode's monitor.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct MonitorSettings {
    /// The mode's volume 0..1.
    pub volume: f32,
    /// Frames with a bit error rate above this many percent are not played (0: off).
    pub squelch_pct: f32,
    /// Output device ("" the system default).
    pub device: String,
    /// Record each played call.
    pub record: bool,
    /// "" the default folder.
    pub record_dir: String,
    /// Play only the calls on the allow list.
    pub allow_only: bool,
    pub allow: String,
    pub mute: String,
    pub priority: String,
    /// Only this talkgroup is played.
    pub hold: String,
    /// "91=Worldwide" per line; "RID 3120123=LY1ABC Jonas" names a source radio.
    pub labels: String,
    /// A hold lets go after this long without a call on it (0: never).
    pub hold_sec: f64,
    /// A call is over after this long without a frame.
    pub hang_sec: f64,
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

/// A call as listed.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CallEntry {
    pub id: u64,
    /// The last frame's (what is known stays known).
    pub info: CallInfo,
    /// carrier | slot | target
    pub key: String,
    /// Monitor clock, seconds.
    pub first_sec: f64,
    pub last_sec: f64,
    /// Unix time.
    pub wall_start: i64,
    pub wall_end: i64,
    pub verdict: Verdict,
    pub frames: u64,
    pub played: u64,
    /// Smoothed bit error rate (-1: not known).
    pub error_rate: f32,
    pub active: bool,
    pub priority: bool,
    /// The label of the target.
    pub label: String,
    /// The name of the source radio.
    pub src_label: String,
    /// The recording (empty: none).
    pub file: PathBuf,
}

impl CallEntry {
    pub fn seconds(&self) -> f64 {
        (self.last_sec - self.first_sec).max(0.0)
    }
}

/// One heard radio, summed over the calls.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Heard {
    /// "id:3120123" or "txt:LY1ABC"
    pub key: String,
    pub last: CallInfo,
    pub name: String,
    pub calls: u32,
    /// Airtime.
    pub seconds: f64,
    pub last_wall: i64,
    pub error_rate: f32,
    pub emergency: bool,
}

struct Rec {
    w: Option<WavWriter>,
    path: PathBuf,
    rate: u32,
}

struct Live {
    e: CallEntry,
    rec: Option<Rec>,
}

struct Inner {
    set: MonitorSettings,
    allow: IdList,
    mute: IdList,
    prio: IdList,
    hold: IdList,
    hold_last: f64,
    label_num: HashMap<u32, String>,
    label_src: HashMap<u32, String>,
    label_text: HashMap<String, String>,
    generation: u64,
    next_id: u64,
    live: BTreeMap<String, Live>,
    hist: VecDeque<CallEntry>,
    cur: String,
    cur_last: f64,
    cur_prio: bool,
    last_verdict: HashMap<Verdict, f64>,
}

type Clock = Box<dyn Fn() -> f64 + Send>;
type Wall = Box<dyn Fn() -> i64 + Send>;

/// The monitor of one mode.
pub struct Monitor {
    mode: String,
    default_dir: PathBuf,
    inner: Mutex<Inner>,
    clock: Mutex<(Option<Clock>, Option<Wall>)>,
    t0: Instant,
}

fn stream_key(c: &CallInfo, target: &str) -> String {
    format!(
        "{}|{}|{}",
        (c.carrier_hz / 100.0).round() as i64,
        c.slot,
        target
    )
}

fn carrier_slot(key: &str) -> &str {
    let mut it = key.match_indices('|');
    let _ = it.next();
    match it.next() {
        Some((p, _)) => &key[..=p],
        None => key,
    }
}

/// A file name part: letters, digits, '-' and '_' only.
fn safe(s: &str) -> String {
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

    fn lock(&self) -> std::sync::MutexGuard<'_, Inner> {
        self.inner.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn now(&self) -> f64 {
        let c = self.clock.lock().unwrap_or_else(|e| e.into_inner());
        match &c.0 {
            Some(f) => f(),
            None => self.t0.elapsed().as_secs_f64(),
        }
    }

    fn wall(&self) -> i64 {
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

    fn finish_locked(&self, g: &mut Inner, l: &mut Live, wall: i64) {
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

    /// Hold the talkgroup being played (or the newest call).
    pub fn hold_current(&self) {
        let tok = {
            let g = self.lock();
            if let Some(l) = g.live.get(&g.cur) {
                l.e.info.target_token()
            } else if let Some(l) = g
                .live
                .values()
                .max_by(|a, b| a.e.last_sec.total_cmp(&b.e.last_sec))
            {
                l.e.info.target_token()
            } else {
                g.hist
                    .front()
                    .map(|e| e.info.target_token())
                    .unwrap_or_default()
            }
        };
        if !tok.is_empty() {
            self.hold_target(&tok);
        }
    }

    pub fn release_hold(&self) {
        self.hold_target("");
    }

    /// Add to the mute list.
    pub fn mute_token(&self, token: &str) {
        let tok = token.trim();
        if tok.is_empty() {
            return;
        }
        let mut s = self.settings();
        let l = IdList::parse(&s.mute);
        if l.match_text(tok) || (all_digits(tok) && l.match_id(parse_u32(tok))) {
            return;
        }
        if !s.mute.is_empty() {
            s.mute.push_str(", ");
        }
        s.mute.push_str(tok);
        self.set_settings(s);
    }

    /// Seconds since the last frame that got this verdict (None: never).
    pub fn since(&self, v: Verdict) -> Option<f64> {
        let t = self.now();
        self.lock().last_verdict.get(&v).map(|x| t - x)
    }

    /// Who was heard, newest first.
    pub fn heard(&self, max: usize) -> Vec<Heard> {
        let g = self.lock();
        let mut by: BTreeMap<String, (Heard, u32)> = BTreeMap::new();
        for e in g.live.values().map(|l| &l.e).chain(g.hist.iter()) {
            let key = if e.info.src != 0 {
                format!("id:{}", e.info.src)
            } else if !e.info.src_text.is_empty() {
                format!("txt:{}", e.info.src_text.to_uppercase())
            } else {
                continue;
            };
            let (h, n_err) = by.entry(key.clone()).or_insert_with(|| {
                (
                    Heard {
                        key,
                        error_rate: -1.0,
                        ..Default::default()
                    },
                    0,
                )
            });
            let w = if e.wall_end != 0 {
                e.wall_end
            } else {
                e.wall_start
            };
            h.calls += 1;
            h.seconds += e.seconds();
            if e.error_rate >= 0.0 {
                let prev = if h.error_rate < 0.0 {
                    0.0
                } else {
                    h.error_rate * *n_err as f32
                };
                *n_err += 1;
                h.error_rate = (prev + e.error_rate) / *n_err as f32;
            }
            h.emergency |= e.info.emergency;
            if w >= h.last_wall {
                h.last_wall = w;
                h.last = e.info.clone();
                h.name = if e.src_label.is_empty() {
                    src_label_of(&g, &e.info)
                } else {
                    e.src_label.clone()
                };
            }
        }
        let mut out: Vec<Heard> = by.into_values().map(|(h, _)| h).collect();
        out.sort_by(|a, b| b.last_wall.cmp(&a.last_wall).then(a.key.cmp(&b.key)));
        out.truncate(max);
        out
    }

    /// The settings as JSON text.
    pub fn save_settings(&self) -> String {
        serde_json::to_string(&self.settings()).unwrap_or_default()
    }

    /// Bad text gives the defaults.
    pub fn load_settings(&self, text: &str) {
        self.set_settings(serde_json::from_str(text).unwrap_or_default());
    }
}

impl Drop for Monitor {
    fn drop(&mut self) {
        let wall = self.wall();
        let mut g = self.lock();
        let keys: Vec<String> = g.live.keys().cloned().collect();
        for k in keys {
            if let Some(mut l) = g.live.remove(&k) {
                self.finish_locked(&mut g, &mut l, wall);
            }
        }
    }
}

fn apply(g: &mut Inner) {
    g.allow = IdList::parse(&g.set.allow);
    g.mute = IdList::parse(&g.set.mute);
    g.prio = IdList::parse(&g.set.priority);
    g.hold = IdList::parse(&g.set.hold);
    g.label_num.clear();
    g.label_src.clear();
    g.label_text.clear();
    for line in g.set.labels.split(['\n', ';']) {
        let Some((k, v)) = line.split_once('=') else {
            continue;
        };
        let mut k = k.trim().to_uppercase();
        let v = v.trim();
        let mut radio = false;
        if k.len() > 3 && k.starts_with("RID") && k.as_bytes()[3].is_ascii_whitespace() {
            k = k[3..].trim().to_owned();
            radio = true;
        } else if k.len() > 2 && k.starts_with("TG") {
            k = k[2..].trim().to_owned();
        }
        if k.is_empty() || v.is_empty() {
            continue;
        }
        if all_digits(&k) {
            let id = parse_u32(&k);
            if radio {
                g.label_src.insert(id, v.to_owned());
            } else {
                g.label_num.insert(id, v.to_owned());
            }
        } else {
            g.label_text.insert(k, v.to_owned());
        }
    }
}

fn label_of(g: &Inner, c: &CallInfo) -> String {
    let text = |s: &str| g.label_text.get(&s.trim().to_uppercase()).cloned();
    if c.dst != 0
        && let Some(v) = g.label_num.get(&c.dst)
    {
        return v.clone();
    }
    if !c.dst_text.is_empty()
        && let Some(v) = text(&c.dst_text)
    {
        return v;
    }
    if c.src != 0
        && let Some(v) = g.label_num.get(&c.src)
    {
        return v.clone();
    }
    if !c.src_text.is_empty()
        && let Some(v) = text(&c.src_text)
    {
        return v;
    }
    String::new()
}

fn src_label_of(g: &Inner, c: &CallInfo) -> String {
    if c.src != 0
        && let Some(v) = g.label_src.get(&c.src).or_else(|| g.label_num.get(&c.src))
    {
        return v.clone();
    }
    if !c.src_text.is_empty()
        && let Some(v) = g.label_text.get(&c.src_text.trim().to_uppercase())
    {
        return v.clone();
    }
    String::new()
}

/// The kind of name list to import.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ListKind {
    /// Decide by the header (RADIO_ID / CALLSIGN: radios).
    Auto,
    Talkgroups,
    Radios,
}

fn split_record(line: &str, d: char) -> Vec<String> {
    let mut f = Vec::new();
    let mut cur = String::new();
    let mut q = false;
    let mut it = line.chars().peekable();
    while let Some(ch) = it.next() {
        if q {
            if ch == '"' {
                if it.peek() == Some(&'"') {
                    cur.push('"');
                    it.next();
                } else {
                    q = false;
                }
            } else {
                cur.push(ch);
            }
        } else if ch == '"' {
            q = true;
        } else if ch == d {
            f.push(cur.trim().to_owned());
            cur.clear();
        } else {
            cur.push(ch);
        }
    }
    f.push(cur.trim().to_owned());
    f
}

fn clean_name(v: &str) -> String {
    let v: String = v
        .chars()
        .map(|c| {
            if c == '=' || c == ';' || c.is_control() {
                ' '
            } else {
                c
            }
        })
        .collect();
    let mut o = String::new();
    for w in v.split(' ').filter(|w| !w.is_empty()) {
        if !o.is_empty() {
            o.push(' ');
        }
        o.push_str(w);
    }
    if o.len() > 64 {
        let mut cut = 64;
        while !o.is_char_boundary(cut) {
            cut -= 1;
        }
        o.truncate(cut);
    }
    o.trim().to_owned()
}

/// Turns a name list (RadioID.net `user.csv`, BrandMeister / TGIF
/// talkgroup lists, or "id,name" / "id;name" / "id<TAB>name" / "id=name"
/// lines) into label lines ("91=Worldwide"; radios as "RID 3120123=LY1ABC
/// Jonas"). Returns the text and the number of lines made.
pub fn import_labels(text: &str, kind: ListKind) -> (String, usize) {
    let mut lines: Vec<&str> = text
        .lines()
        .map(|l| l.trim_end_matches('\r'))
        .filter(|l| !l.trim().is_empty())
        .collect();
    if let Some(f) = lines.first_mut() {
        *f = f.trim_start_matches('\u{feff}');
    }
    let Some(first) = lines.first() else {
        return (String::new(), 0);
    };
    let mut d = ',';
    let mut best = 0;
    for c in [',', ';', '\t', '='] {
        let k = first.matches(c).count();
        if k > best {
            best = k;
            d = c;
        }
    }
    let head = split_record(first, d);
    let h0 = head[0].to_uppercase();
    let header = !all_digits(&head[0])
        && !(h0.len() > 2 && h0.starts_with("TG") && all_digits(h0[2..].trim()));
    let (mut c_call, mut c_first, mut c_last, mut c_name) = (None, None, None, None);
    let mut radios = kind == ListKind::Radios;
    if header {
        for (i, h) in head.iter().enumerate() {
            match h.to_uppercase().as_str() {
                "CALLSIGN" | "CALL" | "CALL SIGN" => c_call = Some(i),
                "NAME" => c_name = Some(i),
                "FIRST_NAME" | "FIRST NAME" | "FIRSTNAME" => c_first = Some(i),
                "LAST_NAME" | "LAST NAME" | "LASTNAME" => c_last = Some(i),
                "TALKGROUP" | "DESCRIPTION" | "LABEL" | "ALIAS" if c_name.is_none() => {
                    c_name = Some(i)
                }
                _ => {}
            }
        }
        if kind == ListKind::Auto {
            radios = c_call.is_some()
                || matches!(h0.as_str(), "RADIO_ID" | "RADIO ID" | "DMR ID" | "DMR_ID");
        }
    }
    let mut out = String::new();
    let mut n = 0;
    for line in lines.iter().skip(usize::from(header)) {
        let f = split_record(line, d);
        if f.len() < 2 {
            continue;
        }
        let mut id = f[0].clone();
        if id.len() > 2 && id.to_uppercase().starts_with("TG") {
            id = id[2..].trim().to_owned();
        }
        if !all_digits(&id) || id.len() > 10 {
            continue;
        }
        let at = |c: Option<usize>| c.and_then(|c| f.get(c)).cloned().unwrap_or_default();
        let name = if header && (c_call.is_some() || c_first.is_some()) {
            [at(c_call), at(c_first), at(c_last)]
                .into_iter()
                .filter(|p| !p.is_empty())
                .collect::<Vec<_>>()
                .join(" ")
        } else if header && c_name.is_some_and(|c| c < f.len()) {
            at(c_name)
        } else {
            f[1].clone()
        };
        let name = clean_name(&name);
        if name.is_empty() {
            continue;
        }
        let idn: u64 = id.parse().unwrap_or(0);
        out.push_str(&format!(
            "{}{idn}={name}\n",
            if radios { "RID " } else { "" }
        ));
        n += 1;
    }
    (out, n)
}

/// `existing` + `added` label lines; the same key in `added` replaces the
/// old line. Keys compare without case.
pub fn merge_labels(existing: &str, added: &str) -> String {
    let key = |l: &str| {
        l.split_once('=')
            .map(|(k, _)| k.trim().to_uppercase())
            .unwrap_or_default()
    };
    let lines = |t: &str| -> Vec<String> {
        t.split('\n')
            .map(str::trim)
            .filter(|l| !l.is_empty())
            .map(str::to_owned)
            .collect()
    };
    let add_lines = lines(added);
    let mut add: HashMap<String, String> = HashMap::new();
    for l in &add_lines {
        let k = key(l);
        if !k.is_empty() {
            add.insert(k, l.clone());
        }
    }
    let mut out = String::new();
    for l in lines(existing) {
        let k = key(&l);
        if !k.is_empty() && add.contains_key(&k) {
            continue;
        }
        out.push_str(&l);
        out.push('\n');
    }
    for l in &add_lines {
        let k = key(l);
        if !k.is_empty() && add.get(&k) == Some(l) {
            out.push_str(l);
            out.push('\n');
            add.remove(&k);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;
    use std::sync::atomic::{AtomicU64, Ordering};

    fn clocked(dir: &Path) -> (Monitor, Arc<AtomicU64>) {
        let m = Monitor::new("dmr", dir);
        let t = Arc::new(AtomicU64::new(0));
        let t2 = t.clone();
        let t3 = t.clone();
        m.set_clock(
            Box::new(move || t2.load(Ordering::Relaxed) as f64 / 1000.0),
            Some(Box::new(move || {
                1_792_232_100 + (t3.load(Ordering::Relaxed) / 1000) as i64
            })),
        );
        (m, t)
    }

    fn call(src: u32, dst: u32, slot: i32) -> CallInfo {
        CallInfo {
            src,
            dst,
            slot,
            ..Default::default()
        }
    }

    #[test]
    fn id_lists() {
        let l = IdList::parse("TG 91, 100-199;LY*  3120123\nTG2350");
        assert!(l.match_id(91) && l.match_id(150) && l.match_id(2350) && l.match_id(3120123));
        assert!(!l.match_id(0) && !l.match_id(200));
        assert!(l.match_text("ly1abc") && !l.match_text("SP1ABC"));
        assert!(l.matches(&call(5, 91, 1)));
        assert!(IdList::parse("*").match_target(&call(0, 1, 0)));
        assert!(IdList::parse("").is_empty());
        assert!(IdList::parse("99999999999").match_id(u32::MAX));
    }

    #[test]
    fn one_call_at_a_time_and_priority() {
        let d = std::env::temp_dir();
        let (m, t) = clocked(&d);
        let s = MonitorSettings {
            priority: "TG 9".into(),
            ..Default::default()
        };
        m.set_settings(s);
        assert_eq!(m.offer(&call(1, 91, 1)), Verdict::Play);
        t.store(100, Ordering::Relaxed);
        assert_eq!(m.offer(&call(2, 92, 2)), Verdict::Busy);
        assert_eq!(m.offer(&call(1, 91, 1)), Verdict::Play);
        assert_eq!(m.offer(&call(3, 9, 2)), Verdict::Play); // priority takes over
        assert_eq!(m.offer(&call(1, 91, 1)), Verdict::LowerPriority);
        assert_eq!(m.calls().len(), 3);
        assert_eq!(m.now_talking().unwrap().info.dst, 9);
        // after the hang the calls end and go to the history
        t.store(5000, Ordering::Relaxed);
        m.housekeep();
        assert!(m.calls().is_empty());
        assert_eq!(m.history("", 10).len(), 3);
        assert_eq!(m.history("tg 92", 10).len(), 1);
        assert_eq!(m.offer(&call(2, 92, 2)), Verdict::Play);
    }

    #[test]
    fn rules() {
        let d = std::env::temp_dir();
        let (m, _t) = clocked(&d);
        let s = MonitorSettings {
            mute: "92".into(),
            allow_only: true,
            allow: "91, 92, 93".into(),
            squelch_pct: 5.0,
            ..Default::default()
        };
        m.set_settings(s);
        assert_eq!(m.offer(&call(1, 92, 1)), Verdict::Muted);
        assert_eq!(m.offer(&call(1, 94, 2)), Verdict::Filtered);
        assert_eq!(
            m.offer(&CallInfo {
                error_rate: 0.1,
                ..call(1, 93, 3)
            }),
            Verdict::Squelched
        );
        assert_eq!(
            m.offer(&CallInfo {
                encrypted: true,
                ..call(1, 91, 4)
            }),
            Verdict::Encrypted
        );
        assert_eq!(
            m.offer(&CallInfo {
                codec_missing: true,
                ..call(1, 91, 5)
            }),
            Verdict::NoCodec
        );
        m.hold_target("93");
        assert_eq!(m.offer(&call(1, 91, 6)), Verdict::NotHeld);
        assert_eq!(m.offer(&call(1, 93, 7)), Verdict::Play);
        m.release_hold();
        m.mute_token("91");
        m.mute_token("91");
        assert_eq!(m.settings().mute, "92, 91");
        assert!(m.since(Verdict::Muted).is_some());
    }

    #[test]
    fn hold_lets_go_by_itself() {
        let d = std::env::temp_dir();
        let (m, t) = clocked(&d);
        m.set_settings(MonitorSettings {
            hold: "91".into(),
            hold_sec: 10.0,
            ..Default::default()
        });
        assert_eq!(m.offer(&call(1, 92, 1)), Verdict::NotHeld);
        t.store(11_000, Ordering::Relaxed);
        m.housekeep();
        assert_eq!(m.settings().hold, "");
        assert_eq!(m.offer(&call(1, 92, 1)), Verdict::Play);
    }

    #[test]
    fn target_found_later_and_new_talker() {
        let d = std::env::temp_dir();
        let (m, _t) = clocked(&d);
        assert_eq!(m.offer(&call(0, 0, 1)), Verdict::Play);
        assert_eq!(m.offer(&call(7, 91, 1)), Verdict::Play);
        assert_eq!(m.calls().len(), 1);
        assert_eq!(m.calls()[0].info.src, 7);
        m.offer(&call(8, 91, 1)); // another talker: a new call
        assert_eq!(m.calls().len(), 1);
        assert_eq!(m.history("", 10).len(), 2);
        m.end_call(&call(0, 0, 1));
        assert!(m.calls().is_empty());
    }

    #[test]
    fn records_played_calls_with_details() {
        let d = std::env::temp_dir().join(format!("onair-vm-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        let (m, t) = clocked(&d);
        m.set_settings(MonitorSettings {
            record: true,
            labels: "91=Worldwide\nRID 7=LY1ABC Jonas".into(),
            ..Default::default()
        });
        let c = call(7, 91, 1);
        assert_eq!(m.offer(&c), Verdict::Play);
        m.audio(&c, &vec![0.25; 8000], 1, 8000);
        t.store(1000, Ordering::Relaxed);
        m.offer(&c);
        m.audio(&c, &vec![0.25; 16000], 2, 8000);
        m.end_call(&c);
        let h = &m.history("worldwide", 1)[0];
        assert_eq!(h.label, "Worldwide");
        assert_eq!(h.src_label, "LY1ABC Jonas");
        let a = onair_audio::read_wav(&h.file).unwrap();
        assert_eq!((a.rate, a.channels, a.frames()), (8000, 1, 16000));
        assert!(h.file.to_string_lossy().contains("2026-10-17"));
        let js: serde_json::Value =
            serde_json::from_str(&std::fs::read_to_string(h.file.with_extension("json")).unwrap())
                .unwrap();
        assert_eq!(js["target"], "TG 91");
        assert_eq!(js["audio_seconds"], 2.0);
        let heard = m.heard(10);
        assert_eq!(heard[0].key, "id:7");
        assert_eq!(heard[0].name, "LY1ABC Jonas");
        // encrypted: never recorded
        m.audio(
            &CallInfo {
                encrypted: true,
                ..c
            },
            &[0.5; 100],
            1,
            8000,
        );
        std::fs::remove_dir_all(d).ok();
    }

    #[test]
    fn label_import_and_merge() {
        let csv = "\u{feff}RADIO_ID,CALLSIGN,FIRST_NAME,LAST_NAME,CITY\n3120123,LY1ABC,Jonas,\"Pav=ard\",Vilnius\nbad,x\n";
        let (t, n) = import_labels(csv, ListKind::Auto);
        assert_eq!(n, 1);
        assert_eq!(t, "RID 3120123=LY1ABC Jonas Pav ard\n");
        let (t, n) = import_labels("TG91;Worldwide\n2350;\"UK, Wide\"\n", ListKind::Auto);
        assert_eq!((t.as_str(), n), ("91=Worldwide\n2350=UK, Wide\n", 2));
        assert_eq!(import_labels("", ListKind::Auto).1, 0);
        let m = merge_labels("91=Old\n92=Keep\n", "91=New\n93=Add\n");
        assert_eq!(m, "92=Keep\n91=New\n93=Add\n");
    }

    #[test]
    fn settings_round_trip() {
        let m = Monitor::new("p25", &std::env::temp_dir());
        m.set_settings(MonitorSettings {
            volume: 9.0,
            mute: "1".into(),
            ..Default::default()
        });
        let s = m.save_settings();
        let m2 = Monitor::new("p25", &std::env::temp_dir());
        m2.load_settings(&s);
        assert_eq!(m2.settings().volume, 1.0);
        assert_eq!(m2.settings().mute, "1");
        m2.load_settings("{bad");
        assert_eq!(m2.settings(), MonitorSettings::default());
    }
}
