// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! "Record each call" (as the C++ voice monitor's "Record calls"): every
//! voice call the receiver plays becomes a WAV file with a JSON file of its
//! details, in `<recordings>/Calls/<date>/`, named by the time (UTC), the
//! mode, the frequency, the talkgroup or destination and the source.
//!
//! The calls are the ones of the Calls tab: the same list
//! ([`crate::widgets::calls::CallsPanel`]) is fed with the same decodes here,
//! less the data (messages, positions, control blocks), which have no voice.
//! One call is recorded at a time (the receiver plays one): the newest that
//! is on the air, kept until it ends. Encrypted calls are never recorded.
//! An engine tap copies the sound to a worker thread, which writes the files
//! ([`super::call_file`]); this side only says when a call starts and ends.

use super::call_file::{CallFile, Done, json_str};
use crate::widgets::calls::{Call, CallsPanel, End};
use rusty_air_sdr_audio::timefmt::Utc;
use rusty_air_sdr_core::ModeId;
use rusty_air_sdr_engine::{Tap, TapCtx, TapEvent, TapMask};
use rusty_air_sdr_modes::registry;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, SyncSender, sync_channel};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime};

/// A call that the list no longer counts as on the air still records while it has sound this recently.
const QUIET: Duration = Duration::from_secs(2);
/// After the end of a call, the sound still in the pipeline goes into its file for this long.
const END_TAIL: Duration = Duration::from_millis(500);
/// A decode with one of these fields is data (a text message, a position, a control block such as a
/// channel grant): it has a source and a destination but no voice on this channel, so it is never a call to record.
const DATA_KEYS: [&str; 6] = ["opcode", "format", "text", "latitude", "pos", "data"];

fn is_data(d: &rusty_air_sdr_core::Decode) -> bool {
    d.fields.iter().any(|f| DATA_KEYS.contains(&f.0.as_str()))
}

enum Msg {
    Audio(Vec<f32>, u16, u32),
    Start(PathBuf),
    Finish(String),
    Discard,
    #[cfg(test)]
    Sync(SyncSender<()>),
}

#[derive(Default)]
struct Shared {
    /// Milliseconds since `epoch` of the last block with sound.
    loud_ms: AtomicU64,
    files: AtomicU64,
    last_file: Mutex<String>,
    error: Mutex<String>,
}

struct Current {
    id: u64,
    mode: ModeId,
    freq_hz: f64,
    path: PathBuf,
    /// The call ended at this time; the file closes [`END_TAIL`] later.
    ending: Option<Instant>,
}

/// The recorder of the calls. Keep it for the life of the app.
pub(super) struct CallRecorder {
    on: Arc<AtomicBool>,
    tx: SyncSender<Msg>,
    shared: Arc<Shared>,
    epoch: Instant,
    calls: CallsPanel,
    cur: Option<Current>,
    /// Where the receiver listened when the call started: running, mode, frequency.
    scope: (bool, Option<ModeId>, f64),
}

impl Default for CallRecorder {
    fn default() -> Self {
        let (tx, rx) = sync_channel(512);
        let shared = Arc::new(Shared::default());
        let epoch = Instant::now();
        let s = shared.clone();
        let _ = std::thread::Builder::new().name("rusty-air-sdr-callrec".into()).spawn(move || work(&rx, &s, epoch));
        CallRecorder { on: Arc::new(AtomicBool::new(false)), tx, shared, epoch, calls: CallsPanel::default(), cur: None, scope: (false, None, 0.0) }
    }
}

fn work(rx: &Receiver<Msg>, s: &Shared, epoch: Instant) {
    let mut f = CallFile::default();
    let fail = |e: std::io::Error| {
        if let Ok(mut g) = s.error.lock() {
            *g = format!("call recording: {e}");
        }
    };
    while let Ok(m) = rx.recv() {
        match m {
            Msg::Audio(pcm, ch, rate) => match f.audio(&pcm, ch, rate) {
                Ok(true) => s.loud_ms.store(epoch.elapsed().as_millis() as u64, Ordering::Relaxed),
                Ok(false) => {}
                Err(e) => fail(e),
            },
            Msg::Start(p) => {
                if let Err(e) = f.start(&p) {
                    fail(e);
                }
            }
            Msg::Finish(json) => match f.finish(Some(&json)) {
                Ok(Done::Saved(p, _)) => {
                    s.files.fetch_add(1, Ordering::Relaxed);
                    if let Ok(mut g) = s.last_file.lock() {
                        *g = p.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
                    }
                }
                Ok(_) => {}
                Err(e) => fail(e),
            },
            Msg::Discard => f.discard(),
            #[cfg(test)]
            Msg::Sync(t) => {
                let _ = t.send(());
            }
        }
    }
    let _ = f.finish(None);
}

struct CallTap {
    on: Arc<AtomicBool>,
    tx: SyncSender<Msg>,
}

impl Tap for CallTap {
    fn name(&self) -> &str {
        "call recorder"
    }
    fn wants(&self) -> TapMask {
        if self.on.load(Ordering::Relaxed) { TapMask::AUDIO } else { TapMask::NONE }
    }
    fn event(&mut self, ev: &TapEvent<'_>, _ctx: &mut TapCtx) {
        if let TapEvent::Audio(a) = ev {
            // lost quietly when the worker is behind (a slow disk): the call goes on
            let _ = self.tx.try_send(Msg::Audio(a.samples.clone(), a.channels, a.rate));
        }
    }
}

/// A file-name part: letters, digits and '-', the rest '_'.
fn part(s: &str) -> String {
    s.trim().chars().map(|c| if c.is_ascii_alphanumeric() || c == '-' { c } else { '_' }).collect()
}

fn known(v: &str) -> bool {
    !matches!(v.trim(), "" | "?" | "-1" | "-")
}

/// `<dir>/Calls/2026-12-11/180700_dmr_403.775MHz_TG9_from_2620001.wav` (UTC).
pub(super) fn call_path(dir: &Path, c: &Call, freq_hz: f64) -> PathBuf {
    let t = Utc::from_system(c.start);
    let mut stem = format!("{}_{}", t.time_compact(), part(c.mode.0));
    if freq_hz > 0.0 && freq_hz.is_finite() {
        stem += &format!("_{:.3}MHz", freq_hz / 1e6);
    }
    if known(&c.to) {
        stem += &if c.group { format!("_TG{}", part(&c.to)) } else { format!("_to_{}", part(&c.to)) };
    } else if known(&c.call_id) {
        stem += &format!("_call{}", part(&c.call_id));
    }
    if known(&c.from) {
        stem += &format!("_from_{}", part(&c.from));
    }
    let day = dir.join("Calls").join(t.date_iso());
    let mut p = day.join(format!("{stem}.wav"));
    for k in 2..1000 {
        if !p.exists() {
            break;
        }
        p = day.join(format!("{stem}_{k}.wav"));
    }
    p
}

/// The details of a call, for the JSON file (`audio_s` and `file` are filled in by the writer).
pub(super) fn call_json(c: &Call, freq_hz: f64, end: SystemTime) -> String {
    let opt = |v: &str| if known(v) { json_str(v) } else { "null".into() };
    let mut j = String::from("{\n");
    j += &format!("  \"mode\": {},\n  \"mode_name\": {},\n", json_str(c.mode.0), json_str(registry::name(c.mode)));
    j += &format!("  \"frequency_hz\": {freq_hz:.0},\n");
    j += &format!("  \"name\": {},\n  \"to\": {},\n  \"from\": {},\n  \"group\": {},\n", json_str(&c.name()), opt(&c.to), opt(&c.from), c.group);
    j += &format!("  \"slot\": {},\n  \"call_id\": {},\n  \"network\": {},\n", opt(&c.slot), opt(&c.call_id), opt(&c.network));
    j += &format!("  \"emergency\": {},\n", c.emergency);
    j += &format!("  \"start_utc\": {},\n  \"end_utc\": {},\n", json_str(&crate::format::iso_utc(c.start)), json_str(&crate::format::iso_utc(end)));
    j += &format!("  \"length_s\": {:.2},\n", c.length_s());
    if let Some(e) = c.errors_pct {
        j += &format!("  \"errors_pct\": {e:.1},\n");
    }
    j += "  \"details\": {";
    let d: Vec<String> = c.details.iter().map(|(k, v)| format!("{}: {}", json_str(k), json_str(v))).collect();
    j += &d.join(", ");
    j += "},\n  \"audio_s\": 0,\n  \"file\": \"\"\n}\n";
    j
}

impl CallRecorder {
    pub(super) fn tap(&self) -> Box<dyn Tap> {
        Box::new(CallTap { on: self.on.clone(), tx: self.tx.clone() })
    }

    /// Files saved, the call being recorded, the last file, the last error.
    pub(super) fn status(&self) -> (u64, Option<String>, String, String) {
        let now = self.cur.as_ref().and_then(|c| self.calls.find(c.id)).map(Call::name);
        let last = self.shared.last_file.lock().map(|g| g.clone()).unwrap_or_default();
        let err = self.shared.error.lock().map(|g| g.clone()).unwrap_or_default();
        (self.shared.files.load(Ordering::Relaxed), now, last, err)
    }

    /// A call is being recorded now.
    pub(super) fn busy(&self) -> bool {
        self.cur.is_some()
    }

    fn quiet(&self) -> bool {
        let ms = self.epoch.elapsed().as_millis() as u64;
        ms.saturating_sub(self.shared.loud_ms.load(Ordering::Relaxed)) > QUIET.as_millis() as u64
    }

    fn end_current(&mut self, keep: bool) {
        if let Some(cur) = self.cur.take() {
            let m = match self.calls.find(cur.id) {
                Some(c) if keep && !c.encrypted => Msg::Finish(call_json(c, cur.freq_hz, SystemTime::now())),
                _ => Msg::Discard,
            };
            // the start and the end of a call are never dropped: wait for room
            let _ = self.tx.send(m);
        }
    }

    /// A new engine: the call of before is over.
    pub(super) fn reset(&mut self) {
        self.end_current(true);
    }

    /// Each frame: `on` is the setting, the decodes are those of the frame.
    pub(super) fn tick(&mut self, on: bool, dir: &str, snap: &rusty_air_sdr_engine::Snapshot, decodes: &[rusty_air_sdr_core::Decode]) {
        self.on.store(on, Ordering::Relaxed);
        let freq = snap.center + snap.offset;
        self.calls.scope(snap.running, snap.mode, freq);
        let voice: Vec<_> = decodes.iter().filter(|d| !is_data(d)).cloned().collect();
        self.calls.push(&voice);
        self.calls.tick(SystemTime::now());
        if !on {
            self.end_current(true);
            return;
        }
        let scope = (snap.running, snap.mode, freq);
        let moved = scope.0 != self.scope.0 || scope.1 != self.scope.1 || (scope.2 - self.scope.2).abs() > 1000.0;
        // the newest call on the air that may be recorded
        let next = self.calls.calls().filter(|c| c.active && !c.encrypted).max_by_key(|c| c.last).map(|c| c.id);
        let quiet = self.quiet();
        if let Some(cur) = &mut self.cur {
            match self.calls.find(cur.id) {
                None => self.end_current(true),
                Some(c) if c.encrypted => self.end_current(false),
                Some(c) => {
                    let over = c.end != End::Open || (!c.active && (quiet || next.is_some()));
                    if moved || (over && next.is_some_and(|n| n != cur.id)) {
                        self.end_current(true);
                    } else if over {
                        let t = *cur.ending.get_or_insert_with(Instant::now);
                        if t.elapsed() >= END_TAIL {
                            self.end_current(true);
                        }
                    } else {
                        cur.ending = None;
                    }
                }
            }
        }
        if self.cur.is_none()
            && let Some(id) = next
            && let Some(c) = self.calls.find(id)
            && c.end == End::Open
        {
            let path = call_path(Path::new(dir), c, freq);
            let _ = self.tx.send(Msg::Start(path.clone()));
            self.cur = Some(Current { id, mode: c.mode, freq_hz: freq, path, ending: None });
            self.scope = scope;
        }
    }

    /// The file of the call being recorded (tests).
    #[cfg(test)]
    pub(super) fn current(&self) -> Option<(ModeId, PathBuf)> {
        self.cur.as_ref().map(|c| (c.mode, c.path.clone()))
    }

    /// Hands a block of sound to the worker as the tap does (tests).
    #[cfg(test)]
    pub(super) fn feed(&self, a: &rusty_air_sdr_core::AudioBlock) {
        let _ = self.tx.send(Msg::Audio(a.samples.clone(), a.channels, a.rate));
    }

    /// Waits until the worker wrote what it got (tests).
    #[cfg(test)]
    pub(super) fn flush(&self) {
        let (t, r) = sync_channel(1);
        let _ = self.tx.send(Msg::Sync(t));
        let _ = r.recv_timeout(Duration::from_secs(5));
    }
}
