// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Engine tap for the voice monitor. Digital voice receivers (DMR, dPMR,
//! M17, NXDN, P25, TETRA, ...) send one `Decode` per call update. The tap
//! reads these fields (all are optional):
//!
//! | key | meaning |
//! |---|---|
//! | `source`, `destination` | radio IDs (numbers) or callsigns (text) |
//! | `talkgroup` | the destination is a group (also `group` = "true"/"false") |
//! | `slot` | timeslot or channel |
//! | `encrypted`, `emergency`, `codec_missing` | "true"/"yes"/"1" |
//! | `alias` | talker alias |
//! | `cc`, `nac` | access code |
//! | `ber` | bit error rate 0..1 |
//! | `carrier` | carrier in Hz |
//! | `end` | "true": the call ended (terminator) |
//!
//! The engine thread only copies into a bounded queue; a worker thread
//! calls the [`Monitor`]. The audio of the receiver goes to the call that
//! plays now (for its recording).

use crate::monitor::{CallInfo, Monitor, Verdict};
use crossbeam_channel::{Receiver, RecvTimeoutError, Sender, bounded};
use rusty_air_sdr_core::{AudioBlock, Decode};
use rusty_air_sdr_engine::{Tap, TapCtx, TapEvent, TapMask};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::thread::JoinHandle;
use std::time::Duration;

/// The Rust mode ids of the digital voice receivers.
pub const VOICE_MODES: &[&str] = &[
    "dmr",
    "dpmr_pmr446",
    "m17",
    "nxdn",
    "p25",
    "p25_phase_2",
    "tetra",
    "tetra_dmo",
    "tetrapol",
    "dstar",
    "ysf",
];

fn yes(v: &str) -> bool {
    matches!(
        v.trim().to_ascii_lowercase().as_str(),
        "true" | "yes" | "1" | "on"
    )
}

/// Reads a call from the decode fields. None when the decode has no call
/// (no source and no destination).
pub fn call_from_decode(d: &Decode) -> Option<(CallInfo, bool)> {
    let mut c = CallInfo::default();
    let mut end = false;
    let mut any = false;
    for (k, v) in &d.fields {
        let v = v.trim();
        match k.as_str() {
            "source" | "src" | "from" => {
                any = true;
                match v.parse::<u32>() {
                    Ok(n) => c.src = n,
                    Err(_) => c.src_text = v.into(),
                }
            }
            "destination" | "dst" | "to" | "talkgroup" | "tg" => {
                any = true;
                if k == "talkgroup" || k == "tg" {
                    c.group = true;
                }
                match v.parse::<u32>() {
                    Ok(n) => c.dst = n,
                    Err(_) => c.dst_text = v.into(),
                }
            }
            "group" => c.group = yes(v),
            "slot" => c.slot = v.parse().unwrap_or(0),
            "encrypted" => c.encrypted = yes(v),
            "emergency" => c.emergency = yes(v),
            "codec_missing" => c.codec_missing = yes(v),
            "alias" => c.alias = v.into(),
            "cc" => c.access = format!("CC {v}"),
            "nac" => c.access = format!("NAC {v}"),
            "ber" => c.error_rate = v.parse().unwrap_or(-1.0),
            "carrier" => c.carrier_hz = v.parse().unwrap_or(0.0),
            "end" => end = yes(v),
            _ => {}
        }
    }
    any.then_some((c, end))
}

enum Msg {
    Call(CallInfo, bool),
    Audio(Vec<f32>, usize, u32),
}

/// Counters of the tap.
#[derive(Debug, Default)]
pub struct MonitorTapStats {
    pub calls: AtomicU64,
    pub dropped: AtomicU64,
    /// Messages sent to the worker that it did not complete yet.
    pub pending: AtomicU64,
}

/// Connects a [`Monitor`] to the engine. Keep it while the tap is used.
pub struct MonitorLink {
    monitor: Arc<Monitor>,
    tx: Sender<Msg>,
    stats: Arc<MonitorTapStats>,
    stop: Arc<AtomicBool>,
    worker: Option<JoinHandle<()>>,
}

impl MonitorLink {
    pub fn new(monitor: Arc<Monitor>) -> MonitorLink {
        let (tx, rx) = bounded(256);
        let stop = Arc::new(AtomicBool::new(false));
        let stats = Arc::new(MonitorTapStats::default());
        let (m, s, st) = (monitor.clone(), stop.clone(), stats.clone());
        let worker = std::thread::Builder::new()
            .name("rusty-air-sdr-voicemon".into())
            .spawn(move || work(m, rx, s, st))
            .ok();
        MonitorLink {
            monitor,
            tx,
            stats,
            stop,
            worker,
        }
    }

    pub fn monitor(&self) -> &Arc<Monitor> {
        &self.monitor
    }

    pub fn stats(&self) -> (u64, u64) {
        (
            self.stats.calls.load(Ordering::Relaxed),
            self.stats.dropped.load(Ordering::Relaxed),
        )
    }

    /// The tap: decodes of `mode` only (all voice modes when empty).
    pub fn tap(&self, mode: &str) -> Box<dyn Tap> {
        Box::new(MonitorTap {
            mode: mode.to_owned(),
            tx: self.tx.clone(),
            stats: self.stats.clone(),
            active: false,
        })
    }

    /// Feeds a decode directly (tests, other sources). Never waits.
    pub fn push_decode(&self, d: &Decode) {
        if let Some((c, end)) = call_from_decode(d) {
            send(&self.tx, &self.stats, Msg::Call(c, end));
        }
    }

    pub fn push_audio(&self, a: &AudioBlock) {
        send(
            &self.tx,
            &self.stats,
            Msg::Audio(a.samples.clone(), a.channels.max(1) as usize, a.rate),
        );
    }

    /// Waits until the worker completed each message it got (tests).
    pub fn wait_idle(&self, max: Duration) -> bool {
        let t0 = std::time::Instant::now();
        while t0.elapsed() < max {
            if self.stats.pending.load(Ordering::Acquire) == 0 {
                return true;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        false
    }
}

impl Drop for MonitorLink {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(w) = self.worker.take() {
            let _ = w.join();
        }
    }
}

fn send(tx: &Sender<Msg>, st: &MonitorTapStats, m: Msg) {
    if let Msg::Call(..) = m {
        st.calls.fetch_add(1, Ordering::Relaxed);
    }
    // counted before the send: the worker can complete the message at once
    st.pending.fetch_add(1, Ordering::AcqRel);
    if tx.try_send(m).is_err() {
        st.pending.fetch_sub(1, Ordering::AcqRel);
        st.dropped.fetch_add(1, Ordering::Relaxed);
    }
}

fn work(m: Arc<Monitor>, rx: Receiver<Msg>, stop: Arc<AtomicBool>, st: Arc<MonitorTapStats>) {
    let mut cur: Option<CallInfo> = None;
    let mut since_house = std::time::Instant::now();
    while !stop.load(Ordering::Relaxed) {
        let got = rx.recv_timeout(Duration::from_millis(100));
        let counted = got.is_ok();
        match got {
            Ok(Msg::Call(c, end)) => {
                if end {
                    m.end_call(&c);
                    cur = None;
                } else {
                    let v = m.offer(&c);
                    if v == Verdict::Play {
                        cur = Some(c);
                    } else if cur
                        .as_ref()
                        .is_some_and(|k| k.slot == c.slot && k.carrier_hz == c.carrier_hz)
                    {
                        cur = None;
                    }
                }
            }
            Ok(Msg::Audio(pcm, ch, rate)) => {
                if let Some(c) = &cur {
                    m.audio(c, &pcm, ch, rate);
                }
            }
            Err(RecvTimeoutError::Timeout) => {}
            Err(RecvTimeoutError::Disconnected) => break,
        }
        if counted {
            st.pending.fetch_sub(1, Ordering::AcqRel);
        }
        if since_house.elapsed() > Duration::from_millis(250) {
            m.housekeep();
            since_house = std::time::Instant::now();
        }
    }
}

struct MonitorTap {
    mode: String,
    tx: Sender<Msg>,
    stats: Arc<MonitorTapStats>,
    /// The tuned mode is one this tap is for.
    active: bool,
}

impl MonitorTap {
    fn for_mode(&self, m: &str) -> bool {
        if self.mode.is_empty() {
            VOICE_MODES.contains(&m)
        } else {
            self.mode == m
        }
    }
}

impl Tap for MonitorTap {
    fn name(&self) -> &str {
        "voice monitor"
    }
    fn wants(&self) -> TapMask {
        TapMask::DECODES | TapMask::AUDIO | TapMask::STATE
    }
    fn event(&mut self, ev: &TapEvent<'_>, _ctx: &mut TapCtx) {
        match ev {
            TapEvent::Tuned(t) => self.active = self.for_mode(t.mode.0),
            TapEvent::Decode(d) if self.for_mode(d.mode.0) => {
                if let Some((c, end)) = call_from_decode(d) {
                    send(&self.tx, &self.stats, Msg::Call(c, end));
                }
            }
            TapEvent::Audio(a) if self.active => {
                // audio is lost quietly when the worker is behind; it is counted
                let m = Msg::Audio(a.samples.clone(), a.channels.max(1) as usize, a.rate);
                if self.tx.try_send(m).is_err() {
                    self.stats.dropped.fetch_add(1, Ordering::Relaxed);
                }
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rusty_air_sdr_core::ModeId;
    use std::time::SystemTime;

    fn dec(f: &[(&str, &str)]) -> Decode {
        Decode {
            mode: ModeId("dmr"),
            time: SystemTime::now(),
            summary: String::new(),
            fields: f
                .iter()
                .map(|(k, v)| (k.to_string(), v.to_string()))
                .collect(),
            position: None,
        }
    }

    #[test]
    fn fields_to_call() {
        let (c, end) = call_from_decode(&dec(&[
            ("source", "2620001"),
            ("talkgroup", "262"),
            ("slot", "2"),
            ("encrypted", "yes"),
            ("cc", "1"),
            ("alias", "DL1ABC"),
        ]))
        .unwrap();
        assert!(!end);
        assert_eq!(
            (c.src, c.dst, c.group, c.slot, c.encrypted),
            (2620001, 262, true, 2, true)
        );
        assert_eq!(c.access, "CC 1");
        assert_eq!(c.alias, "DL1ABC");
        let (c, _) =
            call_from_decode(&dec(&[("source", "N0CALL"), ("destination", "ALL")])).unwrap();
        assert_eq!(
            (c.src_text.as_str(), c.dst_text.as_str()),
            ("N0CALL", "ALL")
        );
        assert!(call_from_decode(&dec(&[("cc", "1")])).is_none());
    }

    #[test]
    fn link_drives_the_monitor() {
        let dir = std::env::temp_dir().join(format!("rusty-air-sdr-voicetap-{}", std::process::id()));
        let m = Arc::new(Monitor::new("dmr", &dir));
        let link = MonitorLink::new(m.clone());
        link.push_decode(&dec(&[("source", "100"), ("talkgroup", "9")]));
        assert!(link.wait_idle(Duration::from_secs(5)));
        assert!(m.now_talking().is_some());
        link.push_decode(&dec(&[("source", "100"), ("talkgroup", "9"), ("end", "1")]));
        assert!(link.wait_idle(Duration::from_secs(5)));
        assert!(m.now_talking().is_none());
        assert_eq!(link.stats(), (2, 0));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
