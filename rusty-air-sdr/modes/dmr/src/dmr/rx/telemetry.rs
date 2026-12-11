// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The live status of the receiver (after `DmrTelemetry` in core/include/dect2/dmr/dmr_tel.h): sync state, link, colour
//! code, time slots, carrier offset, deviation, SNR, BER, burst counts, the short LC of the CACH and the voice codec,
//! each time slot, and the talkgroup activity. They go out as three tables, every 0.5 s when they change:
//!
//! * `dmr_status` "DMR status": one row per item (Item, Value);
//! * `dmr_slots` "DMR time slots": one row per time slot;
//! * `dmr_groups` "DMR talkgroup activity": one row per talkgroup, the last heard first.
//!
//! The call log is the `dmr_calls` table (msg.rs).

use super::*;

/// What a time slot carries (`DmrSlot::state` in the C++ app).
pub(crate) const STATE_NONE: u8 = 0;
pub(crate) const STATE_VOICE: u8 = 1;
pub(crate) const STATE_DATA: u8 = 2;
pub(crate) const STATE_IDLE: u8 = 3;
pub(crate) const STATE_CONTROL: u8 = 4;

/// Most talkgroups in the table (the oldest goes).
const MAX_GROUPS: usize = 64;
/// A slot with a burst in this many samples (0.5 s) is active.
const ACTIVE: u64 = 24_000;

/// One talkgroup of the activity table.
#[derive(Clone, Debug, Default)]
pub(crate) struct GroupRow {
    dst: u32,
    calls: u64,
    seconds: f64,
    last_src: u32,
    /// Seconds of signal at the last call.
    last: f64,
}

fn state_name(s: u8) -> &'static str {
    match s {
        STATE_VOICE => "voice",
        STATE_DATA => "data",
        STATE_IDLE => "idle",
        STATE_CONTROL => "control",
        _ => "none",
    }
}

fn rows(items: &[(&str, String)]) -> Vec<Vec<String>> {
    items
        .iter()
        .map(|(k, v)| vec![(*k).to_string(), v.clone()])
        .collect()
}

impl DmrReceiver {
    /// The carrier offset and the outer deviation from the level fit of a sync (`y = a * level + b`, the symbol filter
    /// output in Hz times its DC gain).
    pub(super) fn note_fit(&mut self, cal: Cal) {
        let g = self.sym_gain.max(1e-3);
        let cfo = (f64::from(cal.b / g) + self.front.offset()) as f32;
        let dev = 3.0 * cal.a.abs() / g;
        let ema = |old: Option<f32>, v: f32| Some(old.map_or(v, |o| o + 0.1 * (v - o)));
        self.cfo_hz = ema(self.cfo_hz, cfo);
        self.dev_hz = ema(self.dev_hz, dev);
    }

    /// A data burst whose slot type decoded.
    pub(super) fn note_data_burst(&mut self, slot: usize, dt: i32) {
        let now = self.ring.n;
        let st = &mut self.slots[slot];
        st.bursts += 1;
        st.seen = now;
        st.state = match dt {
            DT_CSBK => STATE_CONTROL,
            DT_IDLE => STATE_IDLE,
            _ => STATE_DATA,
        };
    }

    /// A call with its IDs starts (or its IDs come late).
    pub(super) fn note_group(&mut self, c: &Call) {
        self.calls_seen += 1;
        if c.kind == 1 {
            return; // unit to unit: no talkgroup
        }
        let now = self.now();
        let i = match self.groups.iter().position(|g| g.dst == c.dst) {
            Some(i) => i,
            None => {
                if self.groups.len() >= MAX_GROUPS
                    && let Some(old) = (0..self.groups.len())
                        .min_by(|&a, &b| self.groups[a].last.total_cmp(&self.groups[b].last))
                {
                    self.groups.remove(old);
                }
                self.groups.push(GroupRow {
                    dst: c.dst,
                    ..GroupRow::default()
                });
                self.groups.len() - 1
            }
        };
        let g = &mut self.groups[i];
        g.calls += 1;
        g.last_src = c.src;
        g.last = now;
        self.groups_dirty = true;
    }

    /// A call with its IDs ends after `dur` seconds.
    pub(super) fn end_group(&mut self, c: &Call, dur: f64) {
        let now = self.now();
        if let Some(g) = self.groups.iter_mut().find(|g| g.dst == c.dst) {
            g.seconds += dur;
            g.last = now;
            self.groups_dirty = true;
        }
    }

    /// 0 searching, 1 partly locked (frames lately, none in the last 0.5 s), 2 locked and decoding.
    fn sync_state(&self) -> u8 {
        let age = self.ring.n.saturating_sub(self.last_good);
        match (self.last_good > 0, age) {
            (true, a) if a < 24_000 => 2,
            (true, a) if a < 96_000 => 1,
            _ => 0,
        }
    }

    fn voice_line(&self) -> String {
        let id = self.voice[0].id();
        if self.voice.iter().any(CallVoice::missing) || !rusty_air_sdr_core::codec::available(id) {
            return format!("AMBE+2 codec ({id}) missing: no sound (Help > Voice codecs)");
        }
        let frames = self.voice_frames_decoded();
        match self.audio_slot {
            Some(s) => format!("AMBE+2: {frames} frames decoded, slot {} plays", s + 1),
            None => format!("AMBE+2: {frames} frames decoded"),
        }
    }

    /// The rows of the "DMR status" table.
    pub(crate) fn status_rows(&self) -> Vec<Vec<String>> {
        let state = self.sync_state();
        let on = state > 0;
        let link = match (on, self.family) {
            (true, Some(0)) => "base station",
            (true, Some(1)) => "mobile",
            (true, Some(_)) => "direct mode",
            _ => "-",
        };
        let hz = |v: Option<f32>| {
            v.filter(|_| on)
                .map_or("-".into(), |v| format!("{v:+.0} Hz"))
        };
        let followed = self
            .slots
            .iter()
            .filter(|s| s.bursts > 0 && self.ring.n.saturating_sub(s.seen) < 2 * ACTIVE)
            .count();
        let ber = if self.bits_checked > 0 {
            format!(
                "{:.2} %",
                100.0 * self.bits_fixed as f64 / self.bits_checked as f64
            )
        } else {
            "-".into()
        };
        rows(&[
            (
                "Sync",
                ["searching", "partly locked", "locked and decoding"][state as usize].into(),
            ),
            ("Link", link.into()),
            (
                "Colour code",
                self.cc.filter(|_| on).map_or("-".into(), |c| c.to_string()),
            ),
            ("Time slots followed", followed.to_string()),
            ("Carrier offset", hz(self.cfo_hz)),
            (
                "Spectrum",
                if self.inverted {
                    "mirrored (I/Q swapped): read turned over"
                } else {
                    "normal"
                }
                .into(),
            ),
            (
                "Deviation (outer)",
                self.dev_hz
                    .filter(|_| on)
                    .map_or("-".into(), |d| format!("{d:.0} Hz (nominal 1944 Hz)")),
            ),
            (
                "SNR",
                self.snr_db
                    .filter(|_| on)
                    .map_or("-".into(), |s| format!("{s:.1} dB")),
            ),
            ("BER (repaired bits)", ber),
            ("Level", format!("{:.0} dBFS", self.level_db)),
            (
                "Bursts",
                format!(
                    "{} decoded, {} failed, {} repaired{}",
                    self.bursts_ok,
                    self.bursts_bad,
                    self.fec_fixed,
                    if self.bursts_marked > 0 {
                        format!(", {} with another checksum", self.bursts_marked)
                    } else {
                        String::new()
                    }
                ),
            ),
            ("Calls", self.calls_seen.to_string()),
            (
                "Short LC (CACH)",
                if self.slc_text.is_empty() {
                    "-".into()
                } else {
                    self.slc_text.clone()
                },
            ),
            ("Voice codec", self.voice_line()),
        ])
    }

    /// The rows of the "DMR time slots" table.
    pub(crate) fn slot_rows(&self) -> Vec<Vec<String>> {
        (0..2)
            .map(|s| {
                let st = &self.slots[s];
                let active = st.bursts > 0 && self.ring.n.saturating_sub(st.seen) < ACTIVE;
                let (call, src, dst, frames) = match &st.call {
                    Some(c) if c.ids => (
                        Self::call_text(c),
                        c.src.to_string(),
                        if c.kind == 1 {
                            id_text(c.dst)
                        } else {
                            format!("TG {}", id_text(c.dst))
                        },
                        c.voice_bursts * 3,
                    ),
                    Some(c) => ("voice".into(), "?".into(), "?".into(), c.voice_bursts * 3),
                    None => ("-".into(), "-".into(), "-".into(), 0),
                };
                vec![
                    (s + 1).to_string(),
                    if active { "yes" } else { "no" }.into(),
                    state_name(if active { st.state } else { STATE_NONE }).into(),
                    if st.last_burst.is_empty() {
                        "-".into()
                    } else {
                        st.last_burst.clone()
                    },
                    call,
                    src,
                    dst,
                    frames.to_string(),
                    st.bursts.to_string(),
                ]
            })
            .collect()
    }

    /// The rows of the "DMR talkgroup activity" table, the last heard first.
    pub(crate) fn group_rows(&self) -> Vec<Vec<String>> {
        let mut g: Vec<&GroupRow> = self.groups.iter().collect();
        g.sort_by(|a, b| b.last.total_cmp(&a.last));
        g.iter()
            .map(|g| {
                vec![
                    format!("TG {}", id_text(g.dst)),
                    g.calls.to_string(),
                    format!("{:.1}", g.seconds),
                    g.last_src.to_string(),
                    format!("{:.1}", g.last),
                ]
            })
            .collect()
    }

    /// The status and time slot tables when they changed, the talkgroup table when it changed.
    pub(super) fn telemetry_tables(&mut self, out: &mut Vec<TableOut>) {
        let cols = |c: &[&str]| c.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        let st = self.status_rows();
        if st != self.sent[0] {
            out.push(TableOut {
                key: "dmr_status".into(),
                title: "DMR status".into(),
                columns: cols(&["Item", "Value"]),
                rows: st.clone(),
            });
            self.sent[0] = st;
        }
        let sl = self.slot_rows();
        if sl != self.sent[1] {
            out.push(TableOut {
                key: "dmr_slots".into(),
                title: "DMR time slots".into(),
                columns: cols(&[
                    "Slot",
                    "Active",
                    "State",
                    "Last burst",
                    "Call",
                    "From",
                    "To",
                    "Voice frames",
                    "Bursts",
                ]),
                rows: sl.clone(),
            });
            self.sent[1] = sl;
        }
        if self.groups_dirty {
            self.groups_dirty = false;
            out.push(TableOut {
                key: "dmr_groups".into(),
                title: "DMR talkgroup activity".into(),
                columns: cols(&[
                    "Talkgroup",
                    "Calls",
                    "Seconds",
                    "Last source",
                    "Last heard (s)",
                ]),
                rows: self.group_rows(),
            });
        }
    }
}
