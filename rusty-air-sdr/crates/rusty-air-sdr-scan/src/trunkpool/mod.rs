// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The trunk pool: one radio stays on the control channel, the other radios
//! go to the voice channels when grants come in. Receive only.
//!
//! Ported from the C++ `core/src/trunkpool` (`chanplan.cpp`, `adapters.cpp`,
//! `pool.cpp`). This is plain logic: no DSP and no threads. The host calls
//! [`TrunkPool::on_grant`] and [`TrunkPool::tick`] with its own clock and
//! gives the radios through the [`VoiceReceiver`] trait.
//!
//! - [`GrantEvent`]: a voice grant from a control channel.
//! - [`ChannelPlan`]: the system identity, the P25 identifier table and
//!   the logical channel table, with CSV import and export.
//! - [`AccessList`]: talkgroup and unit rules (allow, deny, priority).
//! - [`TrunkPool`]: device roles, allocation, the call state machine,
//!   preemption, device loss and the call log.
//!
//! Encrypted calls go into the log. The pool never follows them.

use std::collections::BTreeMap;

mod grant;
mod plan;
mod pool;
mod pool_end;
mod pool_grant;
mod pool_tick;

use grant::{col, freq_hz, integer, offset_hz, split_csv, step_hz};
pub use grant::{grant_from_lcn, grant_mpt1327, grant_p25, grant_tetra};
use pool::{mhz, rank};

/// A trunking protocol.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Proto {
    P25p1,
    P25p2,
    DmrTier3,
    DmrCapPlus,
    DmrConnectPlus,
    Tetra,
    Mpt1327,
    Edacs,
    Ltr,
    #[default]
    Other,
    MotorolaTypeII,
    Nxdn,
}

/// A voice grant from a control channel.
#[derive(Clone, Debug, PartialEq)]
pub struct GrantEvent {
    pub proto: Proto,
    /// The talkgroup (or the called unit).
    pub tg: i64,
    /// The calling unit, -1 when not known.
    pub src: i64,
    /// The voice channel. 0 when the channel plan gave none.
    pub freq_hz: f64,
    /// The channel number on the control channel.
    pub channel: i64,
    /// The TDMA slot, -1 when not TDMA.
    pub slot: i32,
    pub group: bool,
    pub emergency: bool,
    pub encrypted: bool,
    /// The service options priority, 1 (high) to 7 (low).
    pub priority: i32,
    /// The site that sent the grant, -1 when not known.
    pub site: i32,
    /// How well the host hears that site (higher is better). -999 when not known.
    pub quality_db: f64,
    /// Settings (key, value) of the voice receiver for this call, for example
    /// the phase 2 descrambler keys of a P25 site.
    pub keys: Vec<(String, String)>,
}

/// The result of a CSV import.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Import {
    pub taken: usize,
    pub skipped: usize,
    /// The first problems, one per line.
    pub errors: Vec<String>,
}

// ------------------------------------------------------------------------------------------------ channel plan

/// A P25 identifier table row.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct IdenRow {
    pub id: i32,
    pub base_hz: f64,
    pub spacing_hz: f64,
    pub tx_offset_hz: f64,
    pub bw_hz: f64,
    pub slots: i32,
}

/// The channel plan of one trunked system.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ChannelPlan {
    pub name: String,
    pub wacn: i64,
    pub sys_id: i64,
    pub nac: i64,
    iden: BTreeMap<i32, IdenRow>,
    chan: BTreeMap<i64, f64>,
}

// ------------------------------------------------------------------------------------------------ access rules

/// What an access rule is about.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum RuleKind {
    #[default]
    Talkgroup,
    Unit,
}

/// One access rule.
#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct AccessRule {
    pub kind: RuleKind,
    /// An id or a range (both ends included).
    pub lo: i64,
    pub hi: i64,
    pub allow: bool,
    /// 0 none; 1 (highest) to 10. A talkgroup with a higher priority can
    /// take a radio from a lower one.
    pub priority: i32,
    pub record: bool,
    pub label: String,
}

/// The result of [`AccessList::decide`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AccessDecision {
    pub allow: bool,
    pub priority: i32,
    pub record: bool,
    pub reason: String,
}

/// The talkgroup and unit rules.
#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct AccessList {
    /// False: only talkgroups with an Allow rule are followed.
    pub allow_by_default: bool,
    pub rules: Vec<AccessRule>,
}

// ------------------------------------------------------------------------------------------------ receivers

/// What the pool asks a radio to tune to.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TuneRequest {
    pub freq_hz: f64,
    pub proto: Proto,
    pub slot: i32,
    pub tg: i64,
    pub src: i64,
    /// The control channel (a radio that takes over from a lost control radio).
    pub control: bool,
    /// Settings of the voice receiver ([`GrantEvent::keys`]).
    pub keys: Vec<(String, String)>,
}

/// The receive state of a radio.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RxState {
    #[default]
    Idle,
    Tuning,
    Locked,
    Failed,
}

/// What the pool needs from a radio. The host gives the real radios; the
/// tests give fakes. Nothing may block: [`TrunkPool::tick`] polls it all.
pub trait VoiceReceiver: Send {
    fn name(&self) -> String;
    /// False: unplugged, stopped or closed.
    fn present(&self) -> bool;
    /// True when it can decode a control channel.
    fn can_control(&self) -> bool {
        true
    }
    fn capture_centre_hz(&self) -> f64;
    /// 0: only the tuned channel.
    fn capture_span_hz(&self) -> f64;
    /// The channels it can decode at the same time in its capture, without a retune.
    fn max_slices(&self) -> usize {
        0
    }
    /// False: refused. The retune continues; [`VoiceReceiver::state`] tells the result.
    fn tune(&mut self, r: &TuneRequest) -> bool;
    fn state(&self) -> RxState;
    /// Voice (or a carrier for analog) on the channel now.
    fn hearing_voice(&self) -> bool;
    /// The end of the call was heard. True once per call.
    fn terminated(&mut self) -> bool {
        false
    }
    /// The voice channel tells that the call is encrypted.
    fn encrypted_heard(&self) -> bool {
        false
    }
    /// Stop and park.
    fn release(&mut self);
    /// Opens a slice of the capture. Returns its number.
    fn open_slice(&mut self, _r: &TuneRequest) -> Option<usize> {
        None
    }
    fn close_slice(&mut self, _slice: usize) {}
    fn slice_hearing(&self, _slice: usize) -> bool {
        false
    }
}

// ------------------------------------------------------------------------------------------------ pool

/// The role of a radio in the pool.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Role {
    Control,
    Voice,
    #[default]
    Idle,
    Lost,
    Off,
}

/// The state of a call.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CallState {
    #[default]
    Tuning,
    Active,
    Hold,
    Ended,
}

/// The pool settings.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct PoolConfig {
    /// No voice and no grant repeat for this long: the call ended.
    pub hang_s: f64,
    /// The radio must hear the channel in this time after the retune.
    pub max_setup_s: f64,
    /// After a call that no radio heard, the talkgroup waits this long.
    pub setup_backoff_s: f64,
    /// A late grant for a call that just ended does not open it again.
    pub ended_cooldown_s: f64,
    /// A call longer than this is closed (a stuck carrier).
    pub max_call_s: f64,
    /// A channel this near the edge of a capture is not in it.
    pub edge_guard_hz: f64,
    /// No grant and no control message for this long: the control channel is lost.
    pub cc_loss_s: f64,
    /// A call that cannot be followed goes into the messages at most this often per channel.
    pub not_followed_log_s: f64,
    pub max_calls: usize,
    /// The same group call from two sites is one call.
    pub dedup_sites: bool,
    pub dedup_swap_s: f64,
    pub dedup_swap_db: f64,
    pub system_name: String,
    pub preempt: bool,
    /// Calls in a capture are decoded as slices of it (no retune).
    pub allow_slices: bool,
    /// When the control radio goes, the first idle radio that can takes over.
    pub promote_control: bool,
    /// One radio alone: for a call outside its capture the control radio
    /// retunes to the voice channel and comes back to the control channel
    /// when the call ends. No grant is heard while it is away. Off by default.
    pub leave_control: bool,
}

/// One row of the call log.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CallRecord {
    pub id: u64,
    pub wall_start: i64,
    pub start_s: f64,
    pub last_voice_s: f64,
    pub last_grant_s: f64,
    pub end_s: f64,
    pub setup_s: f64,
    pub state: CallState,
    pub proto: Proto,
    pub tg: i64,
    pub src: i64,
    pub slot: i32,
    pub channel: i64,
    /// The access rule's priority, 0 none.
    pub priority: i32,
    pub freq_hz: f64,
    pub emergency: bool,
    pub group: bool,
    pub encrypted: bool,
    pub followed: bool,
    pub missed: bool,
    /// The record flag of the access rule (the host records the call).
    pub record: bool,
    pub site: i32,
    pub quality_db: f64,
    pub duplicates: u32,
    pub alt_sites: Vec<i32>,
    pub device: Option<usize>,
    pub slice: Option<usize>,
    pub device_name: String,
    pub note: String,
    pub end_reason: String,
}

/// A radio, for the UI.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DeviceInfo {
    pub index: usize,
    pub name: String,
    pub role: Role,
    pub present: bool,
    pub enabled: bool,
    pub rx: RxState,
    /// The talkgroup of the call it is on, -1 none.
    pub tg: i64,
    pub call: u64,
    pub freq_hz: f64,
    pub slices: usize,
    pub calls: u64,
}

/// The pool counters.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PoolStats {
    pub grants: u64,
    pub calls: u64,
    pub followed: u64,
    pub missed_busy: u64,
    pub missed_outside: u64,
    pub missed_no_signal: u64,
    pub missed_denied: u64,
    pub duplicates: u64,
    pub encrypted: u64,
    pub preempted: u64,
    pub device_lost: u64,
    pub retune_avg_s: f64,
    pub retune_max_s: f64,
    pub retunes: u64,
}

/// What the pool tells the host.
#[derive(Clone, Debug, PartialEq)]
pub enum PoolEvent {
    CallStart(CallRecord),
    CallEnd(CallRecord),
}

struct Dev {
    rx: Option<Box<dyn VoiceReceiver>>,
    enabled: bool,
    was_present: bool,
    role: Role,
    call: u64,
    slice_calls: Vec<u64>,
    calls: u64,
}

struct Live {
    id: u64,
    dev: Option<usize>,
    slice: Option<usize>,
    tune_at: f64,
}

const MAX_LOG: usize = 2000;
const MAX_MESSAGES: usize = 200;
const MAX_EVENTS: usize = 1000;

/// The trunk pool controller. Time is what the host gives, so all paths
/// can be tested with a simulated clock.
pub struct TrunkPool {
    cfg: PoolConfig,
    pub plan: ChannelPlan,
    pub access: AccessList,
    dev: Vec<Dev>,
    log: Vec<CallRecord>,
    live: Vec<Live>,
    ctl: Option<usize>,
    cc_hz: f64,
    last_cc: f64,
    cc_seen: bool,
    next: u64,
    st: PoolStats,
    retune_sum: f64,
    ended: Vec<(i64, f64, f64)>,
    block: Vec<(i64, f64)>,
    noted: Vec<(f64, f64)>,
    why: String,
    last_now: f64,
    /// Newest last, at most 200.
    pub messages: Vec<String>,
    events: Vec<PoolEvent>,
    /// The events that were dropped because the host did not take them.
    pub events_dropped: u64,
    /// Unix time at now = 0 (the host sets it).
    pub wall_base: i64,
}

#[cfg(test)]
mod tests;
