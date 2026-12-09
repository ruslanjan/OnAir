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

impl Proto {
    pub fn name(self) -> &'static str {
        match self {
            Proto::P25p1 => "P25 Phase 1",
            Proto::P25p2 => "P25 Phase 2",
            Proto::DmrTier3 => "DMR Tier III",
            Proto::DmrCapPlus => "DMR Capacity Plus",
            Proto::DmrConnectPlus => "DMR Connect Plus",
            Proto::Tetra => "TETRA",
            Proto::Mpt1327 => "MPT 1327",
            Proto::Edacs => "EDACS",
            Proto::Ltr => "LTR",
            Proto::MotorolaTypeII => "Motorola Type II",
            Proto::Nxdn => "NXDN",
            Proto::Other => "other",
        }
    }
    /// True when the voice is digital.
    pub fn digital_voice(self) -> bool {
        !matches!(
            self,
            Proto::Mpt1327 | Proto::Ltr | Proto::Other | Proto::MotorolaTypeII
        )
    }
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
}

impl Default for GrantEvent {
    fn default() -> Self {
        GrantEvent {
            proto: Proto::Other,
            tg: -1,
            src: -1,
            freq_hz: 0.0,
            channel: -1,
            slot: -1,
            group: true,
            emergency: false,
            encrypted: false,
            priority: 4,
            site: -1,
            quality_db: -999.0,
        }
    }
}

/// An MPT 1327 grant: the channel is a step from the control channel.
pub fn grant_mpt1327(
    channel: i64,
    control_channel: i64,
    control_hz: f64,
    spacing_hz: f64,
    called: i64,
    caller: i64,
    group: bool,
) -> GrantEvent {
    let mut g = GrantEvent {
        proto: Proto::Mpt1327,
        tg: called,
        src: caller,
        channel,
        group,
        ..Default::default()
    };
    if channel >= 0 && control_channel >= 0 && spacing_hz > 0.0 && control_hz > 0.0 {
        let f = control_hz + (channel - control_channel) as f64 * spacing_hz;
        g.freq_hz = f.max(0.0);
    }
    g
}

/// A grant that names a logical channel number (DMR, EDACS, LTR, NXDN).
#[allow(clippy::too_many_arguments)]
pub fn grant_from_lcn(
    proto: Proto,
    plan: &ChannelPlan,
    lcn: i64,
    tg: i64,
    src: i64,
    group: bool,
    emergency: bool,
    encrypted: bool,
    slot: i32,
) -> GrantEvent {
    GrantEvent {
        proto,
        tg,
        src,
        channel: lcn,
        group,
        emergency,
        encrypted,
        slot,
        freq_hz: plan.channel_hz(lcn),
        ..Default::default()
    }
}

/// A P25 grant: the channel is (identifier << 12) | number.
pub fn grant_p25(
    plan: &ChannelPlan,
    channel: i64,
    tg: i64,
    src: i64,
    encrypted: bool,
    emergency: bool,
) -> GrantEvent {
    let (freq_hz, slot, tdma) = match plan.p25_freq(channel) {
        Some((f, s)) => (f, s, s >= 0),
        None => (0.0, -1, false),
    };
    GrantEvent {
        proto: if tdma { Proto::P25p2 } else { Proto::P25p1 },
        tg,
        src,
        channel,
        slot,
        encrypted,
        emergency,
        freq_hz,
        ..Default::default()
    }
}

/// A TETRA grant: the carrier is a 25 kHz step from the base frequency.
pub fn grant_tetra(
    base_hz: f64,
    carrier: i64,
    offset_code: i32,
    slot: i32,
    ssi: i64,
    gssi: i64,
    encrypted: bool,
) -> GrantEvent {
    const OFF: [f64; 4] = [0.0, 6250.0, -6250.0, 12500.0];
    let mut g = GrantEvent {
        proto: Proto::Tetra,
        tg: gssi,
        src: ssi,
        channel: carrier,
        slot,
        encrypted,
        ..Default::default()
    };
    if base_hz > 0.0 && carrier >= 0 && (0..4).contains(&offset_code) {
        g.freq_hz = base_hz + carrier as f64 * 25000.0 + OFF[offset_code as usize];
    }
    g
}

// ------------------------------------------------------------------------------------------------ CSV helpers

fn split_csv(line: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let mut q = false;
    let mut it = line.chars().peekable();
    while let Some(c) = it.next() {
        if q {
            if c == '"' {
                if it.peek() == Some(&'"') {
                    cur.push('"');
                    it.next();
                } else {
                    q = false;
                }
            } else {
                cur.push(c);
            }
        } else if c == '"' {
            q = true;
        } else if c == ',' || c == '\t' || c == ';' {
            out.push(cur.trim().to_string());
            cur.clear();
        } else {
            cur.push(c);
        }
    }
    out.push(cur.trim().to_string());
    out
}

fn num(s: &str) -> Option<f64> {
    if s.is_empty() || s.len() > 24 {
        return None;
    }
    s.parse::<f64>().ok().filter(|v| v.is_finite())
}

/// Decimal, or hex with "0x".
fn integer(s: &str) -> Option<i64> {
    if s.is_empty() || s.len() > 20 {
        return None;
    }
    if let Some(h) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        i64::from_str_radix(h, 16).ok()
    } else {
        s.parse().ok()
    }
}

/// Hz (100000 or more) or MHz.
fn freq_hz(s: &str) -> Option<f64> {
    let v = num(s).filter(|v| *v > 0.0)?;
    let hz = if v >= 1e5 { v } else { v * 1e6 };
    (1e5..=1e11).contains(&hz).then_some(hz)
}

/// Hz (1000 or more) or kHz.
fn step_hz(s: &str) -> Option<f64> {
    let v = num(s).filter(|v| *v > 0.0)?;
    let hz = if v >= 1000.0 { v } else { v * 1e3 };
    (100.0..=1e7).contains(&hz).then_some(hz)
}

/// A signed offset: Hz (|v| 1000 or more) or MHz.
fn offset_hz(s: &str) -> Option<f64> {
    let v = num(s)?;
    let hz = if v.abs() >= 1000.0 { v } else { v * 1e6 };
    (hz.abs() <= 1e10).then_some(hz)
}

fn col(h: &[String], names: &[&str]) -> Option<usize> {
    h.iter()
        .position(|c| names.iter().any(|n| c.to_lowercase() == *n))
}

/// The result of a CSV import.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Import {
    pub taken: usize,
    pub skipped: usize,
    /// The first problems, one per line.
    pub errors: Vec<String>,
}

impl Import {
    fn bad(&mut self, line: usize, why: &str) {
        self.skipped += 1;
        if self.errors.len() < 10 {
            self.errors.push(format!("line {line}: {why}"));
        }
    }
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

impl Default for IdenRow {
    fn default() -> Self {
        IdenRow {
            id: 0,
            base_hz: 0.0,
            spacing_hz: 0.0,
            tx_offset_hz: 0.0,
            bw_hz: 12500.0,
            slots: 1,
        }
    }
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

impl Default for ChannelPlan {
    fn default() -> Self {
        ChannelPlan {
            name: String::new(),
            wacn: -1,
            sys_id: -1,
            nac: -1,
            iden: BTreeMap::new(),
            chan: BTreeMap::new(),
        }
    }
}

impl ChannelPlan {
    pub fn set_iden(&mut self, r: IdenRow) {
        let id = r.id & 15;
        self.iden.insert(id, IdenRow { id, ..r });
    }
    pub fn iden(&self, id: i32) -> Option<&IdenRow> {
        self.iden.get(&(id & 15))
    }
    /// The frequency and the slot (-1 for FDMA) of a P25 channel, or
    /// nothing when the identifier is not known.
    pub fn p25_freq(&self, channel: i64) -> Option<(f64, i32)> {
        if channel < 0 {
            return None;
        }
        let r = self.iden(((channel >> 12) & 15) as i32)?;
        if r.spacing_hz <= 0.0 || r.base_hz <= 0.0 {
            return None;
        }
        let n = channel & 0xFFF;
        let slots = i64::from(r.slots.max(1));
        let (carrier, slot) = if slots > 1 {
            (n / slots, (n % slots) as i32)
        } else {
            (n, -1)
        };
        let f = r.base_hz + carrier as f64 * r.spacing_hz;
        (f > 0.0).then_some((f, slot))
    }
    /// Sets a logical channel. A frequency of 0 removes it.
    pub fn set_channel(&mut self, number: i64, hz: f64) {
        if hz > 0.0 {
            self.chan.insert(number, hz);
        } else {
            self.chan.remove(&number);
        }
    }
    /// 0 when not known.
    pub fn channel_hz(&self, number: i64) -> f64 {
        self.chan.get(&number).copied().unwrap_or(0.0)
    }
    pub fn iden_count(&self) -> usize {
        self.iden.len()
    }
    pub fn channel_count(&self) -> usize {
        self.chan.len()
    }
    pub fn clear(&mut self) {
        *self = ChannelPlan::default();
    }

    /// Reads CSV rows (the first column is not case sensitive, `#` starts
    /// a comment):
    ///
    /// - `system,<name>,<wacn>,<system id>,<nac>`
    /// - `iden,<id>,<base>,<spacing>,<tx offset>[,<bandwidth>[,<slots>]]`
    ///   (`iden_up` is also accepted)
    /// - `chan,<number>,<frequency>`
    ///
    /// Or a table with a header row that has a channel column and a
    /// frequency column.
    pub fn import_csv(&mut self, text: &str) -> Import {
        let mut out = Import::default();
        let mut table: Option<(usize, usize)> = None;
        for (i, raw) in text.lines().enumerate() {
            let line_no = i + 1;
            let ln = raw.trim();
            if ln.is_empty() || ln.starts_with('#') {
                continue;
            }
            let f = split_csv(ln);
            let k = f[0].to_lowercase();
            let cell = |n: usize| f.get(n).map(String::as_str).unwrap_or("");
            const CHAN: &[&str] = &["channel", "lcn", "number", "chan"];
            const FREQ: &[&str] = &["frequency", "freq", "mhz", "hz"];
            if k == "system" {
                if f.len() < 2 {
                    out.bad(line_no, "system row needs a name");
                    continue;
                }
                let opt = |n: usize| {
                    if cell(n).is_empty() {
                        Some(-1)
                    } else {
                        integer(cell(n))
                    }
                };
                let (Some(w), Some(s), Some(n)) = (opt(2), opt(3), opt(4)) else {
                    out.bad(line_no, "bad system numbers");
                    continue;
                };
                self.name = f[1].clone();
                self.wacn = w;
                self.sys_id = s;
                self.nac = n;
                out.taken += 1;
            } else if table.is_none() && col(&f, CHAN).is_some() && col(&f, FREQ).is_some() {
                table = col(&f, CHAN).zip(col(&f, FREQ));
            } else if k == "iden" || k == "iden_up" {
                let row = (|| {
                    let id = integer(cell(1)).filter(|v| (0..=15).contains(v))?;
                    let mut r = IdenRow {
                        id: id as i32,
                        base_hz: freq_hz(cell(2))?,
                        spacing_hz: step_hz(cell(3))?,
                        tx_offset_hz: offset_hz(cell(4))?,
                        ..Default::default()
                    };
                    if !cell(5).is_empty() {
                        r.bw_hz = step_hz(cell(5))?;
                    }
                    if !cell(6).is_empty() {
                        r.slots = integer(cell(6)).filter(|v| (1..=8).contains(v))? as i32;
                    }
                    Some(r)
                })();
                match row {
                    Some(r) => {
                        self.set_iden(r);
                        out.taken += 1;
                    }
                    None => out.bad(line_no, "bad iden row"),
                }
            } else if k == "chan" || k == "channel" || k == "lcn" {
                match (
                    integer(cell(1)).filter(|n| (0..=0xFFFFF).contains(n)),
                    freq_hz(cell(2)),
                ) {
                    (Some(n), Some(hz)) => {
                        self.set_channel(n, hz);
                        out.taken += 1;
                    }
                    _ => out.bad(line_no, "bad channel row"),
                }
            } else if let Some((c, q)) = table.filter(|(c, q)| (*c).max(*q) < f.len()) {
                match (
                    integer(&f[c]).filter(|n| (0..=0xFFFFF).contains(n)),
                    freq_hz(&f[q]),
                ) {
                    (Some(n), Some(hz)) => {
                        self.set_channel(n, hz);
                        out.taken += 1;
                    }
                    _ => out.bad(line_no, "bad table row"),
                }
            } else {
                out.bad(line_no, "unknown row");
            }
        }
        out
    }

    pub fn export_csv(&self) -> String {
        let mut o = String::from("# OnAir trunk channel plan\n");
        if !self.name.is_empty() || self.wacn >= 0 || self.sys_id >= 0 {
            o += &format!(
                "system,{},0x{:X},{},{}\n",
                self.name.replace(',', " "),
                self.wacn.max(0),
                self.sys_id,
                self.nac
            );
        }
        for r in self.iden.values() {
            o += &format!(
                "iden,{},{:.0},{:.0},{:.0},{:.0},{}\n",
                r.id, r.base_hz, r.spacing_hz, r.tx_offset_hz, r.bw_hz, r.slots
            );
        }
        for (n, hz) in &self.chan {
            o += &format!("chan,{n},{hz:.0}\n");
        }
        o
    }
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

impl Default for AccessRule {
    fn default() -> Self {
        AccessRule {
            kind: RuleKind::Talkgroup,
            lo: 0,
            hi: 0,
            allow: true,
            priority: 0,
            record: true,
            label: String::new(),
        }
    }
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

impl Default for AccessList {
    fn default() -> Self {
        AccessList {
            allow_by_default: true,
            rules: Vec::new(),
        }
    }
}

impl AccessList {
    /// A unit Deny wins over all. Then the talkgroup rules (a later rule
    /// wins over an earlier one). Then the default.
    pub fn decide(&self, tg: i64, src: i64) -> AccessDecision {
        let mut d = AccessDecision {
            allow: self.allow_by_default,
            priority: 0,
            record: true,
            reason: if self.allow_by_default {
                String::new()
            } else {
                "not on the allow list".into()
            },
        };
        for r in &self.rules {
            if r.kind == RuleKind::Unit && src >= r.lo && src <= r.hi && !r.allow {
                d.allow = false;
                d.priority = 0;
                d.reason = if r.label.is_empty() {
                    "unit denied".into()
                } else {
                    format!("unit denied: {}", r.label)
                };
                return d;
            }
        }
        for r in &self.rules {
            if r.kind != RuleKind::Talkgroup || tg < r.lo || tg > r.hi {
                continue;
            }
            d.allow = r.allow;
            d.priority = if r.allow { r.priority } else { 0 };
            d.record = r.record;
            d.reason = if r.allow {
                String::new()
            } else if r.label.is_empty() {
                "talkgroup denied".into()
            } else {
                format!("talkgroup denied: {}", r.label)
            };
        }
        d
    }

    /// Reads CSV. The header row gives the columns: Kind (TG or Unit), Id
    /// (or From and To), Action (Allow or Deny), Priority, Record, Label
    /// (Alpha Tag). A Mode column with "E" (the RadioReference talkgroup
    /// export) and no Action makes a Deny rule.
    pub fn import_csv(&mut self, text: &str) -> Import {
        let mut out = Import::default();
        let mut cols: Option<[Option<usize>; 9]> = None;
        for (i, raw) in text.lines().enumerate() {
            let line_no = i + 1;
            let ln = raw.trim();
            if ln.is_empty() || ln.starts_with('#') {
                continue;
            }
            let f = split_csv(ln);
            let Some(c) = cols else {
                let h = [
                    col(&f, &["kind", "type"]),
                    col(&f, &["id", "decimal", "dec", "tgid", "talkgroup"]),
                    col(&f, &["from", "low"]),
                    col(&f, &["to", "high"]),
                    col(&f, &["action", "act"]),
                    col(&f, &["priority", "pri"]),
                    col(&f, &["record", "rec"]),
                    col(&f, &["label", "alpha tag", "name", "alpha"]),
                    col(&f, &["mode"]),
                ];
                if h[1].is_none() && h[2].is_none() {
                    out.bad(line_no, "no id column in the header row");
                    return out;
                }
                cols = Some(h);
                continue;
            };
            let [
                c_kind,
                c_id,
                c_from,
                c_to,
                c_act,
                c_pri,
                c_rec,
                c_lab,
                c_mode,
            ] = c;
            let cell =
                |n: Option<usize>| n.and_then(|n| f.get(n)).map(String::as_str).unwrap_or("");
            let (lo, hi) = if c_from.is_some() {
                let Some(lo) = integer(cell(c_from)) else {
                    out.bad(line_no, "bad id");
                    continue;
                };
                let hi = if cell(c_to).is_empty() {
                    Some(lo)
                } else {
                    integer(cell(c_to))
                };
                let Some(hi) = hi else {
                    out.bad(line_no, "bad range end");
                    continue;
                };
                (lo, hi)
            } else {
                let Some(v) = integer(cell(c_id)) else {
                    out.bad(line_no, "bad id");
                    continue;
                };
                (v, v)
            };
            if lo < 0 || hi < lo || hi > 0xFFFFFF {
                out.bad(line_no, "id out of range");
                continue;
            }
            let kind = cell(c_kind).to_lowercase();
            let act = cell(c_act).to_lowercase();
            if !act.is_empty() && act != "allow" && act != "deny" {
                out.bad(line_no, "action is allow or deny");
                continue;
            }
            let mut allow = act != "deny";
            if act.is_empty() && cell(c_mode).contains('E') {
                allow = false;
            }
            let priority = if cell(c_pri).is_empty() {
                Some(0)
            } else {
                integer(cell(c_pri)).filter(|p| (0..=10).contains(p))
            };
            let Some(priority) = priority else {
                out.bad(line_no, "priority is 0 to 10");
                continue;
            };
            let rec = cell(c_rec).to_lowercase();
            self.rules.push(AccessRule {
                kind: if matches!(kind.as_str(), "unit" | "radio" | "id") {
                    RuleKind::Unit
                } else {
                    RuleKind::Talkgroup
                },
                lo,
                hi,
                allow,
                priority: priority as i32,
                record: !matches!(rec.as_str(), "0" | "no" | "false" | "off"),
                label: cell(c_lab).to_string(),
            });
            out.taken += 1;
        }
        out
    }

    pub fn export_csv(&self) -> String {
        let mut o = String::from("Kind,From,To,Action,Priority,Record,Label\n");
        for r in &self.rules {
            o += &format!(
                "{},{},{},{},{},{},\"{}\"\n",
                if r.kind == RuleKind::Unit {
                    "Unit"
                } else {
                    "TG"
                },
                r.lo,
                r.hi,
                if r.allow { "Allow" } else { "Deny" },
                r.priority,
                if r.record { "yes" } else { "no" },
                r.label.replace('"', "\"\"")
            );
        }
        o
    }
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

impl Role {
    pub fn name(self) -> &'static str {
        match self {
            Role::Control => "control",
            Role::Voice => "voice",
            Role::Idle => "idle",
            Role::Lost => "lost",
            Role::Off => "off",
        }
    }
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

impl CallState {
    pub fn name(self) -> &'static str {
        match self {
            CallState::Tuning => "tuning",
            CallState::Active => "active",
            CallState::Hold => "hold",
            CallState::Ended => "ended",
        }
    }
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
}

impl Default for PoolConfig {
    fn default() -> Self {
        PoolConfig {
            hang_s: 2.0,
            max_setup_s: 3.0,
            setup_backoff_s: 6.0,
            ended_cooldown_s: 4.0,
            max_call_s: 1800.0,
            edge_guard_hz: 12500.0,
            cc_loss_s: 5.0,
            not_followed_log_s: 30.0,
            max_calls: 8,
            dedup_sites: true,
            dedup_swap_s: 2.5,
            dedup_swap_db: 6.0,
            system_name: "sys".into(),
            preempt: true,
            allow_slices: true,
            promote_control: true,
        }
    }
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

impl CallRecord {
    pub fn active(&self) -> bool {
        self.state != CallState::Ended
    }
    pub fn duration_s(&self) -> f64 {
        (if self.state == CallState::Ended {
            self.end_s
        } else {
            self.last_voice_s
        }) - self.start_s
    }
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

fn mhz(hz: f64) -> String {
    format!("{:.4} MHz", hz / 1e6)
}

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

impl Default for TrunkPool {
    fn default() -> Self {
        TrunkPool::new(PoolConfig::default())
    }
}

fn rank(priority: i32, emergency: bool) -> i32 {
    if emergency {
        0
    } else if priority <= 0 {
        11
    } else {
        priority
    }
}

impl TrunkPool {
    pub fn new(cfg: PoolConfig) -> Self {
        TrunkPool {
            cfg,
            plan: ChannelPlan::default(),
            access: AccessList::default(),
            dev: Vec::new(),
            log: Vec::new(),
            live: Vec::new(),
            ctl: None,
            cc_hz: 0.0,
            last_cc: 0.0,
            cc_seen: false,
            next: 1,
            st: PoolStats::default(),
            retune_sum: 0.0,
            ended: Vec::new(),
            block: Vec::new(),
            noted: Vec::new(),
            why: String::new(),
            last_now: 0.0,
            messages: Vec::new(),
            events: Vec::new(),
            events_dropped: 0,
            wall_base: 0,
        }
    }
    pub fn config(&self) -> &PoolConfig {
        &self.cfg
    }
    pub fn set_config(&mut self, c: PoolConfig) {
        self.cfg = c;
    }
    pub fn stats(&self) -> &PoolStats {
        &self.st
    }
    pub fn calls(&self) -> &[CallRecord] {
        &self.log
    }
    pub fn take_events(&mut self) -> Vec<PoolEvent> {
        std::mem::take(&mut self.events)
    }
    fn emit(&mut self, e: PoolEvent) {
        if self.events.len() >= MAX_EVENTS {
            self.events_dropped += 1;
        } else {
            self.events.push(e);
        }
    }
    fn note(&mut self, s: String) {
        self.messages.push(s);
        if self.messages.len() > MAX_MESSAGES {
            let n = self.messages.len() - MAX_MESSAGES;
            self.messages.drain(..n);
        }
    }

    // -------------------------------------------------------------------------------------------- devices

    /// Adds a radio. The first radio that can decode a control channel is
    /// the control radio, unless [`TrunkPool::set_control`] says otherwise.
    pub fn add_device(&mut self, rx: Box<dyn VoiceReceiver>) -> usize {
        let slices = rx.max_slices();
        let present = rx.present();
        let can = rx.can_control();
        self.dev.push(Dev {
            rx: Some(rx),
            enabled: true,
            was_present: present,
            role: Role::Idle,
            call: 0,
            slice_calls: vec![0; slices],
            calls: 0,
        });
        let i = self.dev.len() - 1;
        if self.ctl.is_none() && can && present {
            self.ctl = Some(i);
            self.dev[i].role = Role::Control;
        }
        i
    }

    /// A radio was closed. A call on it ends as "device lost".
    pub fn remove_device(&mut self, i: usize) {
        if self.dev.get(i).is_none_or(|d| d.rx.is_none()) {
            return;
        }
        let now = self.last_now;
        self.device_lost(i, now);
        let d = &mut self.dev[i];
        d.rx = None;
        d.role = Role::Off;
        d.enabled = false;
        if self.ctl == Some(i) {
            self.ctl = None;
            self.promote(now);
        }
    }

    pub fn device_mut(&mut self, i: usize) -> Option<&mut (dyn VoiceReceiver + 'static)> {
        self.dev.get_mut(i).and_then(|d| d.rx.as_deref_mut())
    }

    pub fn set_control(&mut self, i: usize) -> bool {
        let ok = self
            .dev
            .get(i)
            .and_then(|d| d.rx.as_ref())
            .is_some_and(|r| r.can_control() && r.present());
        if !ok {
            return false;
        }
        if self.ctl == Some(i) {
            return true;
        }
        if self.live.iter().any(|l| l.dev == Some(i)) {
            return false;
        }
        if let Some(c) = self.ctl {
            self.dev[c].role = Role::Idle;
        }
        self.ctl = Some(i);
        self.dev[i].role = Role::Control;
        self.dev[i].enabled = true;
        true
    }

    pub fn set_enabled(&mut self, i: usize, on: bool) {
        if self.dev.get(i).is_none_or(|d| d.rx.is_none()) {
            return;
        }
        self.dev[i].enabled = on;
        if !on && self.ctl != Some(i) {
            let ids: Vec<u64> = self
                .live
                .iter()
                .filter(|l| l.dev == Some(i))
                .map(|l| l.id)
                .collect();
            for id in ids {
                self.end_call(id, "radio switched off", self.last_now, false);
            }
            self.dev[i].role = Role::Off;
        } else if on && self.dev[i].role == Role::Off {
            self.dev[i].role = Role::Idle;
        }
    }

    pub fn control_device(&self) -> Option<usize> {
        self.ctl
    }
    pub fn device_count(&self) -> usize {
        self.dev.len()
    }

    pub fn device(&self, i: usize) -> DeviceInfo {
        let mut o = DeviceInfo {
            index: i,
            tg: -1,
            ..Default::default()
        };
        let Some(d) = self.dev.get(i) else { return o };
        o.name = d.rx.as_ref().map_or("(removed)".into(), |r| r.name());
        o.role = d.role;
        o.present = d.rx.as_ref().is_some_and(|r| r.present());
        o.enabled = d.enabled;
        o.rx = d.rx.as_ref().map_or(RxState::Idle, |r| r.state());
        o.calls = d.calls;
        o.call = d.call;
        if self.ctl == Some(i) {
            o.freq_hz = self.cc_hz;
        }
        o.slices = self
            .live
            .iter()
            .filter(|l| l.dev == Some(i) && l.slice.is_some())
            .count();
        let show = if d.call != 0 {
            d.call
        } else {
            d.slice_calls.iter().copied().find(|c| *c != 0).unwrap_or(0)
        };
        if let Some(r) = self.log.iter().find(|r| show != 0 && r.id == show) {
            o.tg = r.tg;
            o.freq_hz = r.freq_hz;
            o.call = r.id;
        }
        o
    }
    pub fn devices(&self) -> Vec<DeviceInfo> {
        (0..self.dev.len()).map(|i| self.device(i)).collect()
    }

    fn usable(d: &Dev) -> bool {
        d.enabled
            && d.role != Role::Lost
            && d.role != Role::Off
            && d.rx.as_ref().is_some_and(|r| r.present())
    }

    /// Sets the control radio (the hint, else the present one, else the
    /// first that can), and makes all other present radios voice radios.
    pub fn auto_assign(&mut self, hint: Option<usize>) {
        let can = |d: &Dev| {
            d.rx.as_ref()
                .is_some_and(|r| r.can_control() && r.present())
        };
        let mut c = hint.filter(|&h| self.dev.get(h).is_some_and(can));
        if c.is_none() {
            c = self
                .ctl
                .filter(|&h| self.dev[h].rx.as_ref().is_some_and(|r| r.present()));
        }
        if c.is_none() {
            c = self.dev.iter().position(can);
        }
        self.ctl = c;
        let mut voice = 0;
        for (i, d) in self.dev.iter_mut().enumerate() {
            let Some(rx) = d.rx.as_ref() else { continue };
            d.enabled = true;
            if Some(i) == c {
                d.role = Role::Control;
            } else if !rx.present() {
                d.role = Role::Lost;
            } else {
                if d.call == 0 {
                    d.role = Role::Idle;
                }
                voice += 1;
            }
        }
        let msg = match c {
            None => "Auto-assign: no radio can take the control channel".to_string(),
            Some(c) => format!(
                "Auto-assign: {} on the control channel, {voice} voice radio{}",
                self.dev[c]
                    .rx
                    .as_ref()
                    .map(|r| r.name())
                    .unwrap_or_default(),
                if voice == 1 { "" } else { "s" }
            ),
        };
        self.note(msg);
    }

    // -------------------------------------------------------------------------------------------- control channel

    pub fn set_control_channel(&mut self, hz: f64) {
        self.cc_hz = hz;
    }
    pub fn control_channel_hz(&self) -> f64 {
        self.cc_hz
    }
    pub fn on_control_seen(&mut self, now: f64) {
        self.last_cc = now;
        self.cc_seen = true;
    }
    pub fn control_lost(&self, now: f64) -> bool {
        self.cc_seen && now - self.last_cc > self.cfg.cc_loss_s
    }

    // -------------------------------------------------------------------------------------------- helpers

    fn covers(&self, r: &dyn VoiceReceiver, hz: f64) -> bool {
        let span = r.capture_span_hz();
        span > 0.0 && (hz - r.capture_centre_hz()).abs() <= span / 2.0 - self.cfg.edge_guard_hz
    }

    fn pick_cover(&self, hz: f64) -> Option<usize> {
        let mut best = None;
        let mut best_free = 0;
        for (i, d) in self.dev.iter().enumerate() {
            if !Self::usable(d) || !self.covers(d.rx.as_deref().expect("usable"), hz) {
                continue;
            }
            let free = d.slice_calls.iter().filter(|c| **c == 0).count();
            if free == 0 {
                continue;
            }
            if free > best_free || (free == best_free && self.ctl == Some(i)) {
                best = Some(i);
                best_free = free;
            }
        }
        best
    }

    fn row(&self, id: u64) -> Option<usize> {
        self.log.iter().position(|r| r.id == id)
    }

    /// The followed call that can be taken first (the lowest rank).
    fn weakest(&self, priority: i32, emergency: bool) -> Option<u64> {
        let mine = rank(priority, emergency);
        let mut worst = None;
        let mut worst_rank = mine;
        let mut worst_start = 0.0;
        for l in &self.live {
            let Some(r) = self.row(l.id).map(|k| &self.log[k]) else {
                continue;
            };
            if !r.followed {
                continue;
            }
            let rr = rank(r.priority, r.emergency);
            if rr > worst_rank || (rr == worst_rank && rr > mine && r.start_s < worst_start) {
                worst = Some(l.id);
                worst_rank = rr;
                worst_start = r.start_s;
            }
        }
        worst
    }

    fn add_record(&mut self, g: &GrantEvent, d: &AccessDecision, now: f64) -> u64 {
        let r = CallRecord {
            id: self.next,
            wall_start: self.wall_base + now as i64,
            start_s: now,
            last_voice_s: now,
            last_grant_s: now,
            proto: g.proto,
            tg: g.tg,
            src: g.src,
            slot: g.slot,
            channel: g.channel,
            freq_hz: g.freq_hz,
            priority: d.priority,
            record: d.record,
            emergency: g.emergency,
            group: g.group,
            site: g.site,
            quality_db: g.quality_db,
            ..Default::default()
        };
        self.next += 1;
        self.log.push(r);
        if self.log.len() > MAX_LOG {
            let drop = self
                .log
                .iter()
                .take(200)
                .take_while(|r| !r.active())
                .count();
            self.log.drain(..drop);
        }
        self.st.calls += 1;
        self.next - 1
    }

    fn miss(&mut self, id: u64, why: &str, now: f64) {
        if let Some(k) = self.row(id) {
            let r = &mut self.log[k];
            r.missed = true;
            r.followed = false;
            r.note = why.into();
            r.state = CallState::Ended;
            r.end_s = now;
            r.end_reason = "not followed".into();
        }
    }

    fn voice_radios(&self) -> usize {
        self.dev
            .iter()
            .enumerate()
            .filter(|(i, d)| {
                Some(*i) != self.ctl && d.rx.is_some() && d.enabled && d.role != Role::Lost
            })
            .count()
    }

    // -------------------------------------------------------------------------------------------- grants

    /// A grant from the control channel at the time `now` (seconds).
    pub fn on_grant(&mut self, g: &GrantEvent, now: f64) {
        self.last_now = self.last_now.max(now);
        self.st.grants += 1;
        self.on_control_seen(now);
        if g.freq_hz <= 0.0 {
            let key = -1.0 - g.channel as f64;
            if self.noted_recently(key, now) {
                return;
            }
            self.note(format!(
                "Grant for channel {} has no frequency: add it to the channel plan",
                g.channel
            ));
            return;
        }
        // A late grant for a call that just ended does not open it again.
        if self.ended.iter().any(|&(tg, f, t)| {
            tg == g.tg && (f - g.freq_hz).abs() < 1.0 && now - t < self.cfg.ended_cooldown_s
        }) {
            return;
        }
        if self
            .block
            .iter()
            .any(|&(tg, until)| tg == g.tg && now < until)
        {
            return;
        }
        // The same call from another site is one call.
        if self.cfg.dedup_sites && g.site >= 0 {
            let cool = self.cfg.ended_cooldown_s;
            let found = self.log.iter().position(|r| {
                r.tg == g.tg
                    && r.group == g.group
                    && r.proto == g.proto
                    && r.site >= 0
                    && r.site != g.site
                    && r.followed
                    && (r.active() || now - r.end_s < cool)
                    && !(g.src >= 0 && r.src >= 0 && g.src != r.src)
            });
            if let Some(k) = found {
                let r = &mut self.log[k];
                r.last_grant_s = now;
                if !r.alt_sites.contains(&g.site) {
                    r.alt_sites.push(g.site);
                    r.duplicates += 1;
                    self.st.duplicates += 1;
                    if r.note.is_empty() {
                        r.note = format!("also granted by site {}", g.site);
                    }
                }
                let id = r.id;
                let swap = r.active()
                    && now - r.start_s <= self.cfg.dedup_swap_s
                    && g.quality_db > -900.0
                    && r.quality_db > -900.0
                    && g.quality_db >= r.quality_db + self.cfg.dedup_swap_db;
                if swap && self.live.iter().any(|l| l.id == id) {
                    self.end_call(id, "better copy at another site", now, false);
                } else {
                    return;
                }
            }
        }
        // A call that runs now (followed or not).
        let running = self
            .log
            .iter()
            .position(|r| r.tg == g.tg && r.group == g.group && r.active());
        if let Some(k) = running {
            let r = &mut self.log[k];
            if (r.freq_hz - g.freq_hz).abs() < 1.0 && r.slot == g.slot {
                r.last_grant_s = now;
                if g.src >= 0 {
                    r.src = g.src;
                }
                return;
            }
            let id = r.id;
            if self.live.iter().any(|l| l.id == id) {
                self.end_call(id, "moved to another channel", now, false);
            }
        }
        let d = self.access.decide(g.tg, g.src);
        // A call that was not followed: a repeat of its grant is a new chance, in the same log row.
        let window = (self.cfg.hang_s * 2.0).max(2.5);
        let revive = self
            .log
            .iter()
            .rev()
            .take_while(|r| now - r.end_s < 3600.0)
            .find(|r| {
                r.missed
                    && r.tg == g.tg
                    && r.group == g.group
                    && (r.freq_hz - g.freq_hz).abs() < 1.0
                    && r.slot == g.slot
                    && now - r.last_grant_s <= window
            })
            .map(|r| r.id);
        let id = match revive {
            Some(id) => {
                let k = self.row(id).expect("found");
                let r = &mut self.log[k];
                r.last_grant_s = now;
                r.end_s = now;
                r.priority = d.priority;
                r.record = d.record;
                if g.src >= 0 {
                    r.src = g.src;
                }
                id
            }
            None => {
                let id = self.add_record(g, &d, now);
                let k = self.row(id).expect("added");
                self.log[k].state = CallState::Ended;
                self.log[k].end_s = now;
                id
            }
        };
        if g.encrypted {
            if revive.is_none() {
                let k = self.row(id).expect("row");
                self.log[k].encrypted = true;
                self.st.encrypted += 1;
                self.miss(id, "encrypted: never followed", now);
            }
            return;
        }
        if !d.allow {
            if revive.is_none() {
                self.st.missed_denied += 1;
                self.miss(
                    id,
                    if d.reason.is_empty() {
                        "denied"
                    } else {
                        &d.reason
                    },
                    now,
                );
            }
            return;
        }
        self.start(g, &d, id, now);
    }

    fn noted_recently(&mut self, key: f64, now: f64) -> bool {
        let every = self.cfg.not_followed_log_s;
        if let Some(n) = self.noted.iter_mut().find(|n| (n.0 - key).abs() < 1.0) {
            if now - n.1 < every {
                return true;
            }
            n.1 = now;
            return false;
        }
        self.noted.push((key, now));
        if self.noted.len() > 500 {
            self.noted.remove(0);
        }
        false
    }

    fn assign(&mut self, id: u64, dev: usize, slice: Option<usize>, now: f64) {
        self.live.push(Live {
            id,
            dev: Some(dev),
            slice,
            tune_at: now,
        });
        let name = self.dev[dev]
            .rx
            .as_ref()
            .map(|r| r.name())
            .unwrap_or_default();
        let k = self.row(id).expect("row");
        let r = &mut self.log[k];
        r.device = Some(dev);
        r.slice = slice;
        r.device_name = name;
        r.followed = true;
        r.missed = false;
        r.note.clear();
        r.end_reason.clear();
        r.state = CallState::Tuning;
        r.start_s = now;
        r.last_voice_s = now;
        r.last_grant_s = now;
        r.end_s = 0.0;
        r.wall_start = self.wall_base + now as i64;
        let start = r.clone();
        let d = &mut self.dev[dev];
        d.calls += 1;
        match slice {
            Some(s) => d.slice_calls[s] = id,
            None => {
                d.call = id;
                if self.ctl != Some(dev) {
                    d.role = Role::Voice;
                }
            }
        }
        self.st.followed += 1;
        self.emit(PoolEvent::CallStart(start));
    }

    fn start(&mut self, g: &GrantEvent, d: &AccessDecision, id: u64, now: f64) {
        let tr = TuneRequest {
            freq_hz: g.freq_hz,
            proto: g.proto,
            slot: g.slot,
            tg: g.tg,
            src: g.src,
            control: false,
        };
        let was_missed = |p: &Self| p.row(id).is_some_and(|k| p.log[k].missed);
        if self.live.len() >= self.cfg.max_calls {
            if !was_missed(self) {
                self.st.missed_busy += 1;
            }
            self.miss(id, "busy: call limit reached", now);
            return;
        }
        let my_rank = rank(d.priority, g.emergency);
        for attempt in 0..2 {
            // 1. A radio whose capture holds the channel: a slice, no retune.
            if self.cfg.allow_slices
                && let Some(c) = self.pick_cover(g.freq_hz)
            {
                let slice = self.dev[c].rx.as_mut().and_then(|r| r.open_slice(&tr));
                if let Some(s) = slice.filter(|&s| self.dev[c].slice_calls.get(s) == Some(&0)) {
                    self.assign(id, c, Some(s), now);
                    return;
                }
            }
            // 2. An idle voice radio, the one whose capture is nearest first.
            let mut cand: Vec<usize> = (0..self.dev.len())
                .filter(|&i| {
                    let dv = &self.dev[i];
                    Some(i) != self.ctl
                        && Self::usable(dv)
                        && dv.call == 0
                        && dv.slice_calls.iter().all(|c| *c == 0)
                })
                .collect();
            let dist = |p: &Self, i: usize| {
                (p.dev[i]
                    .rx
                    .as_ref()
                    .map_or(f64::MAX, |r| r.capture_centre_hz())
                    - g.freq_hz)
                    .abs()
            };
            cand.sort_by(|&a, &b| {
                dist(self, a)
                    .total_cmp(&dist(self, b))
                    .then(self.dev[a].calls.cmp(&self.dev[b].calls))
            });
            for i in cand {
                if self.dev[i].rx.as_mut().is_some_and(|r| r.tune(&tr)) {
                    self.assign(id, i, None, now);
                    return;
                }
            }
            // 3. A call with a lower priority gives its radio.
            if attempt == 0
                && self.cfg.preempt
                && let Some(w) = self.weakest(d.priority, g.emergency)
            {
                let wr = &self.log[self.row(w).expect("row")];
                if rank(wr.priority, wr.emergency) > my_rank {
                    let msg = format!("TG {} takes the radio from TG {}", g.tg, wr.tg);
                    self.note(msg);
                    self.st.preempted += 1;
                    self.end_call(w, "preempted", now, false);
                    continue;
                }
            }
            break;
        }
        // No radio can take it.
        let first = !was_missed(self);
        let inside = self.dev.iter().any(|d| {
            Self::usable(d)
                && d.rx
                    .as_ref()
                    .is_some_and(|r| r.max_slices() > 0 && self.covers(r.as_ref(), g.freq_hz))
        });
        if inside && self.cfg.allow_slices {
            if first {
                self.st.missed_busy += 1;
            }
            self.miss(id, "busy: every voice slot is in use", now);
        } else if self.voice_radios() == 0 {
            let span = self
                .ctl
                .and_then(|c| self.dev[c].rx.as_ref())
                .map_or(0.0, |r| r.capture_span_hz());
            let need = (g.freq_hz - self.cc_hz).abs() + 2.0 * self.cfg.edge_guard_hz;
            let b = format!(
                "outside the capture, needs {:.1} MHz ({}, the capture is {:.1} MHz wide): add a second radio or widen the capture",
                need / 1e6,
                mhz(g.freq_hz),
                span / 1e6
            );
            self.why = format!("Control channel only: {b}");
            if !self.noted_recently(g.freq_hz, now) {
                self.note(format!("Call on {b}"));
            }
            if first {
                self.st.missed_outside += 1;
            }
            self.miss(id, &b, now);
        } else {
            if first {
                self.st.missed_busy += 1;
            }
            self.miss(id, "busy: every voice radio is on a call", now);
        }
    }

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

    fn end_call(&mut self, id: u64, why: &str, now: f64, cooldown: bool) {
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
        if let Some(r) = ended {
            self.emit(PoolEvent::CallEnd(r));
        }
    }

    fn device_lost(&mut self, di: usize, now: f64) {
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

    fn promote(&mut self, now: f64) {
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
                "Following {calls} call{}: TG {} on {}{}",
                if calls == 1 { "" } else { "s" },
                first.tg,
                mhz(first.freq_hz),
                if calls > 1 { " and more" } else { "" }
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

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::{Arc, Mutex};

    #[derive(Default)]
    struct FakeState {
        present: bool,
        tuned: f64,
        state: RxState,
        hearing: bool,
        encrypted: bool,
        tunes: u32,
        slices: Vec<bool>,
    }

    struct Fake {
        name: String,
        centre: f64,
        span: f64,
        control: bool,
        s: Arc<Mutex<FakeState>>,
    }

    fn fake(
        name: &str,
        centre: f64,
        span: f64,
        slices: usize,
    ) -> (Box<dyn VoiceReceiver>, Arc<Mutex<FakeState>>) {
        let s = Arc::new(Mutex::new(FakeState {
            present: true,
            slices: vec![false; slices],
            ..Default::default()
        }));
        (
            Box::new(Fake {
                name: name.into(),
                centre,
                span,
                control: true,
                s: s.clone(),
            }),
            s,
        )
    }

    impl VoiceReceiver for Fake {
        fn name(&self) -> String {
            self.name.clone()
        }
        fn present(&self) -> bool {
            self.s.lock().unwrap().present
        }
        fn can_control(&self) -> bool {
            self.control
        }
        fn capture_centre_hz(&self) -> f64 {
            self.centre
        }
        fn capture_span_hz(&self) -> f64 {
            self.span
        }
        fn max_slices(&self) -> usize {
            self.s.lock().unwrap().slices.len()
        }
        fn tune(&mut self, r: &TuneRequest) -> bool {
            let mut s = self.s.lock().unwrap();
            s.tuned = r.freq_hz;
            s.state = RxState::Tuning;
            s.tunes += 1;
            true
        }
        fn state(&self) -> RxState {
            self.s.lock().unwrap().state
        }
        fn hearing_voice(&self) -> bool {
            self.s.lock().unwrap().hearing
        }
        fn encrypted_heard(&self) -> bool {
            self.s.lock().unwrap().encrypted
        }
        fn release(&mut self) {
            let mut s = self.s.lock().unwrap();
            s.tuned = 0.0;
            s.state = RxState::Idle;
            s.hearing = false;
        }
        fn open_slice(&mut self, _r: &TuneRequest) -> Option<usize> {
            let mut s = self.s.lock().unwrap();
            let k = s.slices.iter().position(|b| !b)?;
            s.slices[k] = true;
            Some(k)
        }
        fn close_slice(&mut self, k: usize) {
            self.s.lock().unwrap().slices[k] = false;
        }
        fn slice_hearing(&self, _k: usize) -> bool {
            self.s.lock().unwrap().hearing
        }
    }

    fn grant(tg: i64, hz: f64) -> GrantEvent {
        GrantEvent {
            proto: Proto::P25p1,
            tg,
            src: 100,
            freq_hz: hz,
            ..Default::default()
        }
    }

    #[test]
    fn plan_csv_and_p25() {
        let mut p = ChannelPlan::default();
        let r = p.import_csv("# x\nsystem,Metro,0xBEE00,0x1A,0x293\niden,1,851.00625,6.25,-45,12.5\niden_up,2,769.00625,12.5,30,,2\nchan,5,460.125\nbogus,1\n");
        assert_eq!(r.taken, 4);
        assert_eq!(r.skipped, 1);
        assert_eq!(p.wacn, 0xBEE00);
        assert_eq!(
            p.p25_freq((1 << 12) | 10),
            Some((851_006_250.0 + 10.0 * 6250.0, -1))
        );
        let (f, slot) = p.p25_freq((2 << 12) | 7).unwrap();
        assert_eq!((f, slot), (769_006_250.0 + 3.0 * 12500.0, 1));
        assert_eq!(p.p25_freq(3 << 12), None);
        assert_eq!(p.channel_hz(5), 460_125_000.0);
        let mut q = ChannelPlan::default();
        assert_eq!(q.import_csv(&p.export_csv()).skipped, 0);
        assert_eq!(q, p);
        let mut t = ChannelPlan::default();
        assert_eq!(
            t.import_csv("LCN,Frequency\n1,453.1\n2,453.2\n3,x\n").taken,
            2
        );
        assert_eq!(t.channel_hz(2), 453_200_000.0);
        let g = grant_p25(&p, (2 << 12) | 7, 1, 2, false, false);
        assert_eq!(g.proto, Proto::P25p2);
        assert_eq!(g.slot, 1);
    }

    #[test]
    fn adapters() {
        let g = grant_mpt1327(105, 100, 160e6, 12500.0, 1, 2, true);
        assert_eq!(g.freq_hz, 160e6 + 5.0 * 12500.0);
        let t = grant_tetra(380e6, 4, 1, 2, 1, 2, false);
        assert_eq!(t.freq_hz, 380e6 + 100_000.0 + 6250.0);
        assert_eq!(grant_tetra(380e6, 4, 9, 2, 1, 2, false).freq_hz, 0.0);
        let mut p = ChannelPlan::default();
        p.set_channel(3, 450e6);
        assert_eq!(
            grant_from_lcn(Proto::DmrCapPlus, &p, 3, 1, 2, true, false, false, 1).freq_hz,
            450e6
        );
    }

    #[test]
    fn access_rules() {
        let mut a = AccessList::default();
        let r = a.import_csv("Kind,From,To,Action,Priority,Record,Label\nTG,100,199,Allow,2,yes,Fire\nTG,150,150,Deny,0,no,\"Ops, closed\"\nUnit,5000,5000,Deny,,,Bad radio\nTG,x,,,,,\n");
        assert_eq!((r.taken, r.skipped), (3, 1));
        assert!(a.decide(120, 1).allow);
        assert_eq!(a.decide(120, 1).priority, 2);
        assert_eq!(a.decide(150, 1).reason, "talkgroup denied: Ops, closed");
        assert_eq!(a.decide(120, 5000).reason, "unit denied: Bad radio");
        let mut b = AccessList::default();
        b.import_csv(&a.export_csv());
        assert_eq!(b.rules, a.rules);
        let mut rr = AccessList::default();
        rr.import_csv("Decimal,Mode,Alpha Tag\n10,D,One\n11,DE,Two\n");
        assert!(rr.decide(10, -1).allow);
        assert!(!rr.decide(11, -1).allow);
        a.allow_by_default = false;
        assert!(!a.decide(5, 1).allow);
    }

    #[test]
    fn follows_a_call_and_ends_on_hang() {
        let mut p = TrunkPool::default();
        let (c, _cs) = fake("ctl", 851e6, 2.4e6, 0);
        let (v, vs) = fake("voice", 0.0, 0.0, 0);
        p.add_device(c);
        p.add_device(v);
        assert_eq!(p.control_device(), Some(0));
        p.on_grant(&grant(100, 855e6), 1.0);
        assert_eq!(vs.lock().unwrap().tuned, 855e6);
        assert_eq!(p.now_talking().len(), 1);
        assert!(matches!(p.take_events()[0], PoolEvent::CallStart(_)));
        vs.lock().unwrap().hearing = true;
        p.tick(1.2);
        assert_eq!(p.now_talking()[0].state, CallState::Active);
        assert!(p.status_line(1.2).starts_with("Following 1 call"));
        vs.lock().unwrap().hearing = false;
        p.tick(2.0);
        assert_eq!(p.now_talking()[0].state, CallState::Hold);
        p.tick(3.5);
        assert!(p.now_talking().is_empty());
        assert_eq!(p.calls()[0].end_reason, "hang time over");
        assert_eq!(vs.lock().unwrap().tuned, 0.0, "released");
        // A late grant in the cooldown does not open the call again.
        p.on_grant(&grant(100, 855e6), 4.0);
        assert!(p.now_talking().is_empty());
        assert_eq!(p.stats().followed, 1);
        let ev = p.take_events();
        assert!(matches!(&ev[0], PoolEvent::CallEnd(r) if r.tg == 100));
    }

    #[test]
    fn encrypted_denied_busy_and_preempt() {
        let mut p = TrunkPool::default();
        let (c, _) = fake("ctl", 851e6, 0.0, 0);
        let (v, vs) = fake("voice", 0.0, 0.0, 0);
        p.add_device(c);
        p.add_device(v);
        p.access.rules.push(AccessRule {
            lo: 7,
            hi: 7,
            allow: false,
            ..Default::default()
        });
        p.access.rules.push(AccessRule {
            lo: 1,
            hi: 1,
            priority: 1,
            ..Default::default()
        });
        p.access.rules.push(AccessRule {
            lo: 2,
            hi: 2,
            priority: 5,
            ..Default::default()
        });
        let mut e = grant(3, 852e6);
        e.encrypted = true;
        p.on_grant(&e, 0.0);
        assert_eq!(p.stats().encrypted, 1);
        assert_eq!(vs.lock().unwrap().tunes, 0);
        p.on_grant(&grant(7, 852e6), 0.0);
        assert_eq!(p.stats().missed_denied, 1);
        p.on_grant(&grant(2, 853e6), 0.0);
        assert_eq!(vs.lock().unwrap().tuned, 853e6);
        p.on_grant(&grant(9, 854e6), 0.1);
        assert_eq!(p.stats().missed_busy, 1);
        assert_eq!(
            p.calls().last().unwrap().note,
            "busy: every voice radio is on a call"
        );
        p.on_grant(&grant(1, 855e6), 0.2);
        assert_eq!(p.stats().preempted, 1);
        assert_eq!(vs.lock().unwrap().tuned, 855e6);
        assert_eq!(p.now_talking()[0].tg, 1);
    }

    #[test]
    fn no_signal_backoff_and_encrypted_heard() {
        let mut p = TrunkPool::default();
        let (c, _) = fake("ctl", 851e6, 0.0, 0);
        let (v, vs) = fake("voice", 0.0, 0.0, 0);
        p.add_device(c);
        p.add_device(v);
        p.on_grant(&grant(5, 852e6), 0.0);
        p.tick(3.5);
        assert_eq!(p.stats().missed_no_signal, 1);
        assert!(p.calls()[0].missed);
        p.on_grant(&grant(5, 852e6), 4.0);
        assert_eq!(vs.lock().unwrap().tunes, 1, "the talkgroup waits");
        p.on_grant(&grant(5, 852e6), 10.0);
        assert_eq!(vs.lock().unwrap().tunes, 2);
        vs.lock().unwrap().encrypted = true;
        p.tick(10.1);
        assert!(p.now_talking().is_empty());
        assert!(p.calls().last().unwrap().encrypted);
    }

    #[test]
    fn single_radio_slices_and_outside() {
        let mut p = TrunkPool::default();
        let (c, cs) = fake("one", 851e6, 2.4e6, 2);
        p.add_device(c);
        p.set_control_channel(851.1e6);
        p.on_grant(&grant(1, 851.5e6), 0.0);
        p.on_grant(&grant(2, 850.5e6), 0.0);
        assert_eq!(p.now_talking().len(), 2);
        assert_eq!(p.device(0).slices, 2);
        p.on_grant(&grant(3, 851.6e6), 0.0);
        assert_eq!(
            p.calls().last().unwrap().note,
            "busy: every voice slot is in use"
        );
        p.on_grant(&grant(4, 860e6), 0.0);
        assert!(
            p.calls()
                .last()
                .unwrap()
                .note
                .starts_with("outside the capture")
        );
        assert!(p.status_line(0.0).starts_with("Control channel only"));
        assert_eq!(p.stats().missed_outside, 1);
        p.tick(1.0);
        p.tick(5.0);
        assert!(
            p.now_talking().is_empty(),
            "the slices end at the hang time"
        );
        assert!(cs.lock().unwrap().slices.iter().all(|b| !b));
        p.on_grant(
            &GrantEvent {
                channel: 77,
                ..grant(5, 0.0)
            },
            6.0,
        );
        assert!(p.messages.last().unwrap().contains("channel 77"));
    }

    #[test]
    fn device_loss_and_promotion() {
        let mut p = TrunkPool::default();
        let (c, cs) = fake("ctl", 851e6, 0.0, 0);
        let (v, vs) = fake("voice", 0.0, 0.0, 0);
        let (w, _ws) = fake("spare", 0.0, 0.0, 0);
        p.add_device(c);
        p.add_device(v);
        p.add_device(w);
        p.set_control_channel(851e6);
        p.on_grant(&grant(1, 852e6), 0.0);
        assert_eq!(p.device(1).tg, 1);
        vs.lock().unwrap().present = false;
        p.tick(0.5);
        assert_eq!(p.stats().device_lost, 1);
        assert_eq!(p.device(1).role, Role::Lost);
        assert!(p.now_talking().is_empty());
        cs.lock().unwrap().present = false;
        p.tick(1.0);
        assert_eq!(p.control_device(), Some(2));
        assert!(
            p.messages
                .iter()
                .any(|m| m.contains("spare now on the control channel"))
        );
        assert!(p.call_log_csv().lines().count() >= 2);
        p.clear();
        assert!(p.calls().is_empty());
    }

    #[test]
    fn site_duplicates_are_one_call() {
        let mut p = TrunkPool::default();
        let (c, _) = fake("ctl", 851e6, 0.0, 0);
        let (v, _) = fake("v1", 0.0, 0.0, 0);
        let (w, ws) = fake("v2", 0.0, 0.0, 0);
        p.add_device(c);
        p.add_device(v);
        p.add_device(w);
        p.on_grant(
            &GrantEvent {
                site: 1,
                quality_db: 10.0,
                ..grant(1, 852e6)
            },
            0.0,
        );
        p.on_grant(
            &GrantEvent {
                site: 2,
                quality_db: 11.0,
                ..grant(1, 853e6)
            },
            0.1,
        );
        assert_eq!(p.now_talking().len(), 1);
        assert_eq!(p.stats().duplicates, 1);
        assert_eq!(ws.lock().unwrap().tunes, 0);
    }
}
