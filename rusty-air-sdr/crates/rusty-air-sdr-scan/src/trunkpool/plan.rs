// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
        let mut o = String::from("# RustyAirSDR trunk channel plan\n");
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
