// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
            keys: Vec::new(),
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

pub(super) fn split_csv(line: &str) -> Vec<String> {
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
pub(super) fn integer(s: &str) -> Option<i64> {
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
pub(super) fn freq_hz(s: &str) -> Option<f64> {
    let v = num(s).filter(|v| *v > 0.0)?;
    let hz = if v >= 1e5 { v } else { v * 1e6 };
    (1e5..=1e11).contains(&hz).then_some(hz)
}

/// Hz (1000 or more) or kHz.
pub(super) fn step_hz(s: &str) -> Option<f64> {
    let v = num(s).filter(|v| *v > 0.0)?;
    let hz = if v >= 1000.0 { v } else { v * 1e3 };
    (100.0..=1e7).contains(&hz).then_some(hz)
}

/// A signed offset: Hz (|v| 1000 or more) or MHz.
pub(super) fn offset_hz(s: &str) -> Option<f64> {
    let v = num(s)?;
    let hz = if v.abs() >= 1000.0 { v } else { v * 1e6 };
    (hz.abs() <= 1e10).then_some(hz)
}

pub(super) fn col(h: &[String], names: &[&str]) -> Option<usize> {
    h.iter()
        .position(|c| names.iter().any(|n| c.to_lowercase() == *n))
}

impl Import {
    pub(super) fn bad(&mut self, line: usize, why: &str) {
        self.skipped += 1;
        if self.errors.len() < 10 {
            self.errors.push(format!("line {line}: {why}"));
        }
    }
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
