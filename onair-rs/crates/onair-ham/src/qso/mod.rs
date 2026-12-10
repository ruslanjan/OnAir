// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Weak-signal operating (WSJT-X style) for FT8, FT4, FT2, Q65, FST4,
//! MSK144, JT65, JT9 and JT4: the slot timing, the standard messages, the
//! reader of a decoded message, the QSO auto-sequence ([`QsoEngine`]) and
//! the WSPR beacon ([`WsprBeacon`]). Port of `core/src/ham/ham.cpp` and
//! `ham_wspr.cpp`.
//!
//! Pure logic: no audio, no radio and no clock of its own (the caller gives
//! UTC seconds). Nothing here transmits. The app asks the engine for the
//! message of a slot and sends it only through the TX path and its safety
//! check.

use crate::band::call_valid;

mod beacon;
mod engine;

pub use beacon::{WSPR_DBM, WsprBeacon, WsprBeaconConfig, wspr_dbm_valid};
pub use engine::{QsoConfig, QsoEngine, QsoEvent, QsoRecord, QsoState};

/// A slot mode of the Operate page.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize, Default,
)]
pub enum SlotMode {
    #[default]
    Ft8,
    Ft4,
    Ft2,
    Q65,
    Fst4,
    Msk144,
    Jt65,
    Jt9,
    Jt4,
    /// The WSPR beacon (transmit only, no QSO).
    Wspr,
}

impl SlotMode {
    /// The modes in the order of the mode bar.
    pub const ALL: [SlotMode; 10] = [
        SlotMode::Ft8,
        SlotMode::Ft4,
        SlotMode::Ft2,
        SlotMode::Q65,
        SlotMode::Fst4,
        SlotMode::Msk144,
        SlotMode::Jt65,
        SlotMode::Jt9,
        SlotMode::Jt4,
        SlotMode::Wspr,
    ];

    /// The ADIF MODE ("FT8").
    pub fn name(self) -> &'static str {
        match self {
            SlotMode::Ft8 => "FT8",
            SlotMode::Ft4 => "FT4",
            SlotMode::Ft2 => "FT2",
            SlotMode::Q65 => "Q65",
            SlotMode::Fst4 => "FST4",
            SlotMode::Msk144 => "MSK144",
            SlotMode::Jt65 => "JT65",
            SlotMode::Jt9 => "JT9",
            SlotMode::Jt4 => "JT4",
            SlotMode::Wspr => "WSPR",
        }
    }

    /// The id of the receiver mode ("ft8").
    pub fn mode_id(self) -> &'static str {
        match self {
            SlotMode::Ft8 => "ft8",
            SlotMode::Ft4 => "ft4",
            SlotMode::Ft2 => "ft2",
            SlotMode::Q65 => "q65",
            SlotMode::Fst4 => "fst4",
            SlotMode::Msk144 => "msk144",
            SlotMode::Jt65 => "jt65",
            SlotMode::Jt9 => "jt9",
            SlotMode::Jt4 => "jt4",
            SlotMode::Wspr => "wspr",
        }
    }

    /// The slot mode of a receiver mode id.
    pub fn from_mode_id(id: &str) -> Option<SlotMode> {
        SlotMode::ALL.into_iter().find(|m| m.mode_id() == id)
    }

    /// The slot length, s (Q65 and FST4 at their 60 s default).
    pub fn period(self) -> f64 {
        match self {
            SlotMode::Ft4 => 7.5,
            SlotMode::Ft2 => 3.75,
            SlotMode::Wspr => 120.0,
            SlotMode::Jt65 | SlotMode::Jt9 | SlotMode::Jt4 | SlotMode::Q65 | SlotMode::Fst4 => 60.0,
            SlotMode::Ft8 | SlotMode::Msk144 => 15.0,
        }
    }

    /// The QSO engine runs this mode (all but the WSPR beacon).
    pub fn has_qso(self) -> bool {
        self != SlotMode::Wspr
    }

    /// JT65, JT9 and JT4 end with RRR; the other modes with RR73.
    pub fn uses_rrr(self) -> bool {
        matches!(self, SlotMode::Jt65 | SlotMode::Jt9 | SlotMode::Jt4)
    }

    /// The occupied bandwidth for the TX check, Hz (sub-mode A).
    pub fn bw_hz(self) -> f64 {
        match self {
            SlotMode::Ft8 | SlotMode::Fst4 => 50.0,
            SlotMode::Ft4 => 90.0,
            SlotMode::Ft2 => 170.0,
            SlotMode::Wspr => 6.0,
            SlotMode::Jt65 => 180.0,
            SlotMode::Jt9 => 16.0,
            SlotMode::Jt4 => 18.0,
            SlotMode::Q65 => 110.0,
            SlotMode::Msk144 => 2400.0,
        }
    }

    /// The usual dial frequency of the mode on a band, MHz (0: none).
    pub fn dial_mhz(self, band: &str) -> f64 {
        let Some(b) = BAND_DIALS.iter().find(|b| b.0 == band) else {
            return 0.0;
        };
        match self {
            SlotMode::Ft8 | SlotMode::Q65 | SlotMode::Fst4 | SlotMode::Msk144 => b.1,
            SlotMode::Ft4 | SlotMode::Ft2 => b.2,
            SlotMode::Jt65 | SlotMode::Jt4 => b.3,
            SlotMode::Jt9 => b.4,
            SlotMode::Wspr => b.5,
        }
    }
}

/// The band bar: band, then the usual dial frequency (MHz) of FT8, FT4,
/// JT65, JT9 and WSPR (0: the mode has none there).
pub const BAND_DIALS: &[(&str, f64, f64, f64, f64, f64)] = &[
    ("160m", 1.840, 1.840, 1.838, 1.839, 1.8366),
    ("80m", 3.573, 3.575, 3.570, 3.572, 3.5686),
    ("60m", 5.357, 0.0, 0.0, 0.0, 5.2872),
    ("40m", 7.074, 7.0475, 7.076, 7.078, 7.0386),
    ("30m", 10.136, 10.140, 10.138, 10.140, 10.1387),
    ("20m", 14.074, 14.080, 14.076, 14.078, 14.0956),
    ("17m", 18.100, 18.104, 18.102, 18.104, 18.1046),
    ("15m", 21.074, 21.140, 21.076, 21.078, 21.0946),
    ("12m", 24.915, 24.919, 24.917, 24.919, 24.9246),
    ("10m", 28.074, 28.180, 28.076, 28.078, 28.1246),
    ("6m", 50.313, 50.318, 50.310, 50.312, 50.293),
    ("2m", 144.174, 144.170, 144.120, 0.0, 144.489),
];

// ---- slot timing -------------------------------------------------------------------------------------------

/// The index of the slot that holds `utc`.
pub fn slot_index(utc: f64, period: f64) -> i64 {
    (utc / period + 1e-9).floor() as i64
}

/// The slot that holds `utc` is an even one.
pub fn slot_even(utc: f64, period: f64) -> bool {
    slot_index(utc, period) & 1 == 0
}

/// The start of slot `index`, UTC seconds.
pub fn slot_start(index: i64, period: f64) -> f64 {
    index as f64 * period
}

// ---- messages ----------------------------------------------------------------------------------------------

fn up(s: &str) -> String {
    s.trim().to_ascii_uppercase()
}

fn grid4(g: &str) -> String {
    up(g).chars().take(4).collect()
}

/// A report as sent ("-05", "+12"), held to -30 ..= +32.
pub fn report_text(snr: i32) -> String {
    format!("{:+03}", snr.clamp(-30, 32))
}

/// "CQ K1ABC FN42".
pub fn msg_cq(me: &str, grid: &str) -> String {
    let g = grid4(grid);
    if g.is_empty() {
        format!("CQ {}", up(me))
    } else {
        format!("CQ {} {g}", up(me))
    }
}

/// "CQ DX K1ABC FN42" (1 to 4 letters; "" gives the plain CQ).
pub fn msg_cq_mod(modifier: &str, me: &str, grid: &str) -> String {
    let m: String = up(modifier)
        .chars()
        .filter(|c| c.is_ascii_alphabetic())
        .take(4)
        .collect();
    if m.is_empty() {
        msg_cq(me, grid)
    } else {
        format!("CQ {m} {}", msg_cq(me, grid).trim_start_matches("CQ "))
    }
}

/// "W9XYZ K1ABC FN42".
pub fn msg_grid(to: &str, me: &str, grid: &str) -> String {
    format!("{} {} {}", up(to), up(me), grid4(grid))
}

/// "W9XYZ K1ABC -05" or, with `roger`, "W9XYZ K1ABC R-05".
pub fn msg_report(to: &str, me: &str, snr: i32, roger: bool) -> String {
    format!(
        "{} {} {}{}",
        up(to),
        up(me),
        if roger { "R" } else { "" },
        report_text(snr)
    )
}

pub fn msg_rr73(to: &str, me: &str) -> String {
    format!("{} {} RR73", up(to), up(me))
}

pub fn msg_rrr(to: &str, me: &str) -> String {
    format!("{} {} RRR", up(to), up(me))
}

pub fn msg_73(to: &str, me: &str) -> String {
    format!("{} {} 73", up(to), up(me))
}

/// FT8 free text: upper case, only the characters it can carry, 13 at most.
pub fn msg_free(text: &str) -> String {
    up(text)
        .chars()
        .filter(|c| c.is_ascii_alphanumeric() || " +-./?".contains(*c))
        .take(13)
        .collect()
}

/// The contest exchange: "K1ABC W9XYZ 6A WI" or "W9XYZ K1ABC R 579 0012".
pub fn msg_exch(to: &str, me: &str, exch: &str, roger: bool) -> String {
    let e = up(exch).split_whitespace().collect::<Vec<_>>().join(" ");
    format!(
        "{} {}{}{e}",
        up(to),
        up(me),
        if roger { " R " } else { " " }
    )
}

/// A text that the operator typed: a standard message stays as it is,
/// any other text becomes FT8 free text.
pub fn tx_text(s: &str) -> String {
    let u = up(s);
    if u.is_empty() {
        return u;
    }
    if parse_message(&u).kind == MsgKind::Other {
        msg_free(&u)
    } else {
        u
    }
}

/// What a decoded message is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MsgKind {
    #[default]
    Other,
    Cq,
    Grid,
    Report,
    RReport,
    Rr73,
    Rrr,
    Bye73,
    /// A contest exchange (ARRL Field Day or RTTY Roundup).
    Exch,
    RExch,
}

/// A decoded message, read.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ParsedMsg {
    pub kind: MsgKind,
    pub to: String,
    pub from: String,
    pub grid: String,
    /// The exchange of `Exch` and `RExch`: "6A WI", "579 0012".
    pub exch: String,
    /// `Exch` and `RExch`: 1 ARRL Field Day, 2 RTTY Roundup.
    pub contest: u8,
    pub report: i32,
}

fn strip_angle(s: &str) -> String {
    s.chars().filter(|c| *c != '<' && *c != '>').collect()
}

fn grid_like(s: &str) -> bool {
    let b = s.as_bytes();
    b.len() == 4
        && (b'A'..=b'R').contains(&b[0])
        && (b'A'..=b'R').contains(&b[1])
        && b[2].is_ascii_digit()
        && b[3].is_ascii_digit()
}

fn digits(s: &str) -> bool {
    !s.is_empty() && s.bytes().all(|c| c.is_ascii_digit())
}

/// "[TU;] TO FROM [R] 6A WI" (Field Day) or "[TU;] TO FROM [R] 579 WI|0012" (RTTY Roundup).
fn parse_contest(t: &[&str]) -> Option<ParsedMsg> {
    let t = if t.first() == Some(&"TU;") {
        &t[1..]
    } else {
        t
    };
    if t.len() != 4 && t.len() != 5 {
        return None;
    }
    let r = t.len() == 5;
    if r && t[2] != "R" {
        return None;
    }
    let (e1, e2) = (t[if r { 3 } else { 2 }], t[if r { 4 } else { 3 }]);
    let b1 = e1.as_bytes();
    let fd = (2..=3).contains(&e1.len())
        && (b'A'..=b'F').contains(&b1[b1.len() - 1])
        && digits(&e1[..e1.len() - 1])
        && (2..=3).contains(&e2.len())
        && e2.bytes().all(|c| c.is_ascii_alphabetic());
    let ru = e1.len() == 3
        && b1[0] == b'5'
        && b1[2] == b'9'
        && (b'2'..=b'9').contains(&b1[1])
        && !e2.is_empty()
        && e2.len() <= 4;
    let contest = if fd {
        1
    } else if ru {
        2
    } else {
        return None;
    };
    Some(ParsedMsg {
        kind: if r { MsgKind::RExch } else { MsgKind::Exch },
        to: strip_angle(t[0]),
        from: strip_angle(t[1]),
        exch: format!("{e1} {e2}"),
        contest,
        ..ParsedMsg::default()
    })
}

/// Read a decoded message.
pub fn parse_message(msg: &str) -> ParsedMsg {
    let u = up(msg);
    let t: Vec<&str> = u.split_whitespace().collect();
    if let Some(c) = parse_contest(&t) {
        return c;
    }
    let mut p = ParsedMsg::default();
    if t.len() >= 2 && t[0] == "CQ" {
        p.kind = MsgKind::Cq;
        let k = if t.len() >= 4
            && t[1].len() <= 4
            && t[1].bytes().all(|c| c.is_ascii_alphabetic())
            && !call_valid(t[1])
        {
            2
        } else {
            1
        };
        p.from = strip_angle(t[k]);
        if let Some(g) = t.get(k + 1).filter(|g| grid_like(g)) {
            p.grid = (*g).to_owned();
        }
        return p;
    }
    if t.len() < 3 {
        return p;
    }
    p.to = strip_angle(t[0]);
    p.from = strip_angle(t[1]);
    let x = t[2];
    match x {
        "RR73" => p.kind = MsgKind::Rr73,
        "RRR" => p.kind = MsgKind::Rrr,
        "73" => p.kind = MsgKind::Bye73,
        _ if grid_like(x) => {
            p.kind = MsgKind::Grid;
            p.grid = x.to_owned();
        }
        _ => {
            let r = x.len() > 1 && x.starts_with('R');
            let n = if r { &x[1..] } else { x };
            if n.len() >= 2 && (n.starts_with('+') || n.starts_with('-')) && digits(&n[1..]) {
                p.kind = if r { MsgKind::RReport } else { MsgKind::Report };
                p.report = n.parse().unwrap_or(0);
            }
        }
    }
    p
}

/// "{MYCALL} {MYGRID} {CALL} {GRID} {RST} {SNR} {SERIAL} {EXCH} {NAME} {QTH}"
/// filled in; unknown names stay as they are.
#[derive(Debug, Clone, Default)]
pub struct MacroVars {
    pub my_call: String,
    pub my_grid: String,
    pub call: String,
    pub grid: String,
    pub rst: String,
    pub snr: String,
    pub serial: String,
    pub exch: String,
    pub name: String,
    pub qth: String,
}

/// Fill the `{NAME}` fields of a macro.
pub fn expand_macro(text: &str, v: &MacroVars) -> String {
    let mut o = String::new();
    let mut rest = text;
    while let Some(i) = rest.find('{') {
        o.push_str(&rest[..i]);
        let tail = &rest[i..];
        let Some(e) = tail.find('}') else {
            o.push_str(tail);
            return o;
        };
        let key = tail[1..e].to_ascii_uppercase();
        let val = match key.as_str() {
            "MYCALL" => Some(&v.my_call),
            "MYGRID" => Some(&v.my_grid),
            "CALL" => Some(&v.call),
            "GRID" => Some(&v.grid),
            "RST" => Some(&v.rst),
            "SNR" => Some(&v.snr),
            "SERIAL" => Some(&v.serial),
            "EXCH" => Some(&v.exch),
            "NAME" => Some(&v.name),
            "QTH" => Some(&v.qth),
            _ => None,
        };
        match val {
            Some(x) => o.push_str(x),
            None => o.push_str(&tail[..=e]),
        }
        rest = &tail[e + 1..];
    }
    o.push_str(rest);
    o
}

#[cfg(test)]
mod tests;
