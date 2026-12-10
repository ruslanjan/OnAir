// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Portable activations: Parks on the Air (POTA), Summits on the Air
//! (SOTA), WWFF and IOTA. The ADIF reference fields (MY_SIG, MY_SIG_INFO,
//! MY_POTA_REF ...), the count against the minimum of the program, the POTA
//! file name and the SOTA CSV. Port of the activation part of
//! `core/src/ham/ham_logtools.cpp`. Local files only: nothing is sent.

use crate::adif::{LogQso, adif_date, adif_time, mode_class};
use crate::band::{band_name_for, base_call};
use std::collections::{BTreeMap, HashSet};

/// An activation program.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum Program {
    #[default]
    None,
    Pota,
    Sota,
    Wwff,
    Iota,
}

impl Program {
    pub const ALL: [Program; 5] = [
        Program::None,
        Program::Pota,
        Program::Sota,
        Program::Wwff,
        Program::Iota,
    ];

    /// "POTA" ...; "" for none.
    pub fn name(self) -> &'static str {
        match self {
            Program::None => "",
            Program::Pota => "POTA",
            Program::Sota => "SOTA",
            Program::Wwff => "WWFF",
            Program::Iota => "IOTA",
        }
    }

    pub fn from_name(s: &str) -> Program {
        Program::ALL
            .into_iter()
            .find(|p| *p != Program::None && p.name().eq_ignore_ascii_case(s.trim()))
            .unwrap_or_default()
    }

    /// The ADIF field of my own reference.
    pub fn my_ref_field(self) -> &'static str {
        match self {
            Program::Pota => "MY_POTA_REF",
            Program::Sota => "MY_SOTA_REF",
            Program::Wwff => "MY_WWFF_REF",
            Program::Iota => "MY_IOTA",
            Program::None => "",
        }
    }

    /// The ADIF field of the other station's reference.
    pub fn ref_field(self) -> &'static str {
        match self {
            Program::Pota => "POTA_REF",
            Program::Sota => "SOTA_REF",
            Program::Wwff => "WWFF_REF",
            Program::Iota => "IOTA",
            Program::None => "",
        }
    }

    /// The QSOs of one day that make an activation (0: no minimum).
    pub fn needed(self) -> usize {
        match self {
            Program::Pota => 10,
            Program::Sota => 4,
            Program::Wwff => 44,
            _ => 0,
        }
    }

    /// An example reference, for the hint of the text field.
    pub fn example(self) -> &'static str {
        match self {
            Program::Pota => "US-0001,US-0002",
            Program::Sota => "W7W/LC-001",
            Program::Wwff => "ONFF-0001",
            Program::Iota => "EU-005",
            Program::None => "",
        }
    }
}

/// Upper case, spaces removed.
pub fn ref_normal(r: &str) -> String {
    r.chars()
        .filter(|c| !c.is_whitespace())
        .map(|c| c.to_ascii_uppercase())
        .collect()
}

fn alnum(s: &str) -> bool {
    !s.is_empty() && s.bytes().all(|c| c.is_ascii_alphanumeric())
}

fn digits(s: &str, lo: usize, hi: usize) -> bool {
    (lo..=hi).contains(&s.len()) && s.bytes().all(|c| c.is_ascii_digit())
}

/// POTA "US-0001", SOTA "W7W/LC-001", WWFF "ONFF-0001", IOTA "EU-005".
pub fn ref_valid(p: Program, r: &str) -> bool {
    let r = ref_normal(r);
    let Some(dash) = r.rfind('-').filter(|d| *d > 0) else {
        return false;
    };
    let (a, n) = (&r[..dash], &r[dash + 1..]);
    match p {
        Program::Pota => alnum(a) && a.len() <= 4 && digits(n, 4, 5),
        Program::Wwff => {
            alnum(a) && (3..=5).contains(&a.len()) && a.contains("FF") && digits(n, 4, 4)
        }
        Program::Iota => ["AF", "AN", "AS", "EU", "NA", "OC", "SA"].contains(&a) && digits(n, 3, 3),
        Program::Sota => match a.split_once('/') {
            Some((x, y)) => alnum(x) && alnum(y) && y.len() == 2 && digits(n, 3, 3),
            None => false,
        },
        Program::None => false,
    }
}

/// Read "US-0001, US-0002" into normal references.
pub fn parse_refs(text: &str) -> Vec<String> {
    text.split(',')
        .map(ref_normal)
        .filter(|r| !r.is_empty())
        .collect()
}

/// A running activation.
#[derive(Debug, Clone, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct Activation {
    pub prog: Program,
    /// More than one: a two-fer (POTA counts the QSOs for every park).
    pub refs: Vec<String>,
    pub start_utc: f64,
}

impl Activation {
    pub fn active(&self) -> bool {
        self.prog != Program::None && !self.refs.is_empty()
    }
}

/// Put my reference into a QSO: MY_SIG, MY_SIG_INFO and MY_POTA_REF ...
pub fn apply_activation(q: &mut LogQso, a: &Activation) {
    if !a.active() {
        return;
    }
    let refs = a
        .refs
        .iter()
        .map(|r| ref_normal(r))
        .filter(|r| !r.is_empty())
        .collect::<Vec<_>>()
        .join(",");
    if refs.is_empty() {
        return;
    }
    q.extra.insert(a.prog.my_ref_field().into(), refs.clone());
    if a.prog != Program::Iota {
        q.extra.insert("MY_SIG".into(), a.prog.name().into());
        q.extra.insert("MY_SIG_INFO".into(), refs);
    }
}

/// Put the other station's reference into a QSO (hunting a spot): SIG, SIG_INFO and POTA_REF ...
pub fn apply_hunted(q: &mut LogQso, p: Program, r: &str) {
    let r = ref_normal(r);
    if p == Program::None || r.is_empty() {
        return;
    }
    q.extra.insert(p.ref_field().into(), r.clone());
    if p != Program::Iota {
        q.extra.insert("SIG".into(), p.name().into());
        q.extra.insert("SIG_INFO".into(), r);
    }
}

/// The QSO carries my reference `r` ("US-0001@US-CA" counts as "US-0001").
pub fn carries(q: &LogQso, p: Program, r: &str) -> bool {
    let want = ref_normal(r);
    q.extra.get(p.my_ref_field()).is_some_and(|v| {
        v.split(',')
            .any(|t| ref_normal(t.split('@').next().unwrap_or("")) == want)
    })
}

fn day_of(utc: f64) -> String {
    adif_date(utc)
}

/// The count of an activation on one UTC day.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Progress {
    pub qsos: usize,
    pub needed: usize,
    pub done: bool,
    pub per_band: BTreeMap<String, usize>,
}

/// POTA: distinct call, band and mode on the UTC day of `now`, 10 needed.
/// SOTA: distinct calls since the start on that day, 4 needed. WWFF:
/// distinct call, band and mode, 44 for the award. IOTA: no minimum.
pub fn progress(log: &[LogQso], a: &Activation, now: f64) -> Progress {
    let mut pr = Progress::default();
    if !a.active() {
        return pr;
    }
    pr.needed = a.prog.needed();
    let day = day_of(now);
    let mut seen = HashSet::new();
    for q in log {
        if !carries(q, a.prog, &a.refs[0]) || day_of(q.start_utc) != day {
            continue;
        }
        if a.prog == Program::Sota && a.start_utc > 0.0 && q.start_utc < a.start_utc {
            continue;
        }
        let band = if q.band.is_empty() {
            band_name_for(q.freq_hz).to_owned()
        } else {
            q.band.clone()
        };
        let key = if a.prog == Program::Sota {
            base_call(&q.call)
        } else {
            format!(
                "{}|{band}|{}",
                base_call(&q.call),
                q.mode.to_ascii_uppercase()
            )
        };
        if seen.insert(key) {
            pr.qsos += 1;
            *pr.per_band.entry(band).or_default() += 1;
        }
    }
    pr.done = pr.qsos >= pr.needed;
    pr
}

/// "K1ABC@K-0001-20261112.adi" ('/' becomes '_').
pub fn pota_file_name(my_call: &str, r: &str, utc: f64) -> String {
    format!(
        "{}@{}-{}.adi",
        my_call.to_ascii_uppercase().replace('/', "_"),
        ref_normal(r),
        adif_date(utc)
    )
}

/// The indices of the QSOs of one reference on the UTC day of `utc`.
pub fn activation_qsos(log: &[LogQso], p: Program, r: &str, utc: f64) -> Vec<usize> {
    let day = day_of(utc);
    (0..log.len())
        .filter(|&i| carries(&log[i], p, r) && day_of(log[i].start_utc) == day)
        .collect()
}

/// SOTA CSV v2: "V2,K1ABC/P,W7W/LC-001,12/11/26,1205,14.074MHz,FT8,W9XYZ,,".
pub fn sota_csv(log: &[LogQso], summit: &str, my_call: &str, from_utc: f64) -> String {
    let mut o = String::new();
    for q in log {
        if !carries(q, Program::Sota, summit) || q.start_utc < from_utc {
            continue;
        }
        let (d, t) = (adif_date(q.start_utc), adif_time(q.start_utc));
        let f = if q.freq_hz > 0.0 {
            format!("{}MHz", (q.freq_hz / 100.0).round() / 1e4)
        } else {
            String::new()
        };
        let mode = if mode_class(&q.mode) == "PHONE" {
            if q.mode.eq_ignore_ascii_case("FM") {
                "FM".to_owned()
            } else {
                "SSB".to_owned()
            }
        } else {
            q.mode.to_ascii_uppercase()
        };
        let mine = if q.my_call.is_empty() {
            my_call
        } else {
            &q.my_call
        };
        let theirs = q.extra.get("SOTA_REF").cloned().unwrap_or_default();
        o.push_str(&format!(
            "V2,{},{},{}/{}/{},{},{f},{mode},{},{theirs},\n",
            mine.to_ascii_uppercase(),
            ref_normal(summit),
            &d[6..8],
            &d[4..6],
            &d[2..4],
            &t[..4],
            q.call.to_ascii_uppercase()
        ));
    }
    o
}

#[cfg(test)]
mod tests;
