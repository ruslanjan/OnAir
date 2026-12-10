// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Contest mode over the logbook (`ContestSession` of
//! `core/src/ham/ham_ops.cpp`): the QSOs of a contest are the log entries
//! with its CONTEST_ID. The sent exchange and the serial number, the dupe
//! check, the dupe sheet, a claimed score and the Cabrillo file with its
//! header. The contests, the exchange texts and the Cabrillo lines are those
//! of the module above.

use super::*;
use crate::adif::LogQso;
use crate::band::{band_order, base_call};
use std::collections::{BTreeMap, BTreeSet};

mod score;

pub use score::{Score, score, wpx_prefix};

/// The Cabrillo mode of an ADIF mode: CW, PH, RY, FM or DG.
pub fn cabrillo_mode(adif_mode: &str) -> &'static str {
    match adif_mode.to_ascii_uppercase().as_str() {
        "CW" => "CW",
        "RTTY" => "RY",
        "FM" => "FM",
        "SSB" | "USB" | "LSB" | "AM" => "PH",
        _ => "DG",
    }
}

/// The CONTEST_ID of a contest: its Cabrillo name ("DX" for the generic serial).
pub fn contest_id_of(d: &ContestDef) -> &'static str {
    if d.cabrillo.is_empty() {
        "DX"
    } else {
        d.cabrillo
    }
}

/// The Cabrillo header lines that the operator fills in.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct CabrilloHeader {
    pub category: String,
    pub location: String,
    pub operators: String,
    pub name: String,
    pub club: String,
    pub soapbox: String,
}

impl Default for CabrilloHeader {
    fn default() -> Self {
        CabrilloHeader {
            category: "SINGLE-OP ALL LOW".into(),
            location: String::new(),
            operators: String::new(),
            name: String::new(),
            club: String::new(),
            soapbox: String::new(),
        }
    }
}

/// Contest mode: on or off, the contest, my exchange and the next serial.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct ContestSession {
    /// Every QSO logged gets the contest id and the sent exchange.
    pub on: bool,
    /// The id of the contest in [`CONTESTS`].
    pub def_id: String,
    pub station: ContestStation,
    pub next_serial: u32,
    pub header: CabrilloHeader,
}

impl Default for ContestSession {
    fn default() -> Self {
        ContestSession {
            on: false,
            def_id: "serial".into(),
            station: ContestStation::default(),
            next_serial: 1,
            header: CabrilloHeader::default(),
        }
    }
}

impl ContestSession {
    /// The contest (the generic serial one when the id is not known).
    pub fn def(&self) -> &'static ContestDef {
        contest_by_id(&self.def_id).unwrap_or(&CONTESTS[CONTESTS.len() - 1])
    }

    pub fn contest_id(&self) -> &'static str {
        contest_id_of(self.def())
    }

    /// The exchange of the next QSO ("599 007").
    pub fn sent(&self, hhmm: &str) -> String {
        exchange_text(self.def(), &self.station, self.next_serial, hhmm, false)
    }

    /// The log entries of this contest.
    pub fn qsos<'a>(&self, log: &'a [LogQso]) -> Vec<&'a LogQso> {
        let id = self.contest_id();
        log.iter()
            .filter(|q| q.contest_id.eq_ignore_ascii_case(id))
            .collect()
    }

    /// The QSOs of this contest as a [`ContestLog`].
    pub fn contest_log(&self, log: &[LogQso]) -> ContestLog {
        let mut cl = ContestLog::new(self.def());
        for q in self.qsos(log) {
            let join = |a: &str, b: &str| format!("{a} {b}").trim().to_owned();
            cl.add(ContestQso {
                call: q.call.clone(),
                band: if q.band.is_empty() {
                    crate::band::band_name_for(q.freq_hz).into()
                } else {
                    q.band.clone()
                },
                mode: cabrillo_mode(&q.mode).into(),
                freq_hz: q.freq_hz,
                utc: q.start_utc,
                sent: join(&q.rst_sent, &q.stx),
                rcvd: join(&q.rst_rcvd, &q.srx),
            });
        }
        cl
    }

    /// Worked before in this contest on this band and mode class.
    pub fn dupe(&self, log: &[LogQso], call: &str, band: &str, adif_mode: &str) -> bool {
        let bc = base_call(call);
        let mo = cabrillo_mode(adif_mode);
        self.qsos(log)
            .iter()
            .any(|q| base_call(&q.call) == bc && q.band == band && cabrillo_mode(&q.mode) == mo)
    }

    /// The dupe sheet: the calls worked per band, the bands in order.
    pub fn sheet(&self, log: &[LogQso]) -> Vec<(String, Vec<String>)> {
        let mut m: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
        for q in self.qsos(log) {
            m.entry(q.band.clone())
                .or_default()
                .insert(base_call(&q.call));
        }
        let mut v: Vec<(String, Vec<String>)> = m
            .into_iter()
            .map(|(b, c)| (b, c.into_iter().collect()))
            .collect();
        v.sort_by_key(|(b, _)| band_order(b));
        v
    }

    /// The serials go on from the highest sent in the log.
    pub fn resume(&mut self, log: &[LogQso]) {
        let hi = self
            .qsos(log)
            .iter()
            .flat_map(|q| {
                q.stx
                    .split_whitespace()
                    .map(|w| w.parse::<u32>().unwrap_or(0))
                    .collect::<Vec<_>>()
            })
            .max()
            .unwrap_or(0);
        self.next_serial = hi + 1;
    }

    /// Put the contest into a QSO about to be logged (when contest mode is
    /// on and the QSO has no contest yet): the id, the sent exchange, and
    /// the serial counts up. `rcvd` is the received exchange, if known.
    pub fn apply(&mut self, q: &mut LogQso, rcvd: &str, hhmm: &str) {
        if !self.on || !q.contest_id.is_empty() {
            return;
        }
        let d = self.def();
        let sent = self.sent(hhmm);
        let rst_first = d.fields.first() == Some(&ContestField::Rst);
        let split = |s: &str| -> (String, String) {
            let w: Vec<&str> = s.split_whitespace().collect();
            if rst_first && !w.is_empty() {
                (w[0].to_owned(), w[1..].join(" "))
            } else {
                (String::new(), w.join(" "))
            }
        };
        let (rs, stx) = split(&sent);
        let (rr, srx) = split(rcvd);
        if !rs.is_empty() {
            q.rst_sent = rs;
        }
        if !rr.is_empty() {
            q.rst_rcvd = rr;
        }
        q.stx = stx;
        if !srx.is_empty() {
            q.srx = srx;
        }
        q.contest_id = self.contest_id().into();
        self.next_serial += 1;
    }

    /// The Cabrillo 3.0 file of the contest, with the header lines.
    pub fn cabrillo(&self, log: &[LogQso]) -> String {
        let body = self
            .contest_log(log)
            .cabrillo(&self.station)
            .replace("CONTEST: \n", &format!("CONTEST: {}\n", self.contest_id()));
        let h = &self.header;
        let mut extra = String::new();
        for (k, v) in [
            ("CATEGORY", h.category.trim().to_ascii_uppercase()),
            ("LOCATION", h.location.trim().to_ascii_uppercase()),
            ("NAME", h.name.trim().to_owned()),
            ("CLUB", h.club.trim().to_owned()),
            ("OPERATORS", h.operators.trim().to_ascii_uppercase()),
            ("SOAPBOX", h.soapbox.trim().to_owned()),
        ] {
            if !v.is_empty() {
                extra.push_str(&format!("{k}: {v}\n"));
            }
        }
        match body
            .find("\nCALLSIGN:")
            .and_then(|i| body[i + 1..].find('\n').map(|j| i + 2 + j))
        {
            Some(at) => format!("{}{extra}{}", &body[..at], &body[at..]),
            None => body,
        }
    }
}

#[cfg(test)]
mod tests;
