// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! QSL confirmations merged from a downloaded ADIF file (LoTW, eQSL, a
//! card list) and the QSL counts. Port of `mergeConfirmations` and
//! `qslSummary` of `core/src/ham/ham_logtools.cpp`. The file is read from
//! the disk only: nothing is sent.

use super::Logbook;
use crate::adif::{LogQso, mode_class, read_records, to_qso};
use crate::band::{band_name_for, base_call};

/// Where a confirmation comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QslSource {
    Lotw,
    Eqsl,
    Card,
}

impl QslSource {
    pub const ALL: [QslSource; 3] = [QslSource::Lotw, QslSource::Eqsl, QslSource::Card];
    pub fn name(self) -> &'static str {
        match self {
            QslSource::Lotw => "LoTW",
            QslSource::Eqsl => "eQSL",
            QslSource::Card => "QSL cards",
        }
    }
}

/// The result of a merge.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct MergeResult {
    pub matched: usize,
    pub newly_confirmed: usize,
    pub unmatched: usize,
}

fn band_of(q: &LogQso) -> String {
    if q.band.is_empty() {
        band_name_for(q.freq_hz).to_owned()
    } else {
        q.band.clone()
    }
}

fn yes(v: Option<&String>) -> bool {
    v.is_some_and(|v| matches!(v.to_ascii_uppercase().as_str(), "Y" | "V"))
}

/// Each record of the file is matched to the QSO with the same base call,
/// band and mode class that started nearest to it, at most 30 minutes
/// away. That QSO gets the confirmation and the fields that the service
/// knows and the log does not (DXCC, zones, state, grid, county).
pub fn merge_confirmations(log: &mut Logbook, text: &str, src: QslSource) -> MergeResult {
    let mut r = MergeResult::default();
    for f in read_records(text) {
        let d = to_qso(&f);
        if d.call.is_empty() || d.start_utc <= 0.0 {
            r.unmatched += 1;
            continue;
        }
        let (band, cls, bc) = (band_of(&d), mode_class(&d.mode), base_call(&d.call));
        let best = log
            .qsos()
            .iter()
            .filter(|q| base_call(&q.call) == bc)
            .filter(|q| band.is_empty() || band_of(q).is_empty() || band_of(q) == band)
            .filter(|q| cls.is_empty() || mode_class(&q.mode) == cls)
            .map(|q| ((q.start_utc - d.start_utc).abs(), q))
            .filter(|(dt, _)| *dt <= 1800.0)
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, q)| q.clone());
        let Some(mut q) = best else {
            r.unmatched += 1;
            continue;
        };
        r.matched += 1;
        let was = q.confirmed();
        let mut changed = false;
        match src {
            QslSource::Lotw => {
                if (yes(f.get("QSL_RCVD")) || yes(f.get("LOTW_QSL_RCVD"))) && !q.lotw_rcvd {
                    q.lotw_rcvd = true;
                    changed = true;
                }
            }
            QslSource::Eqsl => {
                if q.extra.get("EQSL_QSL_RCVD").map(String::as_str) != Some("Y") {
                    q.extra.insert("EQSL_QSL_RCVD".into(), "Y".into());
                    changed = true;
                }
            }
            QslSource::Card => {
                if !q.qsl_rcvd {
                    q.qsl_rcvd = true;
                    changed = true;
                }
            }
        }
        let newly = !was && q.confirmed();
        let mut fill = |a: &mut u32, b: u32| {
            if *a == 0 && b != 0 {
                *a = b;
                changed = true;
            }
        };
        fill(&mut q.dxcc, d.dxcc);
        fill(&mut q.cqz, d.cqz);
        fill(&mut q.ituz, d.ituz);
        if q.state.is_empty() && !d.state.is_empty() {
            q.state = d.state.clone();
            changed = true;
        }
        if !d.grid.is_empty()
            && (q.grid.is_empty() || (q.grid.len() < d.grid.len() && d.grid.starts_with(&q.grid)))
        {
            q.grid = d.grid.clone();
            changed = true;
        }
        if let Some(c) = d
            .extra
            .get("CNTY")
            .filter(|_| !q.extra.contains_key("CNTY"))
        {
            q.extra.insert("CNTY".into(), c.clone());
            changed = true;
        }
        if changed {
            log.update(&q);
        }
        if newly {
            r.newly_confirmed += 1;
        }
    }
    r
}

/// The QSL counts of a log.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct QslSummary {
    pub qsos: usize,
    pub sent: usize,
    pub rcvd: usize,
    pub lotw: usize,
    pub eqsl: usize,
    pub confirmed: usize,
    /// QSL sent, nothing received.
    pub pending: usize,
}

pub fn qsl_summary(log: &[LogQso]) -> QslSummary {
    let mut s = QslSummary::default();
    for q in log {
        s.qsos += 1;
        s.sent += usize::from(q.qsl_sent);
        s.rcvd += usize::from(q.qsl_rcvd);
        s.lotw += usize::from(q.lotw_rcvd);
        s.eqsl += usize::from(q.extra.get("EQSL_QSL_RCVD").is_some_and(|v| v == "Y"));
        s.confirmed += usize::from(q.confirmed());
        s.pending += usize::from(q.qsl_sent && !q.confirmed());
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn merge() {
        let mut lb = Logbook::new();
        let t = crate::adif::adif_utc("20261112", "1205");
        lb.add(LogQso {
            call: "W9XYZ".into(),
            band: "20m".into(),
            mode: "FT8".into(),
            start_utc: t,
            grid: "EN".into(),
            ..Default::default()
        });
        lb.add(LogQso {
            call: "G4ABC".into(),
            band: "40m".into(),
            mode: "CW".into(),
            start_utc: t,
            qsl_sent: true,
            ..Default::default()
        });
        let file = "x<EOH>\
            <CALL:9>W9XYZ/P <BAND:3>20m <MODE:4>MFSK <QSO_DATE:8>20261112 <TIME_ON:4>1210 <QSL_RCVD:1>Y <GRIDSQUARE:6>EN37AB <CQZ:1>4 <EOR>\
            <CALL:5>G4ABC <BAND:3>20m <MODE:2>CW <QSO_DATE:8>20261112 <TIME_ON:4>1205 <QSL_RCVD:1>Y <EOR>\
            <CALL:5>K1ABC <EOR>";
        let r = merge_confirmations(&mut lb, file, QslSource::Lotw);
        assert_eq!(
            r,
            MergeResult {
                matched: 1,
                newly_confirmed: 1,
                unmatched: 2
            }
        );
        let q = &lb.qsos()[0];
        assert!(q.lotw_rcvd);
        assert_eq!((q.grid.as_str(), q.cqz), ("EN37AB", 4));
        let s = qsl_summary(lb.qsos());
        assert_eq!((s.qsos, s.lotw, s.confirmed, s.pending), (2, 1, 1, 1));
        // a second merge confirms nothing new
        let r = merge_confirmations(&mut lb, file, QslSource::Lotw);
        assert_eq!(r.newly_confirmed, 0);
    }
}
