// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Contest helpers for the keyboard modes (RTTY, CW, PSK): the exchange of
//! the common contests, serial numbers, cut numbers, the received exchange
//! read from decoded text, the dupe check per band and mode, and Cabrillo
//! 3.0. Port of `core/src/ham/ham_contest.cpp`.

use crate::adif::civil;
use crate::band::{call_valid, grid_valid};

/// One field of a contest exchange.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ContestField {
    Rst,
    Serial,
    CqZone,
    ItuZone,
    /// A US state or Canadian province (optional in CQ WW RTTY).
    State,
    /// A state or province, or a serial from DX.
    StateOrSerial,
    Name,
    Class,
    Section,
    Time,
    Power,
    Grid,
}

impl ContestField {
    pub fn name(self) -> &'static str {
        use ContestField::*;
        match self {
            Rst => "RST",
            Serial => "Serial",
            CqZone => "CQ zone",
            ItuZone => "ITU zone",
            State => "State",
            StateOrSerial => "State / serial",
            Name => "Name",
            Class => "Class",
            Section => "Section",
            Time => "Time",
            Power => "Power",
            Grid => "Grid",
        }
    }
}

/// A contest.
#[derive(Debug, Clone, Copy)]
pub struct ContestDef {
    pub id: &'static str,
    pub name: &'static str,
    /// The Cabrillo CONTEST: tag.
    pub cabrillo: &'static str,
    /// The exchange in the order sent.
    pub fields: &'static [ContestField],
    /// CW: 599 as 5NN, zeros as T in numbers.
    pub cw_cut: bool,
}

use ContestField as F;

/// The contests.
pub const CONTESTS: &[ContestDef] = &[
    ContestDef {
        id: "cqww-rtty",
        name: "CQ WW RTTY",
        cabrillo: "CQ-WW-RTTY",
        fields: &[F::Rst, F::CqZone, F::State],
        cw_cut: false,
    },
    ContestDef {
        id: "cqwpx-rtty",
        name: "CQ WPX RTTY",
        cabrillo: "CQ-WPX-RTTY",
        fields: &[F::Rst, F::Serial],
        cw_cut: false,
    },
    ContestDef {
        id: "arrl-rtty",
        name: "ARRL RTTY Roundup",
        cabrillo: "ARRL-RTTY",
        fields: &[F::Rst, F::StateOrSerial],
        cw_cut: false,
    },
    ContestDef {
        id: "naqp-rtty",
        name: "NAQP RTTY",
        cabrillo: "NAQP-RTTY",
        fields: &[F::Name, F::State],
        cw_cut: false,
    },
    ContestDef {
        id: "bartg-rtty",
        name: "BARTG HF RTTY",
        cabrillo: "BARTG-RTTY",
        fields: &[F::Rst, F::Serial, F::Time],
        cw_cut: false,
    },
    ContestDef {
        id: "iaru-hf",
        name: "IARU HF Championship",
        cabrillo: "IARU-HF",
        fields: &[F::Rst, F::ItuZone],
        cw_cut: false,
    },
    ContestDef {
        id: "cqww-cw",
        name: "CQ WW DX CW",
        cabrillo: "CQ-WW-CW",
        fields: &[F::Rst, F::CqZone],
        cw_cut: true,
    },
    ContestDef {
        id: "cqwpx-cw",
        name: "CQ WPX CW",
        cabrillo: "CQ-WPX-CW",
        fields: &[F::Rst, F::Serial],
        cw_cut: true,
    },
    ContestDef {
        id: "arrl-fd",
        name: "ARRL Field Day",
        cabrillo: "ARRL-FD",
        fields: &[F::Class, F::Section],
        cw_cut: false,
    },
    ContestDef {
        id: "serial",
        name: "Generic serial",
        cabrillo: "",
        fields: &[F::Rst, F::Serial],
        cw_cut: false,
    },
];

pub fn contest_by_id(id: &str) -> Option<&'static ContestDef> {
    CONTESTS.iter().find(|d| d.id == id)
}

const STATES: &[&str] = &[
    "AL", "AK", "AZ", "AR", "CA", "CO", "CT", "DE", "FL", "GA", "HI", "ID", "IL", "IN", "IA", "KS",
    "KY", "LA", "ME", "MD", "MA", "MI", "MN", "MS", "MO", "MT", "NE", "NV", "NH", "NJ", "NM", "NY",
    "NC", "ND", "OH", "OK", "OR", "PA", "RI", "SC", "SD", "TN", "TX", "UT", "VT", "VA", "WA", "WV",
    "WI", "WY", "DC",
];
const PROVINCES: &[&str] = &[
    "NB", "NS", "QC", "ON", "MB", "SK", "AB", "BC", "NL", "NF", "LB", "NU", "YT", "PE", "NT",
];
const SECTIONS: &[&str] = &[
    "CT", "EMA", "ME", "NH", "RI", "VT", "WMA", "ENY", "NLI", "NNJ", "NNY", "SNJ", "WNY", "DE",
    "EPA", "MDC", "WPA", "AL", "GA", "KY", "NC", "NFL", "PR", "SC", "SFL", "TN", "VA", "VI", "WCF",
    "AR", "LA", "MS", "NM", "NTX", "OK", "STX", "WTX", "EB", "LAX", "ORG", "PAC", "SB", "SCV",
    "SDG", "SF", "SJV", "SV", "AK", "AZ", "EWA", "ID", "MT", "NV", "OR", "UT", "WWA", "WY", "MI",
    "OH", "WV", "IL", "IN", "WI", "CO", "IA", "KS", "MN", "MO", "ND", "NE", "SD", "AB", "BC", "GH",
    "MB", "NB", "NL", "NS", "ONE", "ONN", "ONS", "PE", "QC", "SK", "TER", "NT", "GTA", "MAR",
];
/// Words that are never a name or a field.
const NOISE: &[&str] = &[
    "DE", "TU", "TNX", "K", "KN", "BK", "R", "QSL", "UR", "NR", "NAME", "OP", "5NN", "599", "CFM",
    "QRZ", "CQ", "TEST", "AGN", "PSE", "ES", "AND", "IS", "MY", "HR", "HERE", "FER", "GL", "73",
    "EE", "SK",
];

/// The 50 states and DC.
pub fn is_us_state(s: &str) -> bool {
    STATES.contains(&s.to_ascii_uppercase().as_str())
}
pub fn is_ve_province(s: &str) -> bool {
    PROVINCES.contains(&s.to_ascii_uppercase().as_str())
}
pub fn is_arrl_section(s: &str) -> bool {
    SECTIONS.contains(&s.to_ascii_uppercase().as_str())
}

/// Cut numbers (CW): 0 -> T, 9 -> N; with `all` also 1 -> A, 5 -> E.
pub fn cut_numbers(s: &str, all: bool) -> String {
    s.chars()
        .map(|c| match c {
            '0' => 'T',
            '9' => 'N',
            '1' if all => 'A',
            '5' if all => 'E',
            c => c,
        })
        .collect()
}

/// The reverse of [`cut_numbers`] for a token that looks like a number.
pub fn uncut_numbers(s: &str) -> String {
    let s = s.to_ascii_uppercase();
    let digit = s.bytes().any(|c| c.is_ascii_digit());
    let only_cut = s
        .bytes()
        .all(|c| c.is_ascii_digit() || b"TONAE".contains(&c));
    if !only_cut || (!digit && s.len() < 2) {
        return s;
    }
    const WORDS: &[&str] = &[
        "TEN", "ONE", "NONE", "NO", "ON", "AN", "AT", "TO", "EAT", "NET", "TEA", "ANT", "TAN",
        "OAT", "NOT", "NOTE", "TONE", "NEAT", "NAE",
    ];
    if !digit && WORDS.contains(&s.as_str()) {
        return s;
    }
    s.chars()
        .map(|c| match c {
            'T' | 'O' => '0',
            'N' => '9',
            'A' => '1',
            'E' => '5',
            c => c,
        })
        .collect()
}

/// The user's station for the exchange.
#[derive(Debug, Clone, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct ContestStation {
    pub my_call: String,
    pub my_name: String,
    pub my_state: String,
    pub my_section: String,
    pub my_class: String,
    pub my_grid: String,
    pub cq_zone: u32,
    pub itu_zone: u32,
    pub power: String,
}

/// One side of the exchange, field by field.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ContestExchange(pub Vec<(ContestField, String)>);

impl ContestExchange {
    pub fn get(&self, f: ContestField) -> String {
        self.0
            .iter()
            .find(|p| p.0 == f)
            .map(|p| p.1.clone())
            .unwrap_or_default()
    }
}

/// Our exchange for the next QSO ("599 14"); each field twice when `twice`.
pub fn exchange_text(
    d: &ContestDef,
    s: &ContestStation,
    serial: u32,
    hhmm: &str,
    twice: bool,
) -> String {
    let mut parts = Vec::new();
    for &f in d.fields {
        let ser = format!("{:03}", serial.max(1));
        let mut t = match f {
            F::Rst => "599".to_owned(),
            F::Serial => ser,
            F::CqZone if s.cq_zone > 0 => format!("{:02}", s.cq_zone),
            F::ItuZone if s.itu_zone > 0 => format!("{:02}", s.itu_zone),
            F::CqZone | F::ItuZone => String::new(),
            F::State => s.my_state.to_ascii_uppercase(),
            F::StateOrSerial if !s.my_state.is_empty() => s.my_state.to_ascii_uppercase(),
            F::StateOrSerial => ser,
            F::Name => s.my_name.to_ascii_uppercase(),
            F::Class => s.my_class.to_ascii_uppercase(),
            F::Section => s.my_section.to_ascii_uppercase(),
            F::Time => hhmm.to_owned(),
            F::Power => s.power.to_ascii_uppercase(),
            F::Grid => s.my_grid.to_ascii_uppercase().chars().take(4).collect(),
        };
        if t.is_empty() {
            continue;
        }
        if d.cw_cut {
            t = if f == F::Rst {
                "5NN".into()
            } else {
                cut_numbers(&t, false)
            };
        }
        parts.push(t);
    }
    let one = parts.join(" ");
    if twice { format!("{one} {one}") } else { one }
}

/// The macros of a contest: (name, text).
pub fn contest_macros(
    d: &ContestDef,
    s: &ContestStation,
    call: &str,
    exch: &str,
) -> Vec<(&'static str, String)> {
    let me = s.my_call.to_ascii_uppercase();
    let dx = call.to_ascii_uppercase();
    if d.cw_cut {
        vec![
            ("CQ", format!("CQ TEST {me} {me} TEST")),
            ("Exchange", format!("{dx} {exch}")),
            ("TU", format!("TU {me} TEST")),
            ("My call", me.clone()),
            ("Again?", "AGN?".into()),
            ("Exch?", "NR?".into()),
        ]
    } else {
        vec![
            ("CQ", format!("CQ TEST {me} {me} CQ\n")),
            ("Exchange", format!("{dx} {exch} {dx}\n")),
            ("TU", format!("TU {me} TEST\n")),
            ("My call", format!("{me} {me}\n")),
            ("Again?", "AGN AGN?\n".into()),
            ("Exch?", "NR? NR?\n".into()),
        ]
    }
}

fn all_digits(s: &str) -> bool {
    !s.is_empty() && s.bytes().all(|c| c.is_ascii_digit())
}

fn as_num(s: &str) -> u32 {
    s.parse().unwrap_or(0)
}

/// The received exchange from decoded text that follows the other
/// station's call. Err names the missing field.
pub fn parse_exchange(d: &ContestDef, text: &str) -> Result<ContestExchange, String> {
    let up = text.to_ascii_uppercase();
    let mut w: Vec<String> = Vec::new();
    for t in up
        .split(|c: char| !(c.is_ascii_alphanumeric() || c == '/'))
        .filter(|t| !t.is_empty())
    {
        if call_valid(t) && !all_digits(t) {
            let b = t.as_bytes();
            if (1..b.len()).any(|i| b[i - 1].is_ascii_digit() && b[i].is_ascii_alphabetic()) {
                w.clear();
                continue;
            }
        }
        w.push(t.to_owned());
    }
    let mut out = ContestExchange::default();
    let mut p = 0;
    for &f in d.fields {
        let mut found = false;
        for (k, raw) in w.iter().enumerate().skip(p) {
            let num = if d.cw_cut || f == F::Rst {
                uncut_numbers(raw)
            } else {
                raw.clone()
            };
            let nb = num.as_bytes();
            let n = || as_num(&num);
            let val = match f {
                F::Rst
                    if nb.len() == 3
                        && all_digits(&num)
                        && (b'1'..=b'5').contains(&nb[0])
                        && nb[1] >= b'1'
                        && nb[2] >= b'1' =>
                {
                    num.clone()
                }
                F::Serial if all_digits(&num) && num.len() <= 5 && n() > 0 => n().to_string(),
                F::CqZone if all_digits(&num) && num.len() <= 2 && (1..=40).contains(&n()) => {
                    n().to_string()
                }
                F::ItuZone if all_digits(&num) && num.len() <= 2 && (1..=90).contains(&n()) => {
                    n().to_string()
                }
                F::State if is_us_state(raw) || is_ve_province(raw) => raw.clone(),
                F::StateOrSerial if is_us_state(raw) || is_ve_province(raw) => raw.clone(),
                F::StateOrSerial if all_digits(&num) && num.len() <= 5 && n() > 0 => {
                    n().to_string()
                }
                F::Name
                    if (2..=12).contains(&raw.len())
                        && raw.bytes().all(|c| c.is_ascii_alphabetic())
                        && !NOISE.contains(&raw.as_str())
                        && !is_us_state(raw) =>
                {
                    raw.clone()
                }
                F::Class
                    if (2..=3).contains(&raw.len())
                        && raw.as_bytes()[0].is_ascii_digit()
                        && b"ABCDEF".contains(raw.as_bytes().last().unwrap_or(&0)) =>
                {
                    raw.clone()
                }
                F::Section if is_arrl_section(raw) => raw.clone(),
                F::Time
                    if raw.len() == 4
                        && all_digits(raw)
                        && as_num(&raw[..2]) < 24
                        && as_num(&raw[2..]) < 60 =>
                {
                    raw.clone()
                }
                F::Power if raw == "KW" => raw.clone(),
                F::Power if all_digits(&num) && num.len() <= 6 && n() > 0 => num.clone(),
                F::Grid if grid_valid(raw) => raw[..4].to_owned(),
                _ => String::new(),
            };
            if !val.is_empty() {
                out.0.push((f, val));
                p = k + 1;
                found = true;
                break;
            }
        }
        if !found {
            if f == F::State && d.id == "cqww-rtty" {
                continue;
            }
            return Err(format!("no {} in the text", f.name()));
        }
    }
    Ok(out)
}

/// One QSO of a contest.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ContestQso {
    pub call: String,
    /// "20m".
    pub band: String,
    /// "RY" "CW" "PH" "DG" (Cabrillo).
    pub mode: String,
    pub freq_hz: f64,
    pub utc: f64,
    pub sent: String,
    pub rcvd: String,
}

/// The log of a contest.
#[derive(Debug, Clone)]
pub struct ContestLog {
    pub def: &'static ContestDef,
    q: Vec<ContestQso>,
}

impl ContestLog {
    pub fn new(def: &'static ContestDef) -> Self {
        ContestLog { def, q: Vec::new() }
    }
    pub fn next_serial(&self) -> u32 {
        self.q.len() as u32 + 1
    }
    /// Worked before on this band and mode.
    pub fn dupe(&self, call: &str, band: &str, mode: &str) -> bool {
        let c = call.to_ascii_uppercase();
        self.q
            .iter()
            .any(|q| q.call.to_ascii_uppercase() == c && q.band == band && q.mode == mode)
    }
    pub fn add(&mut self, q: ContestQso) {
        self.q.push(q);
    }
    pub fn qsos(&self) -> &[ContestQso] {
        &self.q
    }

    /// "QSO: 14080 RY 2026-10-22 1200 LY1ABC        599 15     W1AW          599 05 MA".
    pub fn cabrillo_line(&self, q: &ContestQso, my_call: &str) -> String {
        let (y, mo, d, h, mi, _) = civil(q.utc);
        let s = format!(
            "QSO: {:5} {} {y:04}-{mo:02}-{d:02} {h:02}{mi:02} {:<13} {:<10} {:<13} {}",
            (q.freq_hz / 1000.0 + 0.5) as i64,
            q.mode,
            my_call.to_ascii_uppercase(),
            q.sent,
            q.call.to_ascii_uppercase(),
            q.rcvd
        );
        s.trim_end().to_owned()
    }

    /// The whole Cabrillo file.
    pub fn cabrillo(&self, s: &ContestStation) -> String {
        let mut o = format!(
            "START-OF-LOG: 3.0\nCREATED-BY: OnAir\nCONTEST: {}\nCALLSIGN: {}\n",
            self.def.cabrillo,
            s.my_call.to_ascii_uppercase()
        );
        if !s.my_grid.is_empty() {
            o.push_str(&format!(
                "GRID-LOCATOR: {}\n",
                s.my_grid.to_ascii_uppercase()
            ));
        }
        for q in &self.q {
            o.push_str(&self.cabrillo_line(q, &s.my_call));
            o.push('\n');
        }
        o.push_str("END-OF-LOG:\n");
        o
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn c(id: &str) -> &'static ContestDef {
        contest_by_id(id).unwrap()
    }

    #[test]
    fn cut() {
        assert_eq!(cut_numbers("599", false), "5NN");
        assert_eq!(cut_numbers("001", false), "TT1");
        assert_eq!(cut_numbers("150", true), "AET");
        assert_eq!(uncut_numbers("5NN"), "599");
        assert_eq!(uncut_numbers("TT1"), "001");
        assert_eq!(uncut_numbers("ONE"), "ONE");
        assert_eq!(uncut_numbers("NAME"), "NAME");
    }

    #[test]
    fn exchanges() {
        let s = ContestStation {
            my_call: "LY1ABC".into(),
            cq_zone: 15,
            itu_zone: 29,
            my_name: "Kris".into(),
            my_class: "1D".into(),
            my_section: "DX".into(),
            ..Default::default()
        };
        let ww = c("cqww-rtty");
        assert_eq!(exchange_text(ww, &s, 1, "", false), "599 15");
        assert_eq!(
            exchange_text(c("cqwpx-rtty"), &s, 7, "", true),
            "599 007 599 007"
        );
        assert_eq!(exchange_text(c("cqww-cw"), &s, 1, "", false), "5NN 15");
        assert_eq!(exchange_text(c("cqwpx-cw"), &s, 102, "", false), "5NN 1T2");
        assert_eq!(exchange_text(c("arrl-rtty"), &s, 3, "", false), "599 003");
        assert_eq!(
            exchange_text(c("bartg-rtty"), &s, 3, "1234", false),
            "599 003 1234"
        );

        let x = parse_exchange(ww, "LY1ABC DE W1AW 599 05 MA 599 05 MA").unwrap();
        assert!(x.get(F::CqZone) == "5" && x.get(F::State) == "MA");
        let x = parse_exchange(ww, "LY1ABC DL1XYZ 599 14 599 14").unwrap();
        assert!(x.get(F::CqZone) == "14" && x.get(F::State).is_empty());
        assert!(
            parse_exchange(ww, "LY1ABC DL1XYZ 599")
                .unwrap_err()
                .contains("zone")
        );
        let x = parse_exchange(c("cqww-cw"), "TU 5NN 14").unwrap();
        assert!(x.get(F::Rst) == "599" && x.get(F::CqZone) == "14");
        assert_eq!(
            parse_exchange(c("cqwpx-cw"), "5NN 1T2")
                .unwrap()
                .get(F::Serial),
            "102"
        );
        assert_eq!(
            parse_exchange(c("arrl-rtty"), "K1ABC 599 ON ON")
                .unwrap()
                .get(F::StateOrSerial),
            "ON"
        );
        let x = parse_exchange(c("naqp-rtty"), "W9XYZ DE K1ABC BOB MA BOB MA").unwrap();
        assert!(x.get(F::Name) == "BOB" && x.get(F::State) == "MA");
        let x = parse_exchange(c("arrl-fd"), "K1ABC 2A EMA").unwrap();
        assert!(x.get(F::Class) == "2A" && x.get(F::Section) == "EMA");
        assert_eq!(
            parse_exchange(c("iaru-hf"), "599 28")
                .unwrap()
                .get(F::ItuZone),
            "28"
        );
        assert!(parse_exchange(c("iaru-hf"), "599 95").is_err());
        for d in CONTESTS {
            let _ = parse_exchange(d, "\u{0101}\u{0102} 9999999999999 5NN T ;;; 0000");
        }

        let mut log = ContestLog::new(ww);
        let q = ContestQso {
            call: "W1AW".into(),
            band: "20m".into(),
            mode: "RY".into(),
            freq_hz: 14_080_000.0,
            utc: 1_792_670_400.0,
            sent: "599 15".into(),
            rcvd: "599 05 MA".into(),
        };
        assert!(!log.dupe("W1AW", "20m", "RY"));
        log.add(q.clone());
        assert!(
            log.dupe("w1aw", "20m", "RY")
                && !log.dupe("W1AW", "40m", "RY")
                && log.next_serial() == 2
        );
        assert_eq!(
            log.cabrillo_line(&q, "LY1ABC"),
            "QSO: 14080 RY 2026-10-22 1200 LY1ABC        599 15     W1AW          599 05 MA"
        );
        let cab = log.cabrillo(&s);
        assert!(cab.contains("CONTEST: CQ-WW-RTTY") && cab.contains("END-OF-LOG:"));
        let m = contest_macros(ww, &s, "W1AW", &exchange_text(ww, &s, 2, "", true));
        assert_eq!(m.len(), 6);
        assert_eq!(m[1].1, "W1AW 599 15 599 15 W1AW\n");
    }
}
