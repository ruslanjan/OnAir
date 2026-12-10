// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! plane-alert-db import (sdr-enthusiasts/plane-alert-db, the list that
//! planefence and plane-alert use): aircraft by ICAO address with operator,
//! type, tags and a category (military, government, police, historic ...).
//! It becomes one watchlist for each category, so the user switches the
//! alerts for each category. Port of core/src/watchlist/plane_alert.cpp.
//!
//! Header of the file (2026-11): `$ICAO,$Registration,$Operator,$Type,
//! $ICAO Type,#CMPG,$Tag 1,$#Tag 2,$#Tag 3,Category,$#Link`. The columns
//! are found by their names, so their order can change.

use super::{Kind, List};
use std::collections::BTreeMap;

/// One aircraft of the file.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PlaneAlertEntry {
    pub icao: u32,
    pub registration: String,
    pub operator: String,
    pub kind: String,
    pub icao_type: String,
    pub cmpg: String,
    pub category: String,
    pub tags: Vec<String>,
}

fn csv_row(l: &str) -> Vec<String> {
    let (mut v, mut cur, mut quoted) = (Vec::new(), String::new(), false);
    let mut it = l.chars().peekable();
    while let Some(c) = it.next() {
        match (quoted, c) {
            (true, '"') if it.peek() == Some(&'"') => {
                cur.push('"');
                it.next();
            }
            (true, '"') => quoted = false,
            (false, '"') => quoted = true,
            (false, ',') => v.push(std::mem::take(&mut cur)),
            _ => cur.push(c),
        }
    }
    v.push(cur);
    v
}

/// A column name without the `$` and `#` marks, in lower case.
fn col_name(s: &str) -> String {
    s.chars()
        .filter(|c| !matches!(c, '$' | '#' | '\r' | '\u{feff}'))
        .collect::<String>()
        .trim()
        .to_lowercase()
}

/// Read the file. An error when it has no ICAO column or no aircraft.
pub fn parse_plane_alert(csv: &str) -> Result<Vec<PlaneAlertEntry>, String> {
    let mut lines = csv.lines();
    let header = lines.next().ok_or("the file is empty")?;
    let col: BTreeMap<String, usize> = csv_row(header)
        .iter()
        .enumerate()
        .map(|(i, h)| (col_name(h), i))
        .collect();
    if !col.contains_key("icao") {
        return Err("no ICAO column: not a plane-alert-db file".into());
    }
    let mut out = Vec::new();
    for l in lines {
        if l.trim().is_empty() {
            continue;
        }
        let r = csv_row(l);
        let at = |name: &str| {
            col.get(name)
                .and_then(|&i| r.get(i))
                .map(|s| s.trim().to_string())
                .unwrap_or_default()
        };
        let hex = at("icao");
        let Some(icao) = (hex.len() == 6)
            .then(|| u32::from_str_radix(&hex, 16).ok())
            .flatten()
        else {
            continue;
        };
        out.push(PlaneAlertEntry {
            icao,
            registration: at("registration"),
            operator: at("operator"),
            kind: at("type"),
            icao_type: at("icao type"),
            cmpg: at("cmpg"),
            category: at("category"),
            tags: ["tag 1", "tag 2", "tag 3"]
                .iter()
                .map(|t| at(t))
                .filter(|t| !t.is_empty())
                .collect(),
        });
    }
    if out.is_empty() {
        return Err("no aircraft in the file".into());
    }
    Ok(out)
}

/// One aircraft list for each category, named "plane-alert: <category>",
/// with the ids "pa-<n>". The entries are 6-digit hex addresses in upper
/// case, sorted. The lists are off: the user switches on the categories.
pub fn plane_alert_lists(v: &[PlaneAlertEntry]) -> Vec<List> {
    let mut by_cat: BTreeMap<&str, Vec<String>> = BTreeMap::new();
    for p in v {
        let cat = if p.category.is_empty() {
            "Uncategorised"
        } else {
            p.category.as_str()
        };
        by_cat
            .entry(cat)
            .or_default()
            .push(format!("{:06X}", p.icao));
    }
    by_cat
        .into_iter()
        .enumerate()
        .map(|(n, (cat, mut values))| {
            values.sort();
            values.dedup();
            List {
                id: format!("pa-{}", n + 1),
                name: format!("plane-alert: {cat}"),
                kind: Kind::Aircraft,
                enabled: false,
                values,
                tol_hz: 0.0,
            }
        })
        .collect()
}

/// True for a list that [`plane_alert_lists`] made.
pub fn is_plane_alert_list(l: &List) -> bool {
    l.id.starts_with("pa-") && l.name.starts_with("plane-alert: ")
}

/// Put the lists of a new import in place of the old plane-alert lists.
/// A category that was on stays on. Returns the number of aircraft.
pub fn replace_plane_alert_lists(lists: &mut Vec<List>, new: Vec<List>) -> usize {
    let on: Vec<String> = lists
        .iter()
        .filter(|l| is_plane_alert_list(l) && l.enabled)
        .map(|l| l.name.clone())
        .collect();
    lists.retain(|l| !is_plane_alert_list(l));
    let n = new.iter().map(|l| l.values.len()).sum();
    lists.extend(new.into_iter().map(|mut l| {
        l.enabled = on.contains(&l.name);
        l
    }));
    n
}
