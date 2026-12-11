// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Queries on the day files: a page of matches ([`query`]) or every match,
//! one at a time, with no limit ([`for_each_match`], for exports of all the
//! history).

use super::files::for_each_line;
use super::*;

/// Visit the day files that can hold a match of `q`, in the order of the
/// query, and give `f` the matches of each, sorted by time. `f` returns
/// false to stop. Returns (files read, damaged lines).
fn each_file(dir: &Path, q: &Query, mut f: impl FnMut(Vec<Record>) -> bool) -> (usize, u64) {
    let idx: IndexFile = std::fs::read(dir.join("index.json"))
        .ok()
        .and_then(|b| serde_json::from_slice(&b).ok())
        .unwrap_or_default();
    let mut files = day_files(dir);
    // whole days outside the time range are not read
    files.retain(|(day, _)| {
        let start = day * DAY_MS;
        (q.since == 0 || start + DAY_MS > q.since) && (q.until == 0 || start <= q.until)
    });
    if !q.oldest_first {
        files.reverse();
    }
    let m = Matcher::new(q);
    let (mut read, mut damaged) = (0, 0);
    for (day, path) in files {
        // the index says the mode is not in this file (only when the index
        // agrees with the file's size)
        if !q.mode.is_empty()
            && let Some(info) = idx.days.get(&util::day_name(day))
            && std::fs::metadata(&path).map(|md| md.len()).ok() == Some(info.bytes)
            && !info.modes.contains_key(&q.mode)
        {
            continue;
        }
        read += 1;
        let mut hits: Vec<Record> = Vec::new();
        for_each_line(&path, |line| {
            if !m.line_may_match(line) {
                // still count damage: a line that is not JSON at all
                if line.first() != Some(&b'{') {
                    damaged += 1;
                }
                return;
            }
            match serde_json::from_slice::<Record>(line) {
                Ok(r) => {
                    if m.matches(&r) {
                        hits.push(r);
                    }
                }
                Err(_) => damaged += 1,
            }
        });
        // records inside a file are in arrival order; sort by time
        hits.sort_by_key(|r| r.t);
        if !q.oldest_first {
            hits.reverse();
        }
        if !f(hits) {
            break;
        }
    }
    (read, damaged)
}

/// Run a query on the files of a history folder. It reads the files only
/// (the index too, when it agrees with the files), so it may run on any
/// thread while the store thread appends.
pub fn query(dir: &Path, q: &Query) -> Page {
    let mut page = Page::default();
    let limit = q.limit.max(1);
    let (read, damaged) = each_file(dir, q, |hits| {
        for r in hits {
            if page.total >= q.offset && page.records.len() < limit {
                page.records.push(r);
            }
            page.total += 1;
        }
        true
    });
    page.files_read = read;
    page.damaged = damaged;
    page
}

/// Give `f` every record that matches `q` (its text, mode, time range,
/// session; `limit` and `offset` are not used), in the order of the query,
/// holding one day file in memory at a time. `f` returns an error to stop;
/// the first error is returned. Ok: the count of records given.
pub fn for_each_match<E>(
    dir: &Path,
    q: &Query,
    mut f: impl FnMut(&Record) -> Result<(), E>,
) -> Result<u64, E> {
    let mut n = 0u64;
    let mut err = None;
    each_file(dir, q, |hits| {
        for r in &hits {
            if let Err(e) = f(r) {
                err = Some(e);
                return false;
            }
            n += 1;
        }
        true
    });
    err.map_or(Ok(n), Err)
}
