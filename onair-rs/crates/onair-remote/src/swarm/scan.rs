// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Coordinated scanning: split a range across the nodes and merge the hits.

use super::{add_node, printable};
use std::collections::HashSet;

/// What a node can scan.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Cap {
    pub id: String,
    /// Tunable range.
    pub min_hz: f64,
    pub max_hz: f64,
    /// Instantaneous bandwidth.
    pub bw_hz: f64,
    /// 0..100.
    pub load: i32,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Slice {
    pub id: String,
    pub lo_hz: f64,
    pub hi_hz: f64,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct SplitResult {
    /// Sorted by `lo_hz`; adjacent slices of one node are merged.
    pub slices: Vec<Slice>,
    /// Parts that no node can tune.
    pub uncovered: Vec<(f64, f64)>,
}

/// Walk `[lo, hi)` in chunks of each node's bandwidth. The next chunk goes to
/// the node with the least work for its capacity (bandwidth scaled by the free
/// load), and only to a node that can tune there.
pub fn split_range(lo: f64, hi: f64, caps: &[Cap], step: f64) -> Result<SplitResult, &'static str> {
    if !lo.is_finite()
        || !hi.is_finite()
        || !step.is_finite()
        || lo < 0.0
        || hi <= lo
        || hi > 1e12
        || step <= 0.0
    {
        return Err("bad range or step");
    }
    if caps.is_empty() || caps.len() > 64 {
        return Err("need 1..64 nodes");
    }
    let mut ids = HashSet::new();
    for c in caps {
        let ok = !c.id.is_empty()
            && ids.insert(c.id.as_str())
            && c.min_hz.is_finite()
            && c.max_hz.is_finite()
            && c.bw_hz.is_finite()
            && c.min_hz >= 0.0
            && c.max_hz > c.min_hz
            && c.bw_hz > 0.0
            && (0..=100).contains(&c.load);
        if !ok {
            return Err("bad node capability");
        }
    }
    let mut cs = caps.to_vec();
    cs.sort_by(|a, b| a.id.cmp(&b.id));
    let mut assigned = vec![0.0f64; cs.len()];
    let mut out = SplitResult::default();
    let mut cursor = lo;
    let mut guard = 0;
    while cursor < hi && guard < 200_000 {
        guard += 1;
        let mut best: Option<(usize, f64)> = None;
        for (i, c) in cs.iter().enumerate() {
            if c.min_hz > cursor || c.max_hz <= cursor {
                continue;
            }
            let w = c.bw_hz * (101.0 - c.load as f64) / 101.0;
            let score = assigned[i] / w;
            if best.is_none_or(|(_, s)| score < s) {
                best = Some((i, score));
            }
        }
        let Some((b, _)) = best else {
            let next = cs
                .iter()
                .map(|c| c.min_hz)
                .filter(|m| *m > cursor && *m < hi)
                .fold(hi, f64::min);
            out.uncovered.push((cursor, next));
            cursor = next;
            continue;
        };
        let chunk = ((cs[b].bw_hz / step).floor() * step).max(step);
        let end = (cursor + chunk).min(hi).min(cs[b].max_hz);
        if end.partial_cmp(&cursor) != Some(std::cmp::Ordering::Greater) {
            return Err("no progress");
        }
        match out.slices.last_mut() {
            Some(last) if last.id == cs[b].id && last.hi_hz == cursor => last.hi_hz = end,
            _ => out.slices.push(Slice {
                id: cs[b].id.clone(),
                lo_hz: cursor,
                hi_hz: end,
            }),
        }
        assigned[b] += end - cursor;
        cursor = end;
    }
    if cursor < hi {
        return Err("range needs too many slices");
    }
    Ok(out)
}

/// A signal that a node found.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Hit {
    pub freq_hz: f64,
    pub level: f64,
    pub node_id: String,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct MergedHit {
    pub freq_hz: f64,
    pub level: f64,
    pub nodes: Vec<String>,
}

/// Hits within `tol` Hz of the hit before are one; the strongest gives the
/// frequency and the level.
pub fn merge_hits(hits: &[Hit], tol: f64) -> Vec<MergedHit> {
    let mut v: Vec<&Hit> = hits
        .iter()
        .filter(|h| {
            h.freq_hz.is_finite()
                && h.level.is_finite()
                && h.freq_hz > 0.0
                && printable(&h.node_id, 32, false)
        })
        .collect();
    v.sort_by(|a, b| a.freq_hz.total_cmp(&b.freq_hz));
    let tol = if tol.is_finite() && tol >= 0.0 {
        tol
    } else {
        0.0
    };
    let mut out: Vec<MergedHit> = Vec::new();
    let mut last_f = 0.0;
    for h in v {
        match out.last_mut() {
            Some(m) if h.freq_hz - last_f <= tol => {
                if h.level > m.level {
                    m.level = h.level;
                    m.freq_hz = h.freq_hz;
                }
                add_node(&mut m.nodes, &h.node_id);
            }
            _ => out.push(MergedHit {
                freq_hz: h.freq_hz,
                level: h.level,
                nodes: vec![h.node_id.clone()],
            }),
        }
        last_f = h.freq_hz;
    }
    out
}
