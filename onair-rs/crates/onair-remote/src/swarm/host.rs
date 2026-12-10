// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! What a node offers to paired peers ([`SwarmHost`]), the one function that
//! runs a request after the whitelist ([`run_command`]), and the three
//! cooperative jobs over any way of sending a request to a node.

use super::pool::{Mem, MemMergeStats, MergeResult, MessageMerger, TrackBoard, merge_memories};
use super::scan::{Hit, MergedHit, Slice, merge_hits, split_range};
use super::session::*;
use super::{Cap, parse_double};
use std::collections::BTreeMap;

/// The node as paired peers see it. A host never gives the messages of other
/// nodes (no relaying).
pub trait SwarmHost: Send + Sync {
    /// One line, like the announce text.
    fn node_info(&self) -> String;
    /// One line.
    fn status(&self) -> String;
    fn start(&self) -> Result<(), String>;
    fn stop(&self) -> Result<(), String>;
    fn set_frequency_hz(&self, hz: f64) -> Result<(), String>;
    fn set_mode(&self, mode_name: &str) -> Result<(), String>;
    fn set_gain_db(&self, _db: f64) -> Result<(), String> {
        Err("not supported on this node".into())
    }
    fn set_sample_rate_hz(&self, _hz: f64) -> Result<(), String> {
        Err("not supported on this node".into())
    }
    /// Scan `[lo, hi)` in steps and return (frequency, level) of what was found.
    fn scan_slice(&self, _lo: f64, _hi: f64, _step: f64) -> Result<Vec<(f64, f64)>, String> {
        Err("this node cannot scan yet".into())
    }
    /// The node's own decoded messages after `since` (at most `max`), oldest first.
    fn messages_since(&self, _since: u64, _max: usize) -> Vec<SeqMsg> {
        Vec::new()
    }
    /// The newest sequence number (a peer that sees it drop knows of a restart).
    fn latest_seq(&self) -> u64 {
        0
    }
    /// The node's own aircraft and vessel positions of the last minutes.
    fn tracks(&self) -> Vec<TrackRow> {
        Vec::new()
    }
    fn memories(&self) -> Vec<Mem> {
        Vec::new()
    }
    /// Merge memories into the node's own; returns how many changed.
    fn apply_memories(&self, _m: &[Mem]) -> usize {
        0
    }
}

fn one_line(s: &str) -> String {
    let mut o = String::new();
    for c in s.chars() {
        if o.len() + c.len_utf8() > 200 {
            break;
        }
        o.push(if (c as u32) < 0x20 || c == '\u{7f}' {
            ' '
        } else {
            c
        });
    }
    o
}

fn fail(m: &str) -> String {
    format!("ERR {}", one_line(m))
}

fn done(r: Result<(), String>) -> String {
    match r {
        Ok(()) => "OK".into(),
        Err(e) => fail(&e),
    }
}

/// One number argument inside a range.
fn one_arg(c: &Command, lo: f64, hi: f64) -> Option<f64> {
    if c.args.len() != 1 {
        return None;
    }
    parse_double(&c.args[0]).filter(|a| *a >= lo && *a <= hi)
}

fn slice_ok(a: f64, b: f64, step: f64) -> bool {
    a >= 0.0 && b > a && b <= 1e12 && step > 0.0 && (b - a) / step <= 100_000.0
}

/// Run one request against a host. Every transport uses this function.
pub fn run_command(h: &dyn SwarmHost, req: &str) -> String {
    let Ok(c) = parse_command(req) else {
        return "ERR bad request".into();
    };
    if !command_allowed(&c.name) {
        return "ERR not allowed".into();
    }
    match c.name.as_str() {
        "status" => format!("OK {}", one_line(&h.status())),
        "nodeinfo" => format!("OK {}", one_line(&h.node_info())),
        "start" => done(h.start()),
        "stop" => done(h.stop()),
        "set_frequency" => match one_arg(&c, 0.0, 1e12) {
            Some(a) => done(h.set_frequency_hz(a)),
            None => fail("need one frequency in Hz"),
        },
        "set_mode" => {
            let m = c.args.join(" ");
            if m.is_empty() {
                fail("need a mode name")
            } else {
                done(h.set_mode(&m))
            }
        }
        "set_gain" => match one_arg(&c, 0.0, 200.0) {
            Some(a) => done(h.set_gain_db(a)),
            None => fail("need one gain in dB"),
        },
        "set_rate" => match one_arg(&c, 0.0, 1e10) {
            Some(a) => done(h.set_sample_rate_hz(a)),
            None => fail("need one rate in Hz"),
        },
        "scan_slice" => {
            let v: Vec<f64> = c.args.iter().filter_map(|a| parse_double(a)).collect();
            if c.args.len() != 3 || v.len() != 3 || !slice_ok(v[0], v[1], v[2]) {
                return fail("need lo hi step in Hz");
            }
            match h.scan_slice(v[0], v[1], v[2]) {
                Ok(hits) => format!("OK\n{}", serialize_hits(&hits)),
                Err(e) => fail(&e),
            }
        }
        "scan_slices" => {
            let Some(step) = one_arg(&c, f64::MIN_POSITIVE, f64::MAX) else {
                return fail("need the step in Hz");
            };
            let mut all = Vec::new();
            let mut slices = 0;
            for l in c.body.split('\n').filter(|l| !l.is_empty()) {
                slices += 1;
                if slices > 200 {
                    return fail("too many slices");
                }
                let f: Vec<&str> = l.split('\t').collect();
                let ab = if f.len() == 2 {
                    parse_double(f[0]).zip(parse_double(f[1]))
                } else {
                    None
                };
                let Some((a, b)) = ab.filter(|(a, b)| slice_ok(*a, *b, step)) else {
                    return fail("bad slice");
                };
                match h.scan_slice(a, b, step) {
                    Ok(hits) => all.extend(hits),
                    Err(e) => return fail(&e),
                }
            }
            if slices == 0 {
                return fail("no slices");
            }
            format!("OK\n{}", serialize_hits(&all))
        }
        "results" => {
            let since = match c.args.as_slice() {
                [] => Some(0),
                [a] => parse_u64(a),
                _ => None,
            };
            match since {
                Some(s) => format!(
                    "OK {}\n{}",
                    h.latest_seq(),
                    serialize_msgs(&h.messages_since(s, 200))
                ),
                None => fail("need an optional sequence number"),
            }
        }
        "tracks" => format!("OK\n{}", serialize_tracks(&h.tracks())),
        "mem_get" => format!("OK\n{}", serialize_mems(&h.memories())),
        "mem_put" => format!("OK {}", h.apply_memories(&parse_mems(&c.body, 10_000))),
        _ => "ERR not allowed".into(),
    }
}

/// Sends a request to a node and gives its reply; None when it did not answer.
pub type Requester<'a> = &'a dyn Fn(&str, &str) -> Option<String>;

fn body_of(reply: &str) -> &str {
    reply.split_once('\n').map(|x| x.1).unwrap_or("")
}

fn short(reply: &str) -> String {
    reply.chars().take(80).collect()
}

/// Pooled results: pull what the node decoded after `since` into the merger
/// (tagged with `node_id`). Returns how many were new.
pub fn pull_results(
    rq: Requester<'_>,
    node_id: &str,
    since: &mut u64,
    into: &mut MessageMerger,
    now_ms: i64,
) -> Result<usize, String> {
    let reply = rq(node_id, &format!("results {since}")).ok_or("no answer")?;
    let head = reply.strip_prefix("OK ").ok_or_else(|| short(&reply))?;
    let latest = parse_u64(head.split('\n').next().unwrap_or("")).ok_or("bad reply")?;
    if latest < *since {
        // The node restarted: start again from its beginning the next time.
        *since = 0;
        return Ok(0);
    }
    let mut added = 0;
    let mut top = *since;
    for m in parse_msgs(body_of(&reply), node_id, 500) {
        top = top.max(m.seq);
        if into.add(&m.m, now_ms) == MergeResult::New {
            added += 1;
        }
    }
    *since = top;
    Ok(added)
}

/// Combined map: pull the node's own tracks into the board. Returns how many
/// were accepted.
pub fn pull_tracks(
    rq: Requester<'_>,
    node_id: &str,
    into: &mut TrackBoard,
    now_ms: i64,
) -> Result<usize, String> {
    let reply = rq(node_id, "tracks").ok_or("no answer")?;
    if !reply.starts_with("OK") {
        return Err(short(&reply));
    }
    Ok(parse_tracks(body_of(&reply), 2000)
        .iter()
        .filter(|t| into.update(&t.kind, &t.id, t.lat, t.lon, node_id, t.time_ms, now_ms))
        .count())
}

/// The result of a coordinated scan.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ScanOutcome {
    pub hits: Vec<MergedHit>,
    pub slices: Vec<Slice>,
    pub uncovered: Vec<(f64, f64)>,
    /// The nodes that could not scan; their slices are in `uncovered`.
    pub failed: Vec<String>,
}

/// Split `[lo, hi)` across the nodes, send each node its slices in one
/// request, and merge the hits. No node is asked twice.
pub fn coordinate_scan(
    rq: Requester<'_>,
    lo: f64,
    hi: f64,
    step: f64,
    caps: &[Cap],
    tol: f64,
) -> Result<ScanOutcome, String> {
    let sr = split_range(lo, hi, caps, step)?;
    let mut out = ScanOutcome {
        slices: sr.slices.clone(),
        uncovered: sr.uncovered,
        ..Default::default()
    };
    let mut per_node: BTreeMap<&str, Vec<&Slice>> = BTreeMap::new();
    for s in &sr.slices {
        per_node.entry(&s.id).or_default().push(s);
    }
    let mut hits = Vec::new();
    for (id, slices) in per_node {
        let mut body = format!("scan_slices {step:.0}\n");
        for s in slices.iter().take(200) {
            body.push_str(&format!("{:.0}\t{:.0}\n", s.lo_hz, s.hi_hz));
        }
        match rq(id, &body).filter(|r| r.starts_with("OK")) {
            None => {
                out.failed.push(id.to_string());
                out.uncovered
                    .extend(slices.iter().map(|s| (s.lo_hz, s.hi_hz)));
            }
            Some(reply) => {
                for (f, level) in parse_hits(body_of(&reply), 5000) {
                    // A node cannot report outside the slices it was given.
                    if slices
                        .iter()
                        .any(|s| f >= s.lo_hz - tol && f < s.hi_hz + tol)
                    {
                        hits.push(Hit {
                            freq_hz: f,
                            level,
                            node_id: id.to_string(),
                        });
                    }
                }
            }
        }
    }
    out.hits = merge_hits(&hits, tol);
    out.uncovered
        .sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    Ok(out)
}

/// Memory sync with one of the user's own nodes: fetch its memories, merge
/// them into `local` (last write wins) and send the merged list back.
pub fn sync_memories(
    rq: Requester<'_>,
    node_id: &str,
    local: &mut Vec<Mem>,
) -> Result<MemMergeStats, String> {
    let reply = rq(node_id, "mem_get").ok_or("no answer")?;
    if !reply.starts_with("OK") {
        return Err(short(&reply));
    }
    let stats = merge_memories(local, &parse_mems(body_of(&reply), 10_000));
    let body = serialize_mems(local);
    if body.matches('\n').count() != local.len() {
        return Err("too many memories to send in one go".into());
    }
    if !rq(node_id, &format!("mem_put\n{body}")).is_some_and(|r| r.starts_with("OK")) {
        return Err("the node did not accept the memories".into());
    }
    Ok(stats)
}
