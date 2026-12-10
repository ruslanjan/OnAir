// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LoRa mesh census (port of `dect2/mesh/mesh_census.h`): from the frames
//! that this receiver decoded, the nodes of the mesh (first and last heard,
//! role, the fewest hops, packets, airtime) and the network as a whole:
//! active nodes, roles, the hop histogram, the airtime per hour as a share
//! of the channel and the busiest hours. Each copy of a packet costs
//! airtime; a packet is counted once (by sender and packet id).
//! Airtime: Semtech AN1200.13. Node ids and roles are what the nodes
//! broadcast to everyone; no position is kept. Pure logic, no clock.

use std::collections::{BTreeMap, BTreeSet};

/// LoRa time on air, seconds. `cr` is 5 .. 8 for 4/5 .. 4/8.
pub fn lora_airtime(sf: u32, bw_hz: f64, cr: u32, payload_bytes: usize, preamble: u32) -> f64 {
    if !(5..=12).contains(&sf) || bw_hz <= 0.0 {
        return 0.0;
    }
    let tsym = f64::from(1u32 << sf) / bw_hz;
    // low data rate optimisation: on when a symbol is longer than 16 ms
    let de = if tsym > 0.016 { 1.0 } else { 0.0 };
    let c = f64::from(cr.clamp(5, 8) - 4);
    let num = 8.0 * payload_bytes as f64 - 4.0 * f64::from(sf) + 28.0 + 16.0;
    let n_pay = 8.0 + ((num / (4.0 * (f64::from(sf) - 2.0 * de))).ceil() * (c + 4.0)).max(0.0);
    (f64::from(preamble) + 4.25) * tsym + n_pay * tsym
}

#[derive(Debug, Clone, PartialEq)]
pub struct MeshCensusFrame {
    pub t: f64,
    pub from: String,
    pub kind: String,
    /// The role, when this frame carries the node information; else "".
    pub role: String,
    /// 0 = not known.
    pub packet_id: u32,
    /// Hops used; `None` when the frame does not say.
    pub hops: Option<u32>,
    pub sf: u32,
    pub bw_hz: f64,
    pub cr: u32,
    pub payload_bytes: usize,
    pub preamble: u32,
    pub crc_ok: bool,
}

impl Default for MeshCensusFrame {
    fn default() -> Self {
        MeshCensusFrame {
            t: 0.0,
            from: String::new(),
            kind: String::new(),
            role: String::new(),
            packet_id: 0,
            hops: None,
            sf: 11,
            bw_hz: 250_000.0,
            cr: 5,
            payload_bytes: 0,
            preamble: 16,
            crc_ok: true,
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct MeshCensusNode {
    pub id: String,
    pub role: String,
    pub first: f64,
    pub last: f64,
    pub packets: u32,
    pub copies: u32,
    pub min_hops: Option<u32>,
    pub airtime_sec: f64,
}

/// The most nodes kept (the oldest is dropped).
const MAX_NODES: usize = 5000;

pub struct MeshCensus {
    /// Meshtastic slows its own traffic from about 25 % channel use.
    pub busy_pct: f64,
    nodes: BTreeMap<String, MeshCensusNode>,
    seen: BTreeSet<(String, u32)>,
    routers_seen: BTreeSet<String>,
    air: BTreeMap<i64, f64>,
    hour_of_day: [u64; 24],
    hop_hist: [u64; 8],
    types: BTreeMap<String, u64>,
    packets: u64,
    total_air: f64,
    last_busy_check: f64,
    busy: bool,
}

impl Default for MeshCensus {
    fn default() -> Self {
        MeshCensus {
            busy_pct: 25.0,
            nodes: BTreeMap::new(),
            seen: BTreeSet::new(),
            routers_seen: BTreeSet::new(),
            air: BTreeMap::new(),
            hour_of_day: [0; 24],
            hop_hist: [0; 8],
            types: BTreeMap::new(),
            packets: 0,
            total_air: 0.0,
            last_busy_check: f64::NEG_INFINITY,
            busy: false,
        }
    }
}

impl MeshCensus {
    pub fn is_router(role: &str) -> bool {
        let u = role.to_ascii_uppercase();
        u.contains("ROUTER") || u.contains("REPEATER")
    }

    /// One received copy. Findings ("mesh_busy", "mesh_router") go to `out`
    /// as (kind, text).
    pub fn add(&mut self, f: &MeshCensusFrame, out: &mut Vec<(&'static str, String)>) {
        let air = lora_airtime(f.sf, f.bw_hz, f.cr, f.payload_bytes, f.preamble);
        let slot = (f.t / 3600.0).floor() as i64;
        *self.air.entry(slot).or_default() += air;
        self.air.retain(|s, _| *s >= slot - 48);
        self.total_air += air;
        if !f.crc_ok || f.from.is_empty() {
            return;
        }
        if !self.nodes.contains_key(&f.from) && self.nodes.len() >= MAX_NODES {
            let old = self.nodes.values().min_by(|a, b| a.last.total_cmp(&b.last)).map(|n| n.id.clone());
            if let Some(id) = old {
                self.nodes.remove(&id);
            }
        }
        let n = self.nodes.entry(f.from.clone()).or_insert_with(|| MeshCensusNode {
            id: f.from.clone(),
            first: f.t,
            ..Default::default()
        });
        n.last = n.last.max(f.t);
        n.copies += 1;
        n.airtime_sec += air;
        if !f.role.is_empty() && n.role != f.role {
            n.role = f.role.clone();
            if Self::is_router(&f.role) && self.routers_seen.insert(f.from.clone()) {
                let role = f.role.to_ascii_lowercase().replace('_', " ");
                out.push(("mesh_router", format!("New mesh {role} heard: {}", f.from)));
            }
        }
        if let Some(h) = f.hops
            && n.min_hops.is_none_or(|m| h < m)
        {
            n.min_hops = Some(h);
        }
        if self.seen.len() > 20_000 {
            self.seen.clear();
        }
        let fresh = f.packet_id == 0 || self.seen.insert((f.from.clone(), f.packet_id));
        if !fresh {
            return;
        }
        n.packets += 1;
        self.packets += 1;
        self.hour_of_day[slot.rem_euclid(24) as usize] += 1;
        if let Some(h) = f.hops
            && h < 8
        {
            self.hop_hist[h as usize] += 1;
        }
        if !f.kind.is_empty() && (self.types.len() < 200 || self.types.contains_key(&f.kind)) {
            *self.types.entry(f.kind.clone()).or_default() += 1;
        }
        if f.t - self.last_busy_check >= 300.0 {
            self.last_busy_check = f.t;
            let u = self.utilisation(f.t);
            if u < self.busy_pct * 0.8 {
                // quiet again (a little below the line, so that a channel at the line is not reported again and again)
                self.busy = false;
            }
            if u >= self.busy_pct && !self.busy {
                self.busy = true;
                out.push((
                    "mesh_busy",
                    format!("Mesh channel busy: {u:.0} % airtime in the last hour ({} nodes)", self.active_nodes(f.t, 3600.0)),
                ));
            }
        }
    }

    /// Channel use in the hour before `now`, percent.
    pub fn utilisation(&self, now: f64) -> f64 {
        let cur = (now / 3600.0).floor() as i64;
        // the part of the current hour, plus the previous hour weighted by what is left
        let frac = (now - cur as f64 * 3600.0) / 3600.0;
        let s = self.air.get(&cur).copied().unwrap_or(0.0) + self.air.get(&(cur - 1)).copied().unwrap_or(0.0) * (1.0 - frac);
        s / 3600.0 * 100.0
    }

    pub fn active_nodes(&self, now: f64, within_sec: f64) -> usize {
        self.nodes.values().filter(|n| now - n.last <= within_sec).count()
    }

    pub fn roles(&self) -> BTreeMap<String, usize> {
        let mut m = BTreeMap::new();
        for n in self.nodes.values() {
            *m.entry(if n.role.is_empty() { "unknown".to_string() } else { n.role.clone() }).or_default() += 1;
        }
        m
    }

    pub fn hops(&self) -> &[u64; 8] {
        &self.hop_hist
    }

    /// The busiest hours of the day (UTC), most packets first.
    pub fn busiest_hours(&self, n: usize) -> Vec<(usize, u64)> {
        let mut v: Vec<(usize, u64)> = self.hour_of_day.iter().copied().enumerate().filter(|x| x.1 > 0).collect();
        v.sort_by_key(|x| std::cmp::Reverse(x.1));
        v.truncate(n);
        v
    }

    /// The nodes, most airtime first.
    pub fn nodes(&self) -> Vec<MeshCensusNode> {
        let mut v: Vec<MeshCensusNode> = self.nodes.values().cloned().collect();
        v.sort_by(|a, b| b.airtime_sec.total_cmp(&a.airtime_sec));
        v
    }

    pub fn types(&self) -> &BTreeMap<String, u64> {
        &self.types
    }
    pub fn packets(&self) -> u64 {
        self.packets
    }
    pub fn total_airtime(&self) -> f64 {
        self.total_air
    }
}
