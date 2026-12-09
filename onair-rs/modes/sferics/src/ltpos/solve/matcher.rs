// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Matcher {
    pub fn new(o: MatchOpts, pm: PropModel, so: SolveOpts) -> Matcher {
        Matcher {
            o,
            pm,
            so,
            pend: VecDeque::new(),
            st: MatchStats::default(),
        }
    }
    pub fn stats(&self) -> &MatchStats {
        &self.st
    }
    pub fn pending(&self) -> usize {
        self.pend.len()
    }
    pub fn add(&mut self, d: Det) {
        let i = self.pend.partition_point(|x| x.t_ns <= d.t_ns);
        self.pend.insert(i, d);
        while self.pend.len() > self.o.max_pending.max(1) {
            self.pend.pop_front();
            self.st.unmatched += 1;
        }
    }

    /// Solves every detection older than now - hold; returns the strikes found.
    pub fn process(&mut self, now_ns: i64) -> Vec<Strike> {
        let mut out = Vec::new();
        let hold = (self.o.hold_s * 1e9) as i64;
        let vmin = C * 0.98;
        while let Some(&seed) = self.pend.front() {
            if seed.t_ns >= now_ns.saturating_sub(hold) {
                break;
            }
            let mut cand: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
            for j in 1..self.pend.len() {
                let d = &self.pend[j];
                let base = geodesic_m(seed.lat, seed.lon, d.lat, d.lon).0 / vmin * 1e9;
                let win = base
                    + self.o.slack_ns
                    + 5.0 * seed.sigma_ns.hypot(d.sigma_ns)
                    + 3.0 * seed.amb_ns.max(d.amb_ns);
                let dt = d.t_ns.saturating_sub(seed.t_ns) as f64;
                if dt > 0.1e9 + 10.0 * seed.sigma_ns {
                    break;
                }
                if d.station == seed.station || dt.abs() > win {
                    continue;
                }
                if seed.width_us > 0.0
                    && d.width_us > 0.0
                    && (seed.width_us.max(d.width_us) / seed.width_us.min(d.width_us)) as f64
                        > self.o.max_width_ratio
                {
                    continue;
                }
                cand.entry(d.station).or_default().push(j);
            }
            for v in cand.values_mut() {
                v.sort_by_key(|&a| self.pend[a].t_ns.saturating_sub(seed.t_ns).unsigned_abs());
            }
            let mut pick: BTreeMap<u32, usize> = cand.keys().map(|&k| (k, 0)).collect();
            self.st.groups += 1;
            let mut solved = false;
            for attempt in 0..8 {
                let mut idx = vec![0usize];
                for (k, &p) in &pick {
                    idx.push(cand[k][p]);
                }
                let mut fine: Vec<usize> =
                    idx.iter().copied().filter(|&k| self.pend[k].fine).collect();
                let mut again = true;
                while again && fine.len() > 2 {
                    again = false;
                    let mut bad = vec![0; fine.len()];
                    for a in 0..fine.len() {
                        for b in a + 1..fine.len() {
                            let (x, y) = (&self.pend[fine[a]], &self.pend[fine[b]]);
                            if x.group != y.group {
                                continue;
                            }
                            let lim = geodesic_m(x.lat, x.lon, y.lat, y.lon).0 / vmin * 1e9
                                + self.o.slack_ns
                                + 5.0 * x.sigma_ns.hypot(y.sigma_ns)
                                + 3.0 * x.amb_ns.max(y.amb_ns);
                            if (x.t_ns.saturating_sub(y.t_ns) as f64).abs() > lim {
                                bad[a] += 1;
                                bad[b] += 1;
                            }
                        }
                    }
                    let mut w = 0;
                    for a in 1..fine.len() {
                        if bad[a] > bad[w] || (bad[a] == bad[w] && fine[a] != 0 && fine[w] == 0) {
                            w = a;
                        }
                    }
                    if bad[w] > 0 && fine[w] != 0 {
                        fine.remove(w);
                        again = true;
                    }
                }
                if (fine.len() as i32) < self.o.min_stations.clamp(3, 64) {
                    if attempt == 0 {
                        if idx.len() >= 3 {
                            self.st.coarse_only += 1;
                        } else {
                            self.st.too_few += 1;
                        }
                    }
                    break;
                }
                let ob: Vec<Obs> = fine
                    .iter()
                    .map(|&k| {
                        let d = &self.pend[k];
                        Obs {
                            station: d.station,
                            lat: d.lat,
                            lon: d.lon,
                            t_s: d.t_ns.saturating_sub(seed.t_ns) as f64 * 1e-9,
                            sigma_s: d.sigma_ns.max(1.0) * 1e-9,
                            group: d.group,
                            amb_s: d.amb_ns * 1e-9,
                        }
                    })
                    .collect();
                let mut so = self.so;
                so.allow_three = self.o.min_stations <= 3;
                let fx = solve_tdoa(&ob, &self.pm, &so);
                if fx.ok {
                    solved = true;
                    let mut sk = Strike {
                        time_ns: seed.t_ns.saturating_add((fx.t0_s * 1e9).round() as i64),
                        ..Default::default()
                    };
                    let dropped: BTreeSet<u32> = fx.dropped.iter().copied().collect();
                    let mut used = Vec::new();
                    let mut g0 = false;
                    for &q in &fine {
                        let d = &self.pend[q];
                        if dropped.contains(&d.station) {
                            continue;
                        }
                        sk.stations.push(d.station);
                        used.push(q);
                        if d.group == 0 {
                            g0 = true;
                        }
                    }
                    sk.utc = g0;
                    for &k in &idx {
                        let d = &self.pend[k];
                        if d.fine {
                            continue;
                        }
                        let tt =
                            propagation_s(&self.pm, geodesic_m(fx.lat, fx.lon, d.lat, d.lon).0)
                                * 1e9;
                        if (d.t_ns.saturating_sub(sk.time_ns) as f64 - tt).abs()
                            <= 5.0 * d.sigma_ns + self.o.slack_ns
                        {
                            sk.also_heard.push(d.station);
                            used.push(k);
                        }
                    }
                    sk.fix = fx;
                    used.sort_unstable();
                    used.dedup();
                    let seed_used = used.first() == Some(&0);
                    for &q in used.iter().rev() {
                        self.pend.remove(q);
                    }
                    if !seed_used {
                        self.pend.pop_front();
                    }
                    out.push(sk);
                    self.st.fixes += 1;
                    break;
                }
                let mut worst_st = None;
                let mut wz = -1.0;
                for (q, o) in ob.iter().enumerate() {
                    if fx.residual_s.len() != ob.len() || !fx.residual_s[q].is_finite() {
                        continue;
                    }
                    let z = (fx.residual_s[q] / o.sigma_s).abs();
                    if z > wz
                        && let (Some(&p), Some(c)) = (pick.get(&o.station), cand.get(&o.station))
                        && p + 1 < c.len()
                    {
                        wz = z;
                        worst_st = Some(o.station);
                    }
                }
                let Some(ws) = worst_st else {
                    self.st.rejected += 1;
                    break;
                };
                if let Some(p) = pick.get_mut(&ws) {
                    *p += 1;
                }
                if attempt == 7 {
                    self.st.rejected += 1;
                }
            }
            if !solved {
                self.pend.pop_front();
                self.st.unmatched += 1;
            }
        }
        out
    }
}

/// Great-circle (sphere 6371 km) distance, km, and the initial bearing, degrees 0..360.
pub fn great_circle(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> (f64, f64) {
    let (p1, p2, dl) = (lat1 * DEG, lat2 * DEG, (lon2 - lon1) * DEG);
    let a = ((p2 - p1) / 2.0).sin().powi(2) + p1.cos() * p2.cos() * (dl / 2.0).sin().powi(2);
    let d = 2.0 * 6371.0 * a.min(1.0).sqrt().asin();
    let y = dl.sin() * p2.cos();
    let x = p1.cos() * p2.sin() - p1.sin() * p2.cos() * dl.cos();
    (d, (y.atan2(x) / DEG + 360.0).rem_euclid(360.0))
}
